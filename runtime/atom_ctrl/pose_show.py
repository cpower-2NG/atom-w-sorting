#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""拍照姿态程序（P1–P4）：复用现有保持器 / 规划器 / 执行器的动作层。

四个姿态（每个都留了放小纪念品的位置）：
  P1 tray   托盘献宝   右掌前举、掌心朝上，四指上翘 + 拇指侧挡；纪念品放右掌心
  P2 torch  高擎火炬   右臂向右侧上方举起（过肩、接近头高），掌心朝上；纪念品放右掌心
  P3 dual   双臂呈献   左右掌同时前举、掌心朝上（两臂展开）；左右掌心各放一件纪念品
  P4 wave   招手迎宾   右手在头侧张开手掌打招呼；左手在胸前托盘，纪念品放左掌心

设计原则
  * 只写保持器的运动指令文件（/tmp/atom_ctrl_hold.cmd）与灵巧手 DDS 指令；不切状态机、
    不动升降/腿/腰，头部只在 HOLD 阶段用保持器允许的 head 组做小角度过渡。
  * 每个臂段都是关节空间直线（smoothstep 由保持器执行），单段单关节 ≤60°；逐点检查
    桌面净空、自碰球链、软限位盒、SDK 关节限位、单段行程。
  * 手上物件由人放/取；展示位保持不动，等人拍照并确认取走后再原路复位。
  * 先干跑（默认）：只规划 + 打印 + 写 plan JSON；--sim 用本地假保持器把整条执行状态机
    跑一遍（不连 DDS）；--go 才上真机。

运动分段（单臂为例；双臂 P3 先右后左，复位时反向）
  1 head_set   头部过渡到拍照朝向（可选，保持器 head 组，线性，≤10°/s）
  2 raise     起始 → 高位过渡点 swing（保持起始手型）
  3 hand      在 swing 摆拍照手型
  4 display   swing → 展示位
  5 hold      保持，等人放纪念品/拍照；Enter 或 touch /tmp/atom_pose_reset
  6 return    展示位 → swing（原路）
  7 hand_rest 在 swing 还原起始手型
  8 park      swing → 起始关节角
  9 head_rest 头部回起始朝向

用法（PC2，calib_clean venv，保持器已 HOLD、FSM=2）：
  PY=~/atom_calib_clean/.venv/bin/python
  $PY ~/atom_ctrl/pose_show.py --list
  $PY ~/atom_ctrl/pose_show.py --pose tray                 # 干跑：规划+检查+写 plan
  $PY ~/atom_ctrl/pose_show.py --pose tray --go            # 真机执行
  $PY ~/atom_ctrl/pose_show.py --pose all --sim            # 离线：假保持器跑完整状态机
  $PY ~/atom_ctrl/pose_show.py --pose dual --go --hold-s 60
退出码：0 完成；2 预检/规划失败（未动）；3 执行中失败；4 用户中断。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import select
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
SORTING = os.environ.get("POSE_SORTING", os.path.expanduser("~/atom_sorting"))
CALIB = os.environ.get("POSE_CALIB", os.path.expanduser("~/atom_calib_clean"))
CTRL_DIR = os.environ.get("POSE_CTRL_DIR", HERE)
sys.path.insert(0, os.path.join(SORTING, "scripts"))
sys.path.insert(0, SORTING)
sys.path.insert(0, CALIB)
sys.path.insert(0, CTRL_DIR)

import hold_cmd as HCMD  # noqa: E402
import task_run as TR  # noqa: E402

if os.environ.get("POSE_STATE_FILE"):
    HCMD.CH.STATE_FILE = os.environ["POSE_STATE_FILE"]
if os.environ.get("POSE_CMD_FILE"):
    HCMD.CH.CMD_FILE = os.environ["POSE_CMD_FILE"]
CMD_FILE, STATE_FILE = HCMD.paths(False)

# ============================================================================ 常量
SPEED = 6.0                      # 臂峰值角速度 deg/s（保持器 fine 上限 8）
MAX_STEP = 60.0                  # 单段单关节行程
TABLE_Z_REF = -35.0              # 12-04 现场桌面（基座系 mm）
TABLE_EDGE_X = 365.0
TABLE_X1, TABLE_Y0, TABLE_Y1 = 931.0, -360.0, 725.0
TABLE_MARGIN = 25.0
SELF_MIN_MM = 20.0
JOINT_R, LINK_R = 40.0, 35.0
LINK_STEP = 20.0
TORSO_Z = 0.1833
HAND_R = 130.0
REF_CHAIN_TOL_DEG = TR.REF_CHAIN_TOL_DEG
IDX = {"left": 1, "right": 8}          # 17 轴状态里的起点
ARMNAME = {"left": "left_arm", "right": "right_arm"}
BOX_Y = {"left": (-140.0, 520.0), "right": (-520.0, 140.0)}
RESET_FILE = "/tmp/atom_pose_reset"
CONTINUE_FILE = "/tmp/atom_pose_continue"
SWING_X, SWING_Y, SWING_H = 300.0, 195.0, 365.0
KIN_MOD = None

# 手型（度）：小指/无名/中/食指弯曲、拇指弯曲、拇指旋转
HAND_GUARD = [120.0, 120.0, 120.0, 120.0, 20.0, 130.0]     # 四指上翘护栏
HAND_CRADLE = [135.0, 135.0, 135.0, 135.0, 25.0, 125.0]    # 轻托/半握
HAND_OPEN = [176.7, 176.7, 176.7, 176.7, 53.6, 165.0]      # 张开（挥手）

# 自碰球链半径（与 display_pose / self_collision_check 同一套）
R_UPPER, R_FORE, R_HAND = 0.028, 0.024, 0.022
R_TORSO, R_HEAD = 0.090, 0.090


# ============================================================================ 姿态库
# q 值为离线多初值 IK + 官方 jointLimit 校验后的解；target/rpy 用于现场复核
POSES = {
    "tray": {
        "title": "P1 托盘献宝",
        "headline": "单掌前托",
        "desc": "右臂前举，掌心朝上；四指上翘、拇指翻到食指侧做护栏，纪念品放掌心。",
        "arms": {
            "right": {"q": [3.365, -0.871, 3.673, -19.085, 89.401, -4.531, -15.717],
                      "target": [430.0, -195.0, 270.0], "rpy": [90.0, 0.0, 0.0],
                      "hand": HAND_GUARD, "role": "托盘手"},
            "left": {"keep": True},
        },
        "head": [0.0, 6.0],
        "souvenirs": [{"host": "right_palm", "model": "orb", "scale": 1.0}],
        "render": {"closeups": ["right"], "palm": "up", "focus": "right",
                   "sub": "掌心朝上；纪念品由人放到掌心"},
    },
    "torch": {
        "title": "P2 高擎火炬",
        "headline": "侧上举（过肩）",
        "desc": "右臂向右侧上方举起过肩、接近头高，肘微屈，掌心朝上；纪念品被“举”到高处展示。",
        "arms": {
            "right": {"q": [-57.0, 17.0, -21.0, 32.0, -7.0, -68.0, -71.0],
                      "target": [402.6, -350.4, 463.5], "rpy": [90.0, 0.0, -90.0],
                      "hand": HAND_CRADLE, "role": "火炬手"},
            "left": {"keep": True},
        },
        "head": [-18.0, 2.0],
        "souvenirs": [{"host": "right_palm", "model": "trophy", "scale": 1.0}],
        "render": {"closeups": ["right"], "palm": "up", "focus": "right",
                   "sub": "右臂上举过肩；纪念品放掌心"},
    },
    "dual": {
        "title": "P3 双臂呈献",
        "headline": "双手托宝",
        "desc": "左右臂同时向两侧展开、掌心朝上，像“献宝/谢幕”；两掌各放一件纪念品。",
        "arms": {
            "right": {"q": [-4.0, -2.0, -12.0, -18.0, 95.0, 10.0, -22.0],
                      "target": [450.0, -250.0, 300.0], "rpy": [90.0, 0.0, 0.0],
                      "hand": HAND_GUARD, "role": "右托盘手"},
            "left": {"q": [-8.0, 30.0, -21.0, -19.0, -115.0, -27.0, 15.0],
                     "target": [450.0, 250.0, 300.0], "rpy": [-90.0, 0.0, 0.0],
                     "hand": HAND_GUARD, "role": "左托盘手"},
        },
        "head": [0.0, 5.0],
        "souvenirs": [{"host": "right_palm", "model": "orb", "scale": 1.0},
                      {"host": "left_palm", "model": "gift", "scale": 1.0}],
        "render": {"closeups": [
                       {"view": "top", "focus": "right", "title": "④ 右手俯视近景（X–Y）"},
                       {"view": "top", "focus": "left", "title": "⑤ 左手俯视近景（X–Y）"},
                       {"view": "iso", "focus": "both", "title": "⑥ 双手斜前近景"}],
                   "palm": "up", "focus": "both",
                   "sub": "双掌朝上；两件纪念品分别放左右掌心"},
    },
    "wave": {
        "title": "P4 招手迎宾",
        "headline": "右手挥手 + 左手托盘",
        "desc": "右手在头侧张开手掌打招呼；左手在胸前托盘，纪念品放左掌心，适合合影/迎宾。",
        "arms": {
            "right": {"q": [-25.0, 8.0, -29.0, 4.0, -101.0, -27.0, -73.0],
                      "target": [401.8, -260.8, 426.8], "rpy": [-90.0, -90.0, 0.0],
                      "hand": HAND_OPEN, "role": "挥手"},
            "left": {"q": [-6.4, -0.6, -29.6, -7.6, -77.6, -47.5, 20.2],
                     "target": [430.0, 194.8, 269.7], "rpy": [-90.0, 0.0, 20.0],
                     "hand": HAND_GUARD, "role": "托盘手"},
        },
        "head": [0.0, 4.0],
        "souvenirs": [{"host": "left_palm", "model": "orb", "scale": 1.0}],
        "render": {"closeups": [
                       {"view": "front", "focus": "right", "title": "④ 右手正前方近景（Y–Z）"},
                       {"view": "top", "focus": "left", "title": "⑤ 左手托盘近景（X–Y）"},
                       {"view": "iso", "focus": "both", "title": "⑥ 双手斜前近景"}],
                   "palm": "forward", "focus": "right",
                   "sub": "左手托盘放纪念品；右手张开手掌"},
    },
}

POSE_ORDER = ["plate_high", "plate_face", "star", "present", "cradle", "hero", "tray", "torch", "dual", "wave"]

# ============================================================================ 动态版（v2）
# 目标：对角/不对称/头参与，纪念品在最高点、脸高或双掌之间。
# 腰在保持器里不开放，扭转由 head yaw + 双臂不对称表达。
POSES.update({
    "star": {
        "title": "D1 托星",
        "headline": "对角高举 · 左臂低垂",
        "desc": "右臂向右上高高斜举，掌心托住纪念品；左臂向左下低垂张开，头随右手抬起——从右下到左上的对角线。",
        "arms": {
            "right": {"q": [-66.0, 20.0, -26.0, 44.0, -25.0, -73.0, -83.0],
                      "target": [420.0, -304.0, 494.0], "rpy": [90.0, 0.0, -90.0],
                      "hand": [135.0, 135.0, 135.0, 135.0, 25.0, 125.0], "role": "托星手"},
            "left": {"q": [43.0, 14.0, 19.0, -1.0, -28.0, -35.0, -23.0],
                     "target": [219.0, 330.0, 120.0], "rpy": [0.0, 0.0, 0.0],
                     "hand": [160.0, 160.0, 160.0, 160.0, 45.0, 140.0], "role": "低垂手"},
        },
        "head": [-30.0, -10.0],
        "souvenirs": [{"host": "right_palm", "model": "trophy", "scale": 1.0}],
        "render": {"closeups": ["right"], "palm": "up", "focus": "right",
                   "sub": "右臂最高点托纪念品；左臂低垂形成对角线"},
    },
    "present": {
        "title": "D2 呈献",
        "headline": "脸高展示 · 另一臂横腰",
        "desc": "右臂向右侧前方伸出、掌心朝上，纪念品举到脸高；左臂横在腰前，头转向纪念品——像魔术师亮出宝物。",
        "arms": {
            "right": {"q": [-24.0, 13.0, -2.0, -20.0, 57.0, -15.0, -45.0],
                      "target": [450.0, -280.0, 420.0], "rpy": [90.0, 0.0, -30.0],
                      "hand": [150.0, 150.0, 150.0, 150.0, 35.0, 120.0], "role": "呈献手"},
            "left": {"q": [33.0, -16.0, 12.0, -41.0, 95.0, -20.0, -6.0],
                     "target": [299.0, 201.0, 198.0], "rpy": [90.0, 0.0, 0.0],
                     "hand": [160.0, 160.0, 160.0, 160.0, 45.0, 140.0], "role": "横腰手"},
        },
        "head": [-20.0, 5.0],
        "souvenirs": [{"host": "right_palm", "model": "orb", "scale": 1.0}],
        "render": {"closeups": [
                       {"view": "top", "focus": "right", "title": "④ 右手俯视近景（X–Y）"},
                       {"view": "top", "focus": "left", "title": "⑤ 左手横腰近景（X–Y）"},
                       {"view": "iso", "focus": "both", "title": "⑥ 双臂斜前近景"}],
                   "palm": "up", "focus": "both",
                   "sub": "右手把纪念品举到脸高；左手横腰形成三角"},
    },
    "cradle": {
        "title": "D3 双掌承月",
        "headline": "双手前捧 · 低头看宝",
        "desc": "双臂向前展开、双掌朝上，左掌框住右掌上的纪念品；头低下看着它——最强调“宝物”本身的姿态。",
        "arms": {
            "right": {"q": [-12.0, 4.0, -4.0, -16.0, 86.0, 4.0, -27.0],
                      "target": [480.0, -200.0, 330.0], "rpy": [90.0, 0.0, 0.0],
                      "hand": [150.0, 150.0, 150.0, 150.0, 40.0, 115.0], "role": "右捧手"},
            "left": {"q": [-17.0, 17.0, -24.0, -15.0, -103.0, -26.0, 25.0],
                     "target": [480.0, 200.0, 330.0], "rpy": [-90.0, 0.0, 0.0],
                     "hand": [150.0, 150.0, 150.0, 150.0, 40.0, 115.0], "role": "左捧手"},
        },
        "head": [0.0, 20.0],
        "souvenirs": [{"host": "right_palm", "model": "orb", "scale": 1.0}],
        "render": {"closeups": [
                       {"view": "top", "focus": "right", "title": "④ 右手俯视近景（X–Y）"},
                       {"view": "top", "focus": "left", "title": "⑤ 左手俯视近景（X–Y）"},
                       {"view": "iso", "focus": "both", "title": "⑥ 双掌斜前近景"}],
                   "palm": "up", "focus": "both",
                   "sub": "双掌朝上捧住纪念品；头低下看宝"},
    },
    "hero": {
        "title": "D4 英雄",
        "headline": "双臂高位 V · 仰头",
        "desc": "双臂向两侧上方高举成 V，双掌朝上各托一件纪念品；头仰起——谢幕/胜利姿态。",
        "arms": {
            "right": {"q": [-57.0, 17.0, -21.0, 32.0, -7.0, -68.0, -71.0],
                      "target": [403.0, -350.0, 463.0], "rpy": [90.0, 0.0, -90.0],
                      "hand": [160.0, 160.0, 160.0, 160.0, 45.0, 130.0], "role": "右高举"},
            "left": {"q": [-48.0, -16.0, -3.0, 4.0, 4.0, -46.0, 85.0],
                     "target": [357.0, 300.0, 510.0], "rpy": [-90.0, 0.0, 80.0],
                     "hand": [160.0, 160.0, 160.0, 160.0, 45.0, 130.0], "role": "左高举"},
        },
        "head": [0.0, -12.0],
        "souvenirs": [{"host": "right_palm", "model": "trophy", "scale": 1.0},
                      {"host": "left_palm", "model": "orb", "scale": 1.0}],
        "render": {"closeups": [
                       {"view": "top", "focus": "right", "title": "④ 右手俯视近景（X–Y）"},
                       {"view": "top", "focus": "left", "title": "⑤ 左手俯视近景（X–Y）"},
                       {"view": "iso", "focus": "both", "title": "⑥ 双臂高位斜前近景"}],
                   "palm": "up", "focus": "both",
                   "sub": "双臂高位 V；左右掌心各一件纪念品"},
    },
    "plate_high": {
        "title": "H1 双掌大盘·高位",
        "headline": "双掌合托 · 大盘过肩",
        "desc": "双臂向右侧上方收拢，双掌并排朝上（拇指侧相对，间距约 29 cm，这是右臂掌上位的限位极限）托住大盘；左臂横过胸前，腰扭到设计角，头转向大盘。",
        "waist": -15.0,
        "arms": {
            "right": {"q": [-42.0, 19.0, -21.0, -23.0, 95.0, 33.0, -66.0],
                      "target": [400.0, -270.0, 500.0], "rpy": [90.0, 0.0, 0.0],
                      "hand": [176.0, 176.0, 176.0, 176.0, 30.0, 110.0], "role": "右托盘"},
            "left": {"q": [-31.0, -16.0, -32.0, -30.0, -44.0, -22.0, 75.0],
                     "target": [400.0, 20.0, 500.0], "rpy": [-90.0, 0.0, 0.0],
                     "hand": [176.0, 176.0, 176.0, 176.0, 30.0, 110.0], "role": "左托盘"},
        },
        "head": [-30.0, -3.0],
        "souvenirs": [{"host": "both_palms", "model": "platter", "scale": 1.25}],
        "render": {"closeups": [
                       {"view": "top", "focus": "both", "half": 300.0, "title": "④ 双掌大盘俯视（X–Y）"},
                       {"view": "side", "focus": "both", "half": 300.0, "title": "⑤ 双掌大盘侧视（X–Z）"},
                       {"view": "iso", "focus": "both", "half": 300.0, "title": "⑥ 双掌大盘斜前近景"}],
                   "palm": "up", "focus": "both",
                   "sub": "双掌并排托大盘；拇指侧相对，腰/头反向"},
    },
    "plate_face": {
        "title": "H2 双掌大盘·胸前珍视·低位近合",
        "headline": "胸前合托 · 五指收起 · 头前倾",
        "desc": "双掌在胸前低位（z=320）合托 Ø22 大盘，双手间距 22 cm、接近合拢；五指微微收起（四指 120°/约 34°、拇指 40°/120°），头前倾 20° 看盘，腰 −15°。",
        "waist": -15.0,
        "arms": {
            "right": {"q": [-15.7, 4.6, 13.7, -7.9, 89.6, 0.8, -24.2],
                      "target": [450.0, -200.0, 320.0], "rpy": [90.0, 0.0, 0.0],
                      "hand": [120.0, 120.0, 120.0, 120.0, 40.0, 120.0], "role": "右托盘"},
            "left": {"q": [-9.1, -7.4, -32.6, -11.1, -65.6, -43.1, 31.9],
                     "target": [450.0, 20.0, 320.0], "rpy": [-90.0, 0.0, 0.0],
                     "hand": [120.0, 120.0, 120.0, 120.0, 40.0, 120.0], "role": "左托盘"},
        },
        "head": [0.0, 20.0],
        "souvenirs": [{"host": "both_palms", "model": "platter", "scale": 0.89}],
        "render": {"closeups": [
                       {"view": "top", "focus": "both", "half": 300.0, "title": "④ 双掌大盘俯视（X–Y）"},
                       {"view": "side", "focus": "both", "half": 300.0, "title": "⑤ 双掌大盘侧视（X–Z）"},
                       {"view": "iso", "focus": "both", "half": 300.0, "title": "⑥ 双掌大盘斜前近景"}],
                   "palm": "up", "focus": "both",
                   "sub": "双掌并拢托大盘到脸前；腰反向、头转向盘"},
    },
})


# ============================================================================ 自碰球链
def _seg_balls(p0, p1, n, r, tag):
    return [("%s%d" % (tag, k), p0 + (p1 - p0) * (k / (n - 1)), r) for k in range(n)]


def _arm_balls(kin, waist, q7, side):
    T = KIN_MOD.make_se3([0.0, 0.0, TORSO_Z], KIN_MOD.rot_z(math.radians(waist)))
    joints = [T[:3, 3].copy()]
    for i, (xyz, axis, _lo, _hi) in enumerate(kin._chain(ARMNAME[side])):
        T = T @ KIN_MOD.make_se3(xyz, KIN_MOD.rot_axis(axis, math.radians(float(q7[i]))))
        joints.append(T[:3, 3].copy())
    balls = []
    balls += _seg_balls(joints[1], joints[4], 3, R_UPPER, side + "_upper")
    balls += _seg_balls(joints[4], joints[6], 3, R_FORE, side + "_fore")
    for k, sd in enumerate((0.0, 0.085, 0.170)):
        p = (T @ np.array([sd, 0.0, 0.0, 1.0]))[:3]
        balls.append(("%s_hand%d" % (side, k), p, R_HAND))
    return balls


def _body_balls(waist, head_deg):
    balls = [("torso%d" % k, np.array([0.0, 0.0, z]), R_TORSO) for k, z in enumerate((0.05, 0.15, 0.25, 0.35))]
    T = KIN_MOD.make_se3([0, 0, TORSO_Z], KIN_MOD.rot_z(math.radians(waist)))
    T = T @ KIN_MOD.make_se3([0, 0, 0.3092], KIN_MOD.rot_z(math.radians(head_deg[0])))
    T = T @ KIN_MOD.make_se3([0, 0, 0.041], KIN_MOD.rot_y(math.radians(head_deg[1])))
    balls.append(("head", T[:3, 3].copy(), R_HEAD))
    return balls


def _d(a, b):
    return float(np.linalg.norm(a[1] - b[1])) - a[2] - b[2]


def self_check_pose(kin, waist, q_left, q_right, head_deg):
    lb = _arm_balls(kin, waist, q_left, "left")
    rb = _arm_balls(kin, waist, q_right, "right")
    body = _body_balls(waist, head_deg)
    pairs = []
    for a in lb:
        for b in rb:
            pairs.append((_d(a, b), a[0], b[0]))
    for a in lb + rb:
        for b in body:
            if a[0].endswith("_upper0") and b[0].startswith(("torso", "head")):
                continue
            pairs.append((_d(a, b), a[0], b[0]))
    for balls, side in ((lb, "left"), (rb, "right")):
        for h in [x for x in balls if x[0].startswith(side + "_hand")]:
            for o in balls:
                if o[0].startswith(side + "_hand"):
                    continue
                if o[0].endswith("fore2") and h[0].endswith("hand0"):
                    continue
                pairs.append((_d(h, o), h[0], o[0]))
    pairs.sort(key=lambda x: x[0])
    mn = pairs[0]
    return {"min_mm": round(mn[0] * 1000.0, 1), "min_pair": (mn[1], mn[2]),
            "danger": mn[0] < 0.030, "collision": mn[0] < 0.0}


# ============================================================================ 状态 / 工具
def read_hold_state(tries=3, dt=0.12):
    st = {}
    for i in range(max(1, tries)):
        st = HCMD.read_state(STATE_FILE) or {}
        if st.get("phase") is not None and st.get("fsm") is not None:
            return st
        if i + 1 < tries:
            time.sleep(dt)
    return st


def r6(v):
    return None if v is None else [round(float(x), 1) for x in v]


def smooth(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def split_path(q0, q1, max_step=MAX_STEP):
    """smoothstep 关节空间分段；逐段复核，任何相邻点单关节仍 > max_step 就继续细分。
    （单纯 ceil(mx/max_step) 在 smoothstep 中段会超，例如 130° 分 3 段中段可达 65.3°。）"""
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    k = max(1, int(math.ceil(mx / max_step)))
    while True:
        if k <= 1:
            pts = [list(map(float, q0)), list(map(float, q1))]
        else:
            pts = [[float(a + (b - a) * smooth(i / k)) for a, b in zip(q0, q1)] for i in range(k + 1)]
        dmax = max(abs(pts[i + 1][j] - pts[i][j]) for i in range(len(pts) - 1) for j in range(7))
        if dmax <= max_step + 1e-6:
            return pts
        k += 1


def seg_dur(q0, q1, speed=SPEED):
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    return mx, math.ceil(max(1.2, 1.5 * mx / speed) * 1.02 * 100) / 100.0


def pose6(kin, q, waist, side="right"):
    return [float(v) for v in kin.fk_arm_pose(ARMNAME[side], list(q), waist_q_deg=waist, use_tcp=True)]


def frames(kin, q, waist, side="right"):
    make_se3, rot_axis, rot_z = KIN_MOD.make_se3, KIN_MOD.rot_axis, KIN_MOD.rot_z
    T = make_se3([0.0, 0.0, TORSO_Z], rot_z(math.radians(waist)))
    out = [T.copy()]
    for i, (xyz, axis, _lo, _hi) in enumerate(kin._chain(ARMNAME[side])):
        T = T @ make_se3(xyz, rot_axis(axis, np.radians(float(q[i]))))
        out.append(T.copy())
    return out


def envelope_points(kin, q, waist, side="right"):
    fr = frames(kin, q, waist, side)
    pts = []
    for i in range(1, 8):
        p = fr[i][:3, 3] * 1000.0
        pts.append((p[0], p[1], p[2], JOINT_R, "joint"))
    for i in range(1, 7):
        a, b = fr[i][:3, 3], fr[i + 1][:3, 3]
        n = max(1, int(math.ceil(float(np.linalg.norm(b - a)) / (LINK_STEP / 1000.0))))
        for k in range(1, n):
            p = (a + (b - a) * (k / n)) * 1000.0
            pts.append((p[0], p[1], p[2], LINK_R, "link"))
    Tt = fr[7] @ kin.tcp_se3[ARMNAME[side]]
    p = Tt[:3, 3] * 1000.0
    pts.append((p[0], p[1], p[2], HAND_R, "hand"))
    return pts, fr


def joint_limits_deg(kin, side):
    p = os.environ.get("POSE_JOINT_LIMITS") or os.path.expanduser(
        "~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json")
    if os.path.exists(p):
        raw = json.load(open(p))
        off = 13 if side == "left" else 20
        return [(math.degrees(float(raw[off + k]["min_angle"])),
                 math.degrees(float(raw[off + k]["max_angle"]))) for k in range(7)]
    return [(float(lo) * 180.0 / math.pi, float(hi) * 180.0 / math.pi)
            for _xyz, _axis, lo, hi in kin._chain(ARMNAME[side])]


def limits_bad(q7, lim, tol=0.5, q0=None):
    """关节限位检查。q0 非空时允许起点在限位外（实测姿态可能如此），但只允许从 q0 向限位内走；
    目标端仍按限位留 tol 余量。与 ctrl_hold.validate_move 对“实测已在限位外”的处理一致。"""
    bad = []
    for k, (lo, hi) in enumerate(lim):
        lo_eff, hi_eff = lo, hi
        ext_lo = ext_hi = False
        if q0 is not None and float(q0[k]) < lo:
            lo_eff, ext_lo = float(q0[k]), True
        if q0 is not None and float(q0[k]) > hi:
            hi_eff, ext_hi = float(q0[k]), True
        ok = (lo_eff - 1e-9) <= float(q7[k]) <= (hi_eff + 1e-9)
        if not ext_lo:
            ok = ok and float(q7[k]) >= lo + tol
        if not ext_hi:
            ok = ok and float(q7[k]) <= hi - tol
        if not ok:
            bad.append("j%d=%.1f°∉[%.1f,%.1f]" % (k + 1, q7[k], lo, hi))
    return bad


def check_path(kin, side, q0, q1, waist, head_deg, q_other, table_z,
               exempt_box=False, n=18, verbose=False):
    lim = joint_limits_deg(kin, side)
    tmin, tbad, tworst = 1e9, 0, None
    obad = 0
    sbad = []
    self_min = 1e9
    self_pair = None
    for s in range(n + 1):
        q = [a + (b - a) * smooth(s / n) for a, b in zip(q0, q1)]
        pts, fr = envelope_points(kin, q, waist, side)
        for (x, y, z, r, kind) in pts:
            if TABLE_EDGE_X <= x <= TABLE_X1 and TABLE_Y0 <= y <= TABLE_Y1:
                cl = z - r - (table_z + TABLE_MARGIN)
                if cl < tmin:
                    tmin, tworst = cl, (s / n, x, y, z - r, kind)
                if cl < 0:
                    tbad += 1
        p = fr[7] @ kin.tcp_se3[ARMNAME[side]]
        tcp = p[:3, 3] * 1000.0
        if not exempt_box:
            if not (180.0 <= tcp[0] <= 620.0 and BOX_Y[side][0] <= tcp[1] <= BOX_Y[side][1]
                    and -140.0 <= tcp[2] <= 550.0):
                obad += 1
        lb = limits_bad(q, lim, tol=0.5, q0=(q0 if exempt_box else None))
        if lb:
            sbad.append((round(s / n, 2), lb))
        sc = self_check_pose(kin, waist, q if side == "left" else q_other,
                             q if side == "right" else q_other, head_deg)
        if sc["min_mm"] < self_min:
            self_min, self_pair = sc["min_mm"], sc["min_pair"]
    step = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    ok = (tbad == 0 and self_min >= SELF_MIN_MM and obad == 0 and not sbad)
    rec = {"ok": bool(ok), "table_min_mm": (None if tmin >= 1e8 else round(tmin, 1)),
           "table_viol": tbad, "self_min_mm": round(self_min, 1), "self_pair": self_pair,
           "box_out": obad, "limits_bad": sbad, "step_deg": round(step, 1),
           "exempt_box": bool(exempt_box)}
    if verbose:
        print("    %-12s 桌净空 %5s 穿桌 %d 自碰 %5.1f 盒外 %d 限位 %s 单段 %.1f°  %s" % (
            "%s→%s" % (" ".join("%.0f" % v for v in q0[:3]), " ".join("%.0f" % v for v in q1[:3])),
            ("%.0f" % tmin) if tmin < 1e8 else "桌外", tbad, self_min, obad,
            "OK" if not sbad else sbad[0][1][0], step, "OK" if ok else "FAIL"))
    return rec


def check_head_path(kin, head0, head1, waist, q_left, q_right, n=12):
    """头部过渡：只查自碰（头球 vs 双臂/躯干）；头远离手臂，通常很宽。"""
    worst = None
    for s in range(n + 1):
        h = [a + (b - a) * smooth(s / n) for a, b in zip(head0, head1)]
        r = self_check_pose(kin, waist, q_left, q_right, h)
        if worst is None or r["min_mm"] < worst["min_mm"]:
            worst = r
    return {"ok": worst["min_mm"] >= SELF_MIN_MM, "min_mm": worst["min_mm"], "pair": worst["min_pair"]}


# ============================================================================ 规划
def _pose_goal(kin, side, spec, waist, q_start):
    """解析目标关节角；有 q 时复核 FK 与 target/rpy 的一致性。"""
    if "q" in spec:
        q = [float(v) for v in spec["q"]]
        bad = limits_bad(q, joint_limits_deg(kin, side))
        if bad:
            raise RuntimeError("%s 目标解超限：%s" % (side, bad))
        if spec.get("target") is not None:
            p = pose6(kin, q, waist, side)
            dp = float(np.linalg.norm(np.array(p[:3]) - np.array(spec["target"])))
            R_t = KIN_MOD.rpy_deg_to_rot(*[float(v) for v in spec["rpy"]])
            T = kin.fk_arm_se3(ARMNAME[side], np.radians(q), waist_q_rad=math.radians(waist), use_tcp=True)
            R = T[:3, :3]
            ang = math.degrees(math.acos(min(1.0, max(-1.0, (float(np.trace(R_t.T @ R)) - 1.0) * 0.5))))
            # q 是离线校验过的解；target/rpy 只是标注。允许 mm/几度的取整误差，但拦住“贴错解”。
            if dp > 10.0 or ang > 5.0:
                raise RuntimeError("%s 目标解与标注不一致：FK=(%.1f,%.1f,%.1f)，位置差 %.1f mm / 姿态差 %.1f°"
                                   % (side, p[0], p[1], p[2], dp, ang))
            if dp > 3.0 or ang > 2.0:
                print("    [WARN] %s 目标解与标注有小差：位置 %.1f mm / 姿态 %.1f°（q 取整）" % (side, dp, ang))
            spec = dict(spec)
            spec["_fk"] = p
        return q
    if spec.get("target") is None or spec.get("rpy") is None:
        raise RuntimeError("%s 既没有 q 也没有 target/rpy" % side)
    p6 = list(spec["target"]) + list(spec["rpy"])
    seeds = [spec.get("q_hint"), q_start, [0.0] * 7,
             [0.0, 5.0 if side == "left" else -5.0, 0.0, -11.0, 90.0 if side == "right" else -90.0, -2.0, -11.0],
             [10.0, 0.0, 0.0, 60.0, 0.0, 0.0, 0.0]]
    cands = []
    for sd in seeds:
        if sd is None:
            continue
        try:
            r = kin.ik_arm(ARMNAME[side], p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True,
                           position_only=False, max_iters=600)
        except Exception:
            continue
        if not r.success or r.pos_err_mm > 1.0 or r.rot_err_deg > 0.5:
            continue
        q = [float(v) for v in r.q_deg]
        if limits_bad(q, joint_limits_deg(kin, side)):
            continue
        if any(max(abs(a - b) for a, b in zip(q, c)) < 1.0 for c in cands):
            continue
        cands.append(q)
    if not cands:
        raise RuntimeError("%s 目标 IK 无解：target=%s rpy=%s" % (side, spec["target"], spec["rpy"]))
    cands.sort(key=lambda q: max(abs(a - b) for a, b in zip(q, q_start)))
    return cands[0]


def solve_swing(kin, side, q_start, waist, head_deg, q_other, table_z):
    """高位过渡点：保持起始手型（位置 IK），优先离起始关节最近的解。"""
    p_start = pose6(kin, q_start, waist, side)
    y = -SWING_Y if side == "right" else SWING_Y
    targets = [(SWING_X, y, table_z + SWING_H), (SWING_X, y, table_z + SWING_H + 60.0),
               (SWING_X - 40.0, y, table_z + SWING_H), (SWING_X + 40.0, y, table_z + SWING_H + 60.0)]
    seeds = [q_start, [0.0] * 7, [0.0, -5.0 if side == "right" else 5.0, 0.0, -11.0, 0.0, 0.0, 0.0],
             [10.0, 0.0, 0.0, 60.0, 0.0, 0.0, 0.0],
             [0.0, -5.0 if side == "right" else 5.0, 0.0, -11.0, 94.0 if side == "right" else -94.0, -2.0, -11.0]]
    last = None
    for (x, y, z) in targets:
        p6 = [x, y, z, p_start[3], p_start[4], p_start[5]]
        cands = []
        for sd in seeds:
            try:
                r = kin.ik_arm(ARMNAME[side], p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True,
                               position_only=True, max_iters=400)
            except Exception:
                continue
            if not r.success or r.pos_err_mm > 3.0:
                continue
            q = [float(v) for v in r.q_deg]
            if any(max(abs(a - b) for a, b in zip(q, c)) < 1.0 for c in cands):
                continue
            if limits_bad(q, joint_limits_deg(kin, side)):
                continue
            cands.append(q)
        cands.sort(key=lambda q: max(abs(a - b) for a, b in zip(q, q_start)))
        for q in cands[:6]:
            ck = check_path(kin, side, q_start, q, waist, head_deg, q_other, table_z,
                            exempt_box=True, n=18, verbose=False)
            if ck["ok"]:
                return q, p6, ck
            last = ck
    return None, None, last


def make_segments(name, side, q0, q1, exempt_box=False):
    pts = split_path(q0, q1, MAX_STEP)
    out = []
    for i in range(len(pts) - 1):
        mx, dur = seg_dur(pts[i], pts[i + 1], SPEED)
        out.append({"name": "%s#%d" % (name, i + 1) if len(pts) > 2 else name,
                    "group": ARMNAME[side], "q0_deg": [round(v, 3) for v in pts[i]],
                    "q1_deg": [round(v, 3) for v in pts[i + 1]],
                    "dmax_deg": round(mx, 2), "dur_s": dur, "holding": False,
                    "speed_deg_s": SPEED, "motion_class": "fine",
                    "exempt_box": bool(exempt_box)})
    return out


class Planner(object):
    def __init__(self, kin, waist, head0, qL, qR, hips, table_z, no_head=False):
        self.kin = kin
        self.waist = waist
        self.head0 = list(head0)
        self.no_head = bool(no_head)
        self.q = {"left": [float(v) for v in qL], "right": [float(v) for v in qR]}
        self.q_start = {"left": list(self.q["left"]), "right": list(self.q["right"])}
        self.hips = hips
        self.table_z = table_z

    def plan(self, name):
        pose = POSES[name]
        if "waist" in pose:
            # 设计腰角：只影响规划/出图；真机需先用 F710 把腰摆到该角度再起保持器
            self.waist = float(pose["waist"])
        head1 = list(self.head0) if self.no_head else [float(v) for v in pose.get("head", self.head0)]
        goals, metas = {}, {}
        for side in ("right", "left"):
            spec = (pose.get("arms") or {}).get(side) or {"keep": True}
            if spec.get("keep"):
                goals[side] = list(self.q[side])
                metas[side] = {"keep": True}
                continue
            q = _pose_goal(self.kin, side, spec, self.waist, self.q[side])
            goals[side] = q
            metas[side] = {"keep": False, "target": spec.get("target"), "rpy": spec.get("rpy"),
                           "hand": spec.get("hand"), "role": spec.get("role"),
                           "tcp": pose6(self.kin, q, self.waist, side)}
        # 头先动：用目标头姿检查所有臂段（头到位后臂才动）
        hchk = check_head_path(self.kin, self.head0, head1, self.waist,
                               self.q_start["left"], self.q_start["right"])
        if not hchk["ok"]:
            raise RuntimeError("头部过渡自碰 %.1f mm < %.1f" % (hchk["min_mm"], SELF_MIN_MM))

        phases, segments, swing = [], [], {}
        # 目标位自检（双臂 + 头）
        final_chk = self_check_pose(self.kin, self.waist, goals["left"], goals["right"], head1)
        if final_chk["collision"]:
            raise RuntimeError("目标位自碰：%s %s" % (final_chk["min_mm"], final_chk["min_pair"]))

        order = [s for s in ("right", "left") if not metas[s].get("keep")]
        # 1) 抬起 + 摆手指令 + 到展示位
        for side in order:
            q_start = self.q[side]
            q_goal = goals[side]
            q_sw, p_sw, ck = solve_swing(self.kin, side, q_start, self.waist, head1,
                                         self.q["left" if side == "right" else "right"], self.table_z)
            if q_sw is None:
                raise RuntimeError("%s 高位过渡点不可达/不安全：%s" % (side, ck))
            swing[side] = {"q_deg": q_sw, "tcp": pose6(self.kin, q_sw, self.waist, side)}
            segs = make_segments("raise_%s" % side, side, q_start, q_sw, exempt_box=True)
            for s in segs:
                s["check"] = check_path(self.kin, side, s["q0_deg"], s["q1_deg"], self.waist, head1,
                                        self.q["left" if side == "right" else "right"],
                                        self.table_z, exempt_box=True, n=18)
                if not s["check"]["ok"]:
                    raise RuntimeError("子段 %s 检查失败：%s" % (s["name"], s["check"]))
            segments.extend(segs)
            phases.append({"name": "raise_%s" % side, "segments": [s["name"] for s in segs]})
            if metas[side].get("hand"):
                phases.append({"name": "hand_%s" % side, "side": side, "q6": metas[side]["hand"],
                               "what": "%s 拍照手型" % metas[side].get("role", side)})
            segments_swing = swing[side]["q_deg"]
            segs = make_segments("display_%s" % side, side, segments_swing, q_goal, exempt_box=False)
            for s in segs:
                s["check"] = check_path(self.kin, side, s["q0_deg"], s["q1_deg"], self.waist, head1,
                                        self.q["left" if side == "right" else "right"],
                                        self.table_z, exempt_box=False, n=18)
                if not s["check"]["ok"]:
                    raise RuntimeError("子段 %s 检查失败：%s" % (s["name"], s["check"]))
            segments.extend(segs)
            phases.append({"name": "display_%s" % side, "segments": [s["name"] for s in segs]})
            self.q[side] = list(q_goal)

        phases.append({"name": "hold", "segments": []})

        # 2) 复位：反向顺序，先回过渡点、还原手型、再回起点
        for side in reversed(order):
            q_goal, q_sw, q_start = goals[side], swing[side]["q_deg"], self.q_start[side]
            segs = make_segments("return_%s" % side, side, q_goal, q_sw, exempt_box=False)
            for s in segs:
                s["check"] = check_path(self.kin, side, s["q0_deg"], s["q1_deg"], self.waist, head1,
                                        self.q["left" if side == "right" else "right"],
                                        self.table_z, exempt_box=False, n=18)
                if not s["check"]["ok"]:
                    raise RuntimeError("子段 %s 检查失败：%s" % (s["name"], s["check"]))
            segments.extend(segs)
            phases.append({"name": "return_%s" % side, "segments": [s["name"] for s in segs]})
            if metas[side].get("hand"):
                phases.append({"name": "hand_restore_%s" % side, "side": side, "q6": None,
                               "what": "%s 还原起始手型" % side})
            # 回起始位：若起始实测本来就在官方限位外（12-04 左臂肘 ±3.4°），
            # 只回到限位内最近点；保持器不接受“目标在限位外”的段。
            lim = joint_limits_deg(self.kin, side)
            q_park = [min(max(float(q_start[k]), lim[k][0] + 1.0), lim[k][1] - 1.0) for k in range(7)]
            if max(abs(a - b) for a, b in zip(q_park, q_start)) > 0.5:
                print("    [WARN] %s 起始 j%s 在官方限位外，回位目标改到限位内 %s" % (
                    side, [k + 1 for k in range(7) if abs(q_park[k] - q_start[k]) > 0.5], r6(q_park)))
            segs = make_segments("park_%s" % side, side, q_sw, q_park, exempt_box=True)
            for s in segs:
                s["check"] = check_path(self.kin, side, s["q0_deg"], s["q1_deg"], self.waist, head1,
                                        self.q["left" if side == "right" else "right"],
                                        self.table_z, exempt_box=True, n=18)
                if not s["check"]["ok"]:
                    raise RuntimeError("子段 %s 检查失败：%s" % (s["name"], s["check"]))
            segments.extend(segs)
            phases.append({"name": "park_%s" % side, "segments": [s["name"] for s in segs]})
            self.q[side] = list(q_park)

        # 3) 头回起始（在臂回位后）
        hrest = check_head_path(self.kin, head1, self.head0, self.waist,
                                self.q["left"], self.q["right"])
        if not hrest["ok"]:
            raise RuntimeError("头部复位自碰 %.1f mm" % hrest["min_mm"])
        phases.insert(0, {"name": "head_set", "head_deg": head1,
                          "check": hchk})
        phases.append({"name": "head_rest", "head_deg": list(self.head0), "check": hrest})

        plan = {
            "plan": "pose_show_v1",
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "pose": name, "title": pose["title"], "headline": pose["headline"], "desc": pose["desc"],
            "ok": True, "units": "deg / mm",
            "table": {"z": self.table_z, "edge_x": TABLE_EDGE_X},
            "state": {"waist_deg": self.waist, "head_deg": self.head0,
                      "left_arm_deg": self.q_start["left"], "right_arm_deg": self.q_start["right"],
                      "hips_height_mm": self.hips},
            "goal": {"left_arm_deg": goals["left"], "right_arm_deg": goals["right"], "head_deg": head1,
                     "left_hand6_deg": (POSES[name].get("arms", {}).get("left") or {}).get("hand"),
                     "right_hand6_deg": (POSES[name].get("arms", {}).get("right") or {}).get("hand")},
            "swing": swing,
            "meta": metas,
            "final_check": final_chk,
            "souvenirs": pose.get("souvenirs") or [],
            "render": pose.get("render") or {},
            "phases": phases,
            "segments": segments,
        }
        return plan


# ============================================================================ 手控
class HandDriver(object):
    """一只手 DDS 同时控制左右 12 通道；只动指定手，另一手保持当前值。"""

    def __init__(self, log_dir):
        from atom_skill.tools.calibrate_a2 import ReadOnlyAtomDDS
        from atom_skill.tools import hand_ctl as HCTL
        self.H = HCTL
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime("pose_hand_%Y%m%d_%H%M%S.jsonl"))
        self.dds = ReadOnlyAtomDDS()
        time.sleep(0.4)
        self.cmder = HCTL.HandCommander(self.dds, HCTL.GAINS["sdk"], self.log_path,
                                       allow_fsm1=False, layout="right-first")
        self._stop = threading.Event()
        self._thread = None
        self._keep = None
        self.keep_error = None

    def q12(self):
        q, _ = self.H.fresh_hands_q_deg(self.dds)
        return None if q is None else [float(v) for v in q]

    def move(self, side, q6, what):
        cur = self.q12()
        if cur is None:
            return False, "读不到手状态"
        sl = slice(6, 12) if side == "left" else slice(0, 6)
        tgt = list(cur)
        tgt[sl] = [float(v) for v in q6]
        ok = bool(self.cmder.move(np.array(tgt), 40.0, 0.5, what))
        m = self.q12()
        if m is None:
            return False, "手动作后读不到状态"
        ok2, why = TR.gate_preshape(m[sl], q6)
        if ok and ok2:
            self.keepalive_start(tgt)
        return (ok and ok2), why

    def keepalive_start(self, q12):
        if self._thread is not None and self._thread.is_alive():
            self.keepalive_stop()
        self._keep = [float(v) for v in q12]
        self._stop.clear()
        self.keep_error = None

        def loop():
            while not self._stop.is_set():
                try:
                    self.cmder._require_debug_state()
                    self.cmder.publish(self._keep)
                except Exception as ex:
                    self.keep_error = "%s: %s" % (type(ex).__name__, ex)
                    return
                time.sleep(1.0 / 20.0)

        self._thread = threading.Thread(target=loop, daemon=True)
        self._thread.start()

    def keepalive_stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None

    def close(self):
        self.keepalive_stop()
        try:
            self.cmder.close()
        finally:
            try:
                self.dds.close()
            except Exception:
                pass


# ============================================================================ 执行
class Runner(object):
    def __init__(self, args, plan, st, hand=None):
        self.args = args
        self.plan = plan
        self.st = st
        self.hand = hand
        self.cmd_file, self.state_file = CMD_FILE, STATE_FILE
        self.log_path = os.path.join(args.out, time.strftime("pose_run_%Y%m%d_%H%M%S.jsonl"))
        os.makedirs(args.out, exist_ok=True)
        self.counter = 0
        self.sim_state = None

    def log(self, ev, **kw):
        rec = {"t": round(time.time(), 2), "event": ev}
        rec.update(kw)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
        print("    [%s] %s %s" % (time.strftime("%H:%M:%S"), ev,
                                  " ".join("%s=%s" % (k, v) for k, v in kw.items())))

    def hold_state(self, tries=3):
        st = {}
        for _ in range(tries):
            st = read_hold_state(1)
            if st.get("phase") is not None:
                return st
            time.sleep(0.1)
        return st

    def seg(self, name):
        return next(s for s in self.plan["segments"] if s["name"] == name)

    def precheck(self):
        st = self.hold_state()
        if not st:
            return False, "读不到保持器状态文件（保持器未运行）"
        probs = []
        age = time.time() - float(st.get("updated", 0))
        if age > 1.5:
            probs.append("状态 %.1fs 未更新" % age)
        if st.get("phase") != "HOLD":
            probs.append("阶段 %s≠HOLD" % st.get("phase"))
        if st.get("fsm") != 2:
            probs.append("FSM=%s≠2" % st.get("fsm"))
        if st.get("upper_enabled") != 17:
            probs.append("上肢使能 %s/17" % st.get("upper_enabled"))
        bad = [a for a in (st.get("alarms") or []) if a not in TR.ALLOWED_ALARMS]
        if bad:
            probs.append("告警 %s" % bad)
        if float(st.get("rate_hz") or 0) < 90:
            probs.append("推流频率 %s Hz" % st.get("rate_hz"))
        hips_ref = float(self.plan["state"]["hips_height_mm"])
        if abs(float(st.get("hips_mm") or 0) - hips_ref) > 5.0:
            probs.append("升降高度 %.1f 与规划时 %.1f 差 >5 mm" % (float(st.get("hips_mm") or 0), hips_ref))
        ref = st.get("ref_deg") or []
        if len(ref) != 17:
            probs.append("保持器状态里没有 17 轴参考")
        else:
            for side in ("left", "right"):
                segs = self._side_segments(side)
                if not segs:
                    continue
                q0 = segs[0]["q0_deg"]
                dev = max(abs(ref[IDX[side] + k] - q0[k]) for k in range(7))
                if dev > REF_CHAIN_TOL_DEG:
                    probs.append("%s 参考与首段起点偏差 %.2f°（姿态变了，请重新规划）" % (side, dev))
            hphase = next((p for p in self.plan["phases"] if p["name"] == "head_set"), None)
            if hphase:
                h0 = self.plan["state"]["head_deg"]
                dev = max(abs(ref[15 + k] - h0[k]) for k in range(2))
                if dev > REF_CHAIN_TOL_DEG:
                    probs.append("头部参考与规划起点偏差 %.2f°" % dev)
            w_ref = float(self.plan["state"]["waist_deg"])
            if abs(float(ref[0]) - w_ref) > 3.0:
                probs.append("腰部参考 %.1f° 与设计 %.1f° 差 >3°（先用 F710 把腰摆到设计角度，再起保持器）" % (
                    float(ref[0]), w_ref))
        if probs:
            return False, "；".join(probs)
        self.log("PRECHECK", hold="ok", hips_mm=st.get("hips_mm"), ref=r6(ref))
        return True, "预检通过：HOLD/FSM=2/17轴/推流 %.0f Hz" % float(st.get("rate_hz") or 0)

    def _side_segments(self, side):
        names = []
        for p in self.plan["phases"]:
            if p["name"].startswith(("raise_", "display_", "return_", "park_")) and p["name"].endswith(side):
                names.extend(p.get("segments") or [])
        return [self.seg(n) for n in names]

    # ---- 仿真保持器 ----
    def _sim_start(self):
        if not self.args.sim:
            return
        st = read_hold_state() or {}
        self.sim_state = dict(st)
        self.sim_state.update({"pid": 99999, "updated": time.time(), "phase": "HOLD", "fsm": 2,
                               "upper_enabled": 17, "alarms": ["lift"], "rate_hz": 100.0,
                               "hips_mm": float(self.plan["state"]["hips_height_mm"])})
        w = float(self.plan["state"]["waist_deg"])
        ref = list(self.sim_state.get("ref_deg") or [])
        if len(ref) != 17:
            ref = [0.0] * 17
            ref[1:8] = list(self.plan["state"]["left_arm_deg"])
            ref[8:15] = list(self.plan["state"]["right_arm_deg"])
            ref[15:17] = list(self.plan["state"]["head_deg"])
        ref[0] = w
        self.sim_state["ref_deg"] = ref
        self.sim_state["q_now_deg"] = list(ref)
        self._sim_write()

    def _sim_write(self):
        self.sim_state["updated"] = time.time()
        tmp = self.state_file + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.sim_state, f)
        os.replace(tmp, self.state_file)

    def _sim_set(self, side=None, q7=None, head=None):
        ref = list(self.sim_state.get("ref_deg") or [])
        if side is not None:
            i = IDX[side]
            ref[i:i + 7] = [float(v) for v in q7]
        if head is not None:
            ref[15:17] = [float(v) for v in head]
        self.sim_state["ref_deg"] = ref
        self.sim_state["q_now_deg"] = list(ref)
        self._sim_write()

    # ---- 头部 ----
    def head_move(self, target):
        st = self.hold_state()
        ref = st.get("ref_deg") or []
        if len(ref) != 17:
            return False, "读不到 17 轴参考"
        dmax = max(abs(ref[15 + k] - target[k]) for k in range(2))
        if dmax < 0.1:
            return True, "头部已在目标"
        self.counter += 1
        cid = int(time.time() * 1000) % 1000000000 + self.counter
        dur = max(1.2, dmax / 8.0 * 1.2)
        if self.args.sim:
            self._sim_set(head=target)
            self.log("HEAD-DONE", target=r6(target), sim=True)
            return True, "仿真头部到位 %s" % r6(target)
        cmd = {"id": cid, "cmd": "move", "axes": {"head": [float(v) for v in target]},
               "dur_s": dur, "profile": "linear", "motion_class": "fine"}
        HCMD.write_cmd(cmd, self.cmd_file)
        self.log("HEAD-START", target=r6(target), dur_s=round(dur, 2))
        status, info = HCMD.wait_result(cid, max(8.0, dur + 15.0), self.state_file)
        time.sleep(0.3)
        st = self.hold_state()
        ref = st.get("ref_deg") or []
        q = st.get("q_now_deg") or []
        if status != "DONE":
            return False, "头部 %s：%s" % (status, info.get("reason") or info.get("note") or "")
        if len(ref) != 17 or len(q) != 17:
            return False, "头部到位后状态不完整"
        e_ref = max(abs(ref[15 + k] - target[k]) for k in range(2))
        e_meas = max(abs(q[15 + k] - target[k]) for k in range(2))
        if e_ref > 0.5 or e_meas > 3.0:
            return False, "头部参考差 %.2f° / 实测差 %.2f°" % (e_ref, e_meas)
        self.log("HEAD-DONE", target=r6(target), measured=r6(q[15:17]))
        return True, "头部到位"

    # ---- 臂 ----
    def arm_move(self, s):
        side = "left" if s["group"] == "left_arm" else "right"
        st = self.hold_state()
        ref = st.get("ref_deg") or []
        if len(ref) != 17:
            return False, "读不到保持器 17 轴参考"
        dev = max(abs(ref[IDX[side] + k] - s["q0_deg"][k]) for k in range(7))
        if dev > REF_CHAIN_TOL_DEG:
            return False, "段 %s：保持器参考与段起点偏差 %.2f°" % (s["name"], dev)
        self.counter += 1
        cid = int(time.time() * 1000) % 1000000000 + self.counter
        if self.args.sim:
            self._sim_set(side=side, q7=s["q1_deg"])
        else:
            cmd = {"id": cid, "cmd": "move", "axes": {s["group"]: [float(v) for v in s["q1_deg"]]},
                   "expect_now_deg": {s["group"]: [float(v) for v in s["q0_deg"]]},
                   "dur_s": float(s["dur_s"]), "motion_class": "fine"}
            HCMD.write_cmd(cmd, self.cmd_file)
            self.log("ARM-START", seg=s["name"], dur_s=s["dur_s"], dmax=s["dmax_deg"])
            status, info = HCMD.wait_result(cid, max(10.0, float(s["dur_s"]) + 15.0), self.state_file)
            time.sleep(0.4)
        st = self.hold_state()
        ok, why = TR.gate_segment(status if not self.args.sim else "DONE",
                                  info if not self.args.sim else {}, s, st, IDX[side])
        self.log("ARM-DONE" if ok else "ARM-FAIL", seg=s["name"], why=why)
        return ok, why

    def run_segments(self, names):
        for nm in names:
            ok, why = self.arm_move(self.seg(nm))
            if not ok:
                return False, why
        return True, "全部臂段到位"

    # ---- 手 ----
    def hand_move(self, side, q6, what):
        if self.hand is None:
            print("    [HAND] %s：跳过（无手控/仿真）" % what)
            return True, "跳过手部"
        m = self.hand.move(side, q6, what)
        print("    [HAND] %s：%s" % (what, m[1]))
        return m

    def hand_restore(self, side, what):
        st = self.plan.get("state") or {}
        q6 = st.get("hand6_%s_deg" % side) or st.get("hand6_deg")
        if q6 is None:
            print("    [HAND] %s：没有起始手型读数，跳过" % what)
            return True, "跳过（无起始手型）"
        return self.hand_move(side, q6, what)

    # ---- 人在环 ----
    def wait_human(self, reset):
        f = RESET_FILE if reset else CONTINUE_FILE
        try:
            os.remove(f)
        except OSError:
            pass
        t0 = time.time()
        deadline = t0 + float(self.args.hold_s) if (reset and self.args.hold_s > 0) else None
        print("\n" + "=" * 78)
        if reset:
            print("展示位保持中。请把纪念品放到指定位置并拍照。")
            print("复位前请先取走纪念品（复位会移动手臂，未取走可能掉落）。")
            print("取走后按 Enter，或另开终端执行： touch %s" % f)
            print("（也可用 --hold-s 自动定时复位；Ctrl+C 只停程序、不复位）")
        else:
            print("已到检查点。确认后按 Enter，或另开终端执行： touch %s" % f)
        print("=" * 78, flush=True)
        if self.hand is not None and getattr(self.hand, "keep_error", None):
            print("[WARN] 手部保持流已停：%s（手指可能松弛，请确认握持/摆放）" % self.hand.keep_error)
        if self.args.sim:
            print("（仿真模式：不等待，直接继续）")
            return True
        while True:
            if os.path.exists(f):
                try:
                    os.remove(f)
                except OSError:
                    pass
                print("检测到复位/继续文件，继续。")
                return True
            if deadline is not None and time.time() >= deadline:
                print("保持时间到，自动继续复位。")
                return True
            try:
                if sys.stdin is not None and sys.stdin.isatty():
                    r, _, _ = select.select([sys.stdin], [], [], 0.5)
                    if r:
                        sys.stdin.readline()
                        print("收到 Enter，继续。")
                        return True
                else:
                    time.sleep(0.5)
            except Exception:
                time.sleep(0.5)

    def execute(self):
        self._sim_start()
        ok, why = self.precheck()
        if not ok:
            print("[BLOCK] " + why)
            return 2
        phases = self.plan["phases"]
        n = len(phases)
        for idx, ph in enumerate(phases, 1):
            nm = ph["name"]
            print("[%d/%d] %s" % (idx, n, nm))
            if nm == "hold":
                self.wait_human(True)
                continue
            if nm == "head_set":
                ok, why = self.head_move(ph["head_deg"])
            elif nm == "head_rest":
                ok, why = self.head_move(ph["head_deg"])
            elif nm.startswith(("raise_", "display_", "return_", "park_")):
                ok, why = self.run_segments(ph["segments"])
            elif nm.startswith("hand_restore_"):
                side = nm.split("_")[-1]
                ok, why = self.hand_restore(side, ph["what"])
            elif nm.startswith("hand_"):
                side = nm.split("_")[-1]
                ok, why = self.hand_move(side, ph["q6"], ph["what"])
            else:
                ok, why = False, "未知相位 %s" % nm
            if not ok:
                print("[STOP] %s 失败：%s（保持器仍在 HOLD；请人工确认）" % (nm, why))
                return 3
        print("\n完成：已回到起始关节角，手型/头部已还原。")
        return 0

    def close(self):
        if self.hand is not None:
            try:
                self.hand.close()
            except Exception:
                pass


# ============================================================================ main
def main():
    global SPEED, STATE_FILE
    ap = argparse.ArgumentParser(description="拍照姿态：托盘/火炬/双臂呈献/招手（P1–P4）")
    ap.add_argument("--pose", default="tray", help="姿态名：%s / all" % ", ".join(POSE_ORDER))
    ap.add_argument("--list", action="store_true", help="列出姿态")
    ap.add_argument("--go", action="store_true", help="真正执行（默认干跑）")
    ap.add_argument("--sim", action="store_true", help="离线仿真：用本地假保持器跑完整状态机（不连 DDS）")
    ap.add_argument("--out", default=os.path.join(HERE, "out"), help="计划/日志输出目录")
    ap.add_argument("--table-z", type=float, default=None, help="桌面高度（基座系 mm），默认 -35")
    ap.add_argument("--hold-s", type=float, default=0.0, help="展示位保持秒数；0=等 Enter/复位文件")
    ap.add_argument("--no-hand", action="store_true", help="不动手（仅臂）")
    ap.add_argument("--no-head", action="store_true", help="不动头（保持起始头姿；用于头部线缆/机械受限的现场）")
    ap.add_argument("--waist-deg", type=float, default=None,
                    help="设计腰角（deg）。只用于没有单独 waist 字段的姿态；带 waist 的姿态以姿态表为准。"
                         "真机需先用 F710 把腰摆到该角度，再起保持器；程序不会自己转腰。")
    ap.add_argument("--pause", default="", help="在这些相位后暂停等 Enter（逗号分隔）")
    ap.add_argument("--speed", type=float, default=SPEED, help="臂峰值角速度 deg/s（默认 6）")
    ap.add_argument("--skip-precheck", action="store_true", help="跳过保持器预检（仅调试）")
    args = ap.parse_args()
    args.pause = tuple(x.strip() for x in args.pause.split(",") if x.strip())
    SPEED = float(args.speed)
    if SPEED <= 0 or SPEED > 8.0:
        print("[BLOCK] --speed 只允许 (0, 8]（保持器 fine 上限 8°/s）")
        return 2
    if args.list:
        for k in POSE_ORDER:
            p = POSES[k]
            print("%-6s %-10s waist=%-5s %s" % (k, p["title"], p.get("waist", "state"), p["desc"]))
        return 0
    names = POSE_ORDER if args.pose == "all" else [args.pose]
    bad = [n for n in names if n not in POSES]
    if bad:
        print("[BLOCK] 未知姿态 %s（可选：%s）" % (bad, ", ".join(POSE_ORDER)))
        return 2
    if args.go and args.sim:
        print("[BLOCK] --go 与 --sim 不能同时用")
        return 2
    if args.go and args.pose == "all":
        print("[BLOCK] --go 一次只执行一个姿态（--pose tray/torch/dual/wave）。")
        print("        左臂起始实测可能略超官方限位，回位目标会被夹到限位内，多姿态连跑需重新规划。")
        return 2
    os.makedirs(args.out, exist_ok=True)

    st = read_hold_state()
    if not st and not args.sim:
        print("[BLOCK] 读不到保持器状态（%s）。请先启动保持器并进入 HOLD。" % STATE_FILE)
        return 2
    if not args.skip_precheck and not args.sim:
        for k, good in (("phase", "HOLD"), ("fsm", 2)):
            if st.get(k) != good:
                print("[BLOCK] 保持器 %s=%s，要求 %s" % (k, st.get(k), good))
                return 2
    ref = st.get("ref_deg") or []
    qnow = st.get("q_now_deg") or []
    if len(ref) != 17:
        if args.sim:
            ref = [0.0] * 17
            ref[1:8] = [4.924211221742353, 4.357114275334534, -65.7145409104458, 88.22760256580571,
                        -67.66994893773959, 4.238398757370542, -1.6903830271189457]
            ref[8:15] = [9.956872187126168, -1.7004165750096945, -0.8558363633809377, 81.04508491764702,
                         4.17786279075672, -5.743307997577792, -2.7161203461039505]
            ref[15:17] = [1.3098253771333452, 20.44867198344304]
        else:
            print("[BLOCK] 保持器状态缺少 17 轴 ref_deg")
            return 2
    waist = float(args.waist_deg) if args.waist_deg is not None else float(ref[0])
    head0 = [float(ref[15]), float(ref[16])]
    qL = [float(v) for v in ref[1:8]]
    qR = [float(v) for v in ref[8:15]]
    hips = float(st.get("hips_mm") or 0.0) if st else 503.371
    table_z = float(args.table_z) if args.table_z is not None else TABLE_Z_REF

    # 仿真：把初始状态拷到 out/sim_hold_state.json，绝不写测试数据/真保持器状态
    sim_init = None
    sim_state_path = None
    if args.sim:
        sim_init = dict(st) if st else {}
        sim_state_path = os.path.join(args.out, "sim_hold_state.json")
        with open(sim_state_path, "w") as f:
            json.dump(sim_init, f)
        HCMD.CH.STATE_FILE = sim_state_path
        STATE_FILE = sim_state_path
        print("仿真状态文件：%s（每个姿态开始前重置）" % sim_state_path)

    TR.SORTING = SORTING
    if os.environ.get("POSE_JOINT_LIMIT"):
        TR.LIMITS = os.environ["POSE_JOINT_LIMIT"]
        HCMD.CH.LIMITS = os.environ["POSE_JOINT_LIMIT"]
    arm = TR.Arm(waist, SPEED, arm="right_arm")
    kin = arm.kin
    global KIN_MOD
    KIN_MOD = arm.K
    print("=" * 86)
    print("拍照姿态规划  腰=%.2f°  头起始=[%.1f, %.1f]°  桌面 z=%.0f  hips=%.1f" % (
        waist, head0[0], head0[1], table_z, hips))
    print("左臂起始=%s  右臂起始=%s" % (r6(qL), r6(qR)))
    print("=" * 86)

    # 手型限位预检（只在库可用时）
    hand_limits_ok = True
    if not args.no_hand:
        try:
            import atom_skill.tools.hand_ctl as HCTL
            for name in POSE_ORDER:
                for side in ("left", "right"):
                    q6 = ((POSES[name].get("arms") or {}).get(side) or {}).get("hand")
                    if not q6:
                        continue
                    for i, v in enumerate(q6):
                        lo, hi = HCTL.LIMITS_DEG[HCTL.ROLES[i]]
                        if not (lo <= v <= hi):
                            print("[BLOCK] %s %s 手型第 %d 通道 %.1f° 超出 [%.1f, %.1f]" % (name, side, i + 1, v, lo, hi))
                            hand_limits_ok = False
        except Exception as e:
            print("    [WARN] 无法读 hand_ctl 限位（%s），继续但请在 PC2 上复核" % e)
    if not hand_limits_ok:
        return 2

    # 干跑时尝试读一次起始手型（无 DDS 就留空）
    hand6_start = None
    hand6_start_L = None
    if not args.no_hand and not args.sim:
        try:
            from atom_skill.tools.calibrate_a2 import ReadOnlyAtomDDS
            from atom_skill.tools import hand_ctl as HCTL
            dds = ReadOnlyAtomDDS()
            time.sleep(0.3)
            q, _ = HCTL.fresh_hands_q_deg(dds)
            dds.close()
            if q is not None:
                hand6_start = [round(float(v), 1) for v in q[0:6]]
                hand6_start_L = [round(float(v), 1) for v in q[6:12]]
                print("起始手型：右 %s  左 %s" % (hand6_start, hand6_start_L))
        except Exception as e:
            print("    [WARN] 干跑读不到手状态（%s）；上机时 --go 前会再读" % e)

    plans = []
    for name in names:
        print("\n" + "-" * 86)
        print("%s  %s" % (POSES[name]["title"], POSES[name]["desc"]))
        print("-" * 86)
        planner = Planner(kin, waist, head0, qL, qR, hips, table_z, no_head=args.no_head)
        try:
            plan = planner.plan(name)
        except RuntimeError as e:
            print("[BLOCK] " + str(e))
            return 2
        plan["state"]["hand6_deg"] = hand6_start
        plan["state"]["hand6_right_deg"] = hand6_start
        plan["state"]["hand6_left_deg"] = hand6_start_L
        plans.append(plan)

        print("  设计腰=%.1f°（真机需先用 F710 把腰摆到该角度，再起保持器）" % plan["state"]["waist_deg"])
        print("  最终位：右 %s  左 %s  头 %s" % (
            r6(plan["goal"]["right_arm_deg"]), r6(plan["goal"]["left_arm_deg"]), r6(plan["goal"]["head_deg"])))
        print("  目标位自碰：%.1f mm %s" % (plan["final_check"]["min_mm"], plan["final_check"]["min_pair"]))
        print("  段清单：")
        for s in plan["segments"]:
            ck = s["check"]
            print("    %-14s q0=%s → q1=%s  dmax=%5.1f°  %.2fs  桌净空 %s 自碰 %.1f" % (
                s["name"], " ".join("%6.1f" % v for v in s["q0_deg"]),
                " ".join("%6.1f" % v for v in s["q1_deg"]), s["dmax_deg"], s["dur_s"],
                ck["table_min_mm"], ck["self_min_mm"]))

        # 保持器 validate_move 对拍
        try:
            CH = HCMD.CH
            if os.path.exists(CH.LIMITS):
                lim = CH.load_limits()
                print("  ctrl_hold.validate_move 对拍：")
                okall = True
                for s in plan["segments"]:
                    side = "left" if s["group"] == "left_arm" else "right"
                    cmd = {"cmd": "move", "axes": {s["group"]: s["q1_deg"]},
                           "expect_now_deg": {s["group"]: s["q0_deg"]},
                           "dur_s": s["dur_s"], "motion_class": "fine"}
                    q_ref17 = [0.0] * 17
                    q_ref17[IDX[side]:IDX[side] + 7] = s["q0_deg"]
                    q_ref17_rad = [math.radians(v) for v in q_ref17]
                    okv, whyv = CH.validate_move(cmd, q_ref17_rad, list(q_ref17_rad), lim, "HOLD", False, False)
                    print("    %-14s %s %s" % (s["name"], "OK" if okv else "REJECT", "" if okv else whyv))
                    okall = okall and okv
                if not okall:
                    print("[BLOCK] 保持器会拒绝某些段")
                    return 2
            else:
                print("  （无官方 jointLimit.json，跳过 validate_move 对拍）")
        except Exception as e:
            print("  validate_move 对拍跳过：%s" % e)

        plan_path = os.path.join(args.out, "pose_plan_%s_%s.json" % (name, time.strftime("%Y%m%d_%H%M%S")))
        json.dump(plan, open(plan_path, "w", encoding="utf-8"), indent=2, ensure_ascii=False)
        print("  计划：%s" % plan_path)

    if not args.go and not args.sim:
        print("\n干跑完成：未发送任何指令。确认后用 --go 执行，或用 --sim 离线跑状态机。")
        return 0

    # ---- 执行 / 仿真 ----
    if not args.sim and not args.skip_precheck:
        st2 = read_hold_state()
        if st2.get("phase") != "HOLD" or st2.get("fsm") != 2:
            print("[BLOCK] 规划期间状态变化：phase=%s fsm=%s" % (st2.get("phase"), st2.get("fsm")))
            return 2

    hand = None
    if not args.no_hand and not args.sim:
        try:
            hand = HandDriver(args.out)
        except Exception as e:
            print("[BLOCK] 手部初始化失败：%s" % e)
            return 2
        q = hand.q12()
        if q is None:
            print("[BLOCK] 手部预检失败：读不到 hands/state")
            hand.close()
            return 2
        hand6_start = [round(float(v), 1) for v in q[0:6]]
        hand6_start_L = [round(float(v), 1) for v in q[6:12]]
        for p in plans:
            p["state"]["hand6_deg"] = hand6_start
            p["state"]["hand6_right_deg"] = hand6_start
            p["state"]["hand6_left_deg"] = hand6_start_L
        print("手部预检：实测右 %s 左 %s" % (hand6_start, hand6_start_L))

    # all 模式：按顺序逐姿态执行；每个姿态结束后已回到起始位
    rc = 0
    for i, plan in enumerate(plans):
        if len(plans) > 1:
            print("\n" + "#" * 86)
            print("# 姿态 %d/%d：%s" % (i + 1, len(plans), plan["title"]))
            print("#" * 86)
        if args.sim and sim_init is not None:
            with open(sim_state_path, "w") as f:
                json.dump(sim_init, f)
        runner = Runner(args, plan, st, hand)
        try:
            rc = runner.execute()
        except KeyboardInterrupt:
            print("\n[INTERRUPT] 用户中断：臂保持器仍在 HOLD；手部保持流已停。未自动复位。")
            rc = 4
        finally:
            if hand is not None:
                try:
                    hand.keepalive_stop()
                except Exception:
                    pass
        if rc != 0:
            break
    if hand is not None:
        hand.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
