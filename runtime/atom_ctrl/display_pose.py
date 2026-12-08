#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""展示姿态程序（右臂）：从当前保持位 → 高位过渡点 → 掌心上仰的“托盘 + 四指/拇指护栏”姿态 → 保持拍照 → 原路复位。

设计目标
  * 手掌在身前平举，肘保持弯曲（不是直臂），掌心朝上；四指上翘、拇指翻到食指侧斜竖，形成三面护栏；
  * 纪念品由人放到掌心（很轻），程序在展示位保持不动，拍照/放取完成后按 Enter 或创建复位文件，原路回到起始关节角；
  * 复用现有规划/执行基础设施：task_run 的 Arm/Hand 封装与关卡、ctrl_hold 的 100 Hz 保持器、self_collision_check 的自碰球链；
  * 仅右臂。不切状态机、不动腰/头/腿/升降，只经 /tmp/atom_ctrl_hold.cmd 和 rt/hands/cmd。

运动分段（全部为关节空间直线，smoothstep 由保持器执行；单段单关节 ≤60°）
  1 raise   起始 → 高位过渡点 swing（x=300, y=-195, 离桌 365；保持起始手型）
  2 hand    在 swing 摆展示手型（四指 120°、拇指弯 20°/转 130°）
  3 display swing → 展示位（x=430, y=-195, 离桌 305；掌心朝上、手指朝前）
  4 hold    保持展示位，等人放纪念品/拍照；取走纪念品后按 Enter 或 touch /tmp/atom_display_reset
  5 return  展示位 → swing（仍保持展示手型）
  6 restore 在 swing 还原起始手型
  7 park    swing → 起始关节角（还原手型）

安全
  * 规划阶段逐点检查：桌面净空、自碰球链、软限位盒、关节限位、单段行程；
  * 执行前预检：保持器 HOLD / FSM=2 / 上肢 17/17 / 推流 ≥90 Hz / 仅 lift 告警 / 首段起点=参考 ≤3°；
  * 不在展示位自动复位：必须由人确认已取走纪念品（Enter 或复位文件），避免复位时把纪念品甩落；
  * 任一段失败立即停住（保持器继续 HOLD），不自动继续。

用法（PC2，calib_clean venv，保持器已 HOLD、FSM=2、右手前方留空）：
  PY=~/atom_calib_clean/.venv/bin/python
  $PY ~/atom_ctrl/display_pose.py                          # 干跑：只规划 + 打印，不发任何指令
  $PY ~/atom_ctrl/display_pose.py --go                     # 进入展示位并保持；按 Enter/复位文件后复位
  $PY ~/atom_ctrl/display_pose.py --go --hold-s 120        # 保持 120 s 后自动复位（仍可 Enter 提前）
  $PY ~/atom_ctrl/display_pose.py --hand-test              # 只到 swing，摆展示手型后还原（验证手型，不上展示位）
  $PY ~/atom_ctrl/display_pose.py --pause raise --go       # 到 swing 后暂停，确认后再继续
退出码：0 完成；2 预检/规划失败（未动）；3 执行中失败；4 用户中断。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import select
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
# 本地离线测试可用环境变量指到工作区镜像；PC2 上不设即为正式路径
SORTING = os.environ.get("DISPLAY_SORTING", os.path.expanduser("~/atom_sorting"))
CALIB = os.environ.get("DISPLAY_CALIB", os.path.expanduser("~/atom_calib_clean"))
CTRL_DIR = os.environ.get("DISPLAY_CTRL_DIR", HERE)
TASK_RUN_DIR = os.environ.get("DISPLAY_TASK_RUN_DIR", HERE)
sys.path.insert(0, os.path.join(SORTING, "scripts"))
sys.path.insert(0, SORTING)
sys.path.insert(0, CALIB)
sys.path.insert(0, TASK_RUN_DIR)
sys.path.insert(0, CTRL_DIR)

import hold_cmd as HCMD  # noqa: E402
import task_run as TR  # noqa: E402

# 本地离线演练：允许把保持器的状态/指令文件换到工作区临时目录
if os.environ.get("DISPLAY_STATE_FILE"):
    HCMD.CH.STATE_FILE = os.environ["DISPLAY_STATE_FILE"]
if os.environ.get("DISPLAY_CMD_FILE"):
    HCMD.CH.CMD_FILE = os.environ["DISPLAY_CMD_FILE"]
CMD_FILE, STATE_FILE = HCMD.paths(False)

# ============================================================================ 姿态常量
GUARD_Q6 = [120.0, 120.0, 120.0, 120.0, 20.0, 130.0]
PALM_UP_RPY = [90.0, 0.0, 0.0]        # TCP 系：Y=掌法线朝上，X=手指朝前，Z=指向右侧
DISPLAY_XY = (430.0, -195.0)
DISPLAY_ABOVE_TABLE = 305.0           # 掌心 TCP 离桌高度（桌面 z=-35 时 TCP z=270）
SWING_XY = (300.0, -195.0)
SWING_ABOVE_TABLE = 365.0             # 高位过渡点（桌面以上）
TABLE_Z_REF = -35.0                   # 12-04 现场桌面在基座系的高度（hips≈503 mm）
TABLE_EDGE_X = 365.0
TABLE_X1, TABLE_Y0, TABLE_Y1 = 931.0, -360.0, 725.0
TABLE_MARGIN = 25.0                   # 手/臂球到桌面的最小净空
SELF_MIN_MM = 20.0                    # 自碰球链最小距离
JOINT_R, LINK_R = 40.0, 35.0          # 与 plan_task 的包络半径一致
LINK_STEP = 20.0
TORSO_Z = 0.1833
HAND_R = 130.0                        # 掌心 TCP 处的保守手球（覆盖四指/拇指）
MAX_STEP = 60.0                       # 单段单关节行程（保持器上限 100°）
SPEED = 6.0                           # 精动作峰值角速度 deg/s（保持器 fine 上限 8）
ARM = "right_arm"
IDX0 = 8
RESET_FILE = "/tmp/atom_display_reset"
CONTINUE_FILE = "/tmp/atom_display_continue"
KIN_MOD = None                        # 由 main 指向 task_run.Arm 加载的 kinematics 模块（含 make_se3/rot_*）

# 自碰撞球链（与 work/.../scripts/self_collision_check.py 同一套半径/规则，避免依赖两个 atom_skill 包）
R_UPPER, R_FORE, R_HAND = 0.028, 0.024, 0.022
R_TORSO, R_HEAD = 0.090, 0.090


def _seg_balls(p0, p1, n, r, tag):
    return [("%s%d" % (tag, k), p0 + (p1 - p0) * (k / (n - 1)), r) for k in range(n)]


def _arm_balls(kin, waist, q7, side):
    T = KIN_MOD.make_se3([0.0, 0.0, TORSO_Z], KIN_MOD.rot_z(math.radians(waist)))
    joints = [T[:3, 3].copy()]
    for i, (xyz, axis, _lo, _hi) in enumerate(kin._chain(side)):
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


def self_check_pose(kin, waist, left7, right7, head_deg):
    lb, rb, body = _arm_balls(kin, waist, left7, "left_arm"), _arm_balls(kin, waist, right7, "right_arm"), _body_balls(waist, head_deg)
    pairs = []
    for a in lb:
        for b in rb:
            pairs.append((_d(a, b), a[0], b[0]))
    for a in lb + rb:
        for b in body:
            if a[0].endswith("_upper0") and b[0].startswith(("torso", "head")):
                continue
            pairs.append((_d(a, b), a[0], b[0]))
    for balls, side in ((lb, "left_arm"), (rb, "right_arm")):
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


def self_check_path(kin, q0, q1, waist, head_deg, left7, n=18):
    worst = None
    viol = []
    a, b = np.array(q0, float), np.array(q1, float)
    for k in range(n + 1):
        t = k / n
        s = t * t * (3.0 - 2.0 * t)
        r = self_check_pose(kin, waist, left7, (a + (b - a) * s).tolist(), head_deg)
        if worst is None or r["min_mm"] < worst["min_mm"]:
            worst = r
        if r["danger"]:
            viol.append(r)
    return worst, viol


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
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    k = int(math.ceil(mx / max_step))
    if k <= 1:
        return [list(map(float, q0)), list(map(float, q1))]
    return [[float(a + (b - a) * smooth(i / k)) for a, b in zip(q0, q1)] for i in range(k + 1)]


def seg_dur(q0, q1, speed=SPEED):
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    return mx, math.ceil(max(1.2, 1.5 * mx / speed) * 1.02 * 100) / 100.0


def pose6(kin, q, waist):
    return [float(v) for v in kin.fk_arm_pose(ARM, list(q), waist_q_deg=waist, use_tcp=True)]


def frames(kin, q, waist):
    """右臂各关节系（基座系，m）。与 plan_task.envelope 同一套链。"""
    make_se3, rot_axis, rot_z = KIN_MOD.make_se3, KIN_MOD.rot_axis, KIN_MOD.rot_z
    T = make_se3([0.0, 0.0, TORSO_Z], rot_z(math.radians(waist)))
    out = [T.copy()]
    for i, (xyz, axis, _lo, _hi) in enumerate(kin._chain(ARM)):
        T = T @ make_se3(xyz, rot_axis(axis, np.radians(float(q[i]))))
        out.append(T.copy())
    return out


def envelope_points(kin, q, waist):
    """球链近似：关节球 r=40、连杆球 r=35、掌心 TCP 手球 r=130。返回 [(x,y,z,r,kind)]，mm。"""
    fr = frames(kin, q, waist)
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
    Tt = fr[7] @ kin.tcp_se3[ARM] if hasattr(kin, "tcp_se3") else None
    if Tt is None:
        Tt = fr[7]
    p = Tt[:3, 3] * 1000.0
    pts.append((p[0], p[1], p[2], HAND_R, "hand"))
    return pts, fr


def joint_limits_deg(kin):
    # 与保持器一致：用 SDK jointLimit.json（下标 20..26 = 右臂）而不是 URDF 链宽限位；
    # 2026-12-04 21:39 干跑发现 URDF 允许肘 −33.6°，保持器按 SDK 限位拒收。
    p = os.environ.get("DISPLAY_JOINT_LIMITS") or os.path.expanduser(
        "~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json")
    if os.path.exists(p):
        raw = json.load(open(p))
        return [(math.degrees(float(raw[20 + k]["min_angle"])),
                 math.degrees(float(raw[20 + k]["max_angle"]))) for k in range(7)]
    return [(float(lo) * 180.0 / math.pi, float(hi) * 180.0 / math.pi) for _xyz, _axis, lo, hi in kin._chain(ARM)]


def limits_bad(q7, lim, tol=0.5):
    bad = []
    for k, (lo, hi) in enumerate(lim):
        if not (lo + tol <= float(q7[k]) <= hi - tol):
            bad.append("j%d=%.1f°∉[%.1f,%.1f]" % (k + 1, q7[k], lo, hi))
    return bad


def check_path(kin, q0, q1, waist, head_deg, left7, table_z, exempt_box=False, n=36, verbose=True):
    """逐点检查：桌面净空、自碰球链、软限位盒、关节限位、单段行程。"""
    lim = joint_limits_deg(kin)
    lim_box = {"x": (180.0, 620.0), "y": (-520.0, 140.0), "z": (-140.0, 550.0)}
    tmin, tbad, tworst = 1e9, 0, None
    obad = 0
    obworst = None
    sbad = []
    box_bad = 0
    for s in range(n + 1):
        q = [a + (b - a) * smooth(s / n) for a, b in zip(q0, q1)]
        pts, fr = envelope_points(kin, q, waist)
        for (x, y, z, r, kind) in pts:
            if TABLE_EDGE_X <= x <= TABLE_X1 and TABLE_Y0 <= y <= TABLE_Y1:
                cl = z - r - (table_z + TABLE_MARGIN)
                if cl < tmin:
                    tmin, tworst = cl, (s / n, x, y, z - r, kind)
                if cl < 0:
                    tbad += 1
        p = fr[7] @ kin.tcp_se3[ARM]
        tcp = p[:3, 3] * 1000.0
        # 盒检查：整段豁免（起始/复位段，起止姿态可能本来就在盒外，例如手臂自然下垂）
        if not exempt_box:
            if not (lim_box["x"][0] <= tcp[0] <= lim_box["x"][1] and lim_box["y"][0] <= tcp[1] <= lim_box["y"][1]
                    and lim_box["z"][0] <= tcp[2] <= lim_box["z"][1]):
                box_bad += 1
        lb = limits_bad(q, lim, tol=10.0 if (s == 0 and exempt_box) else 0.5)
        if lb:
            sbad.append((s / n, lb))
    worst_path, vlist = self_check_path(kin, list(q0), list(q1), waist, head_deg, left7, 18)
    step = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    self_min = float(worst_path["min_mm"]) if worst_path else -1.0
    # 单段行程在 build_plan 按 60° 拆分后逐段检查；这里只查几何
    ok = (tbad == 0 and (self_min >= SELF_MIN_MM) and (len(vlist) == 0) and (box_bad == 0) and not sbad)
    if verbose:
        print("    路径 q[0]=%s → q[1]=%s：桌面净空 %5s mm 穿桌 %-2d 自碰 %5.1f mm 危险 %d 盒外 %d 限位 %s 单段 %.1f°  %s" % (
            " ".join("%.0f" % v for v in q0[:3]), " ".join("%.0f" % v for v in q1[:3]),
            ("%.0f" % tmin) if tmin < 1e8 else "桌外", tbad, self_min, len(vlist), box_bad,
            "OK" if not sbad else sbad[0][1][0], step, "OK" if ok else "FAIL"))
    return {"ok": bool(ok), "table_min_mm": (None if tmin >= 1e8 else round(tmin, 1)), "table_viol": tbad,
            "self_min_mm": round(self_min, 1), "self_danger": len(vlist),
            "box_out": box_bad, "limits_bad": sbad, "step_deg": round(step, 1),
            "exempt_box": bool(exempt_box)}


# ============================================================================ 规划
def solve_swing(kin, q_start, p_start, waist, head_deg, left7, table_z):
    """高位过渡点：沿用起始手型（位置 IK），优先选离起始关节最近的解。"""
    targets = [(SWING_XY[0], SWING_XY[1], table_z + SWING_ABOVE_TABLE),
               (SWING_XY[0], SWING_XY[1], table_z + SWING_ABOVE_TABLE + 60.0),
               (260.0, -195.0, table_z + SWING_ABOVE_TABLE),
               (330.0, -195.0, table_z + SWING_ABOVE_TABLE + 60.0)]
    seeds = [q_start, [0.0] * 7, [0.0, 0.0, 0.0, 0.0, 90.0, 0.0, 0.0],
             [10.0, 0.0, 0.0, 60.0, 0.0, 0.0, 0.0], [0.0, -5.0, 0.0, -11.0, 94.0, -2.0, -11.0]]
    last = None
    for (x, y, z) in targets:
        p6 = [x, y, z, p_start[3], p_start[4], p_start[5]]
        cands = []
        for sd in seeds:
            try:
                r = kin.ik_arm(ARM, p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True,
                               position_only=True, max_iters=400)
            except Exception:
                continue
            if not r.success or r.pos_err_mm > 3.0:
                continue
            q = [float(v) for v in r.q_deg]
            if any(max(abs(a - b) for a, b in zip(q, c)) < 1.0 for c in cands):
                continue
            if limits_bad(q, joint_limits_deg(kin), tol=0.5):
                continue
            cands.append(q)
        cands.sort(key=lambda q: max(abs(a - b) for a, b in zip(q, q_start)))
        for q in cands[:8]:
            ck = check_path(kin, q_start, q, waist, head_deg, left7, table_z, exempt_box=True, verbose=False)
            if ck["ok"]:
                print("    过渡点 IK：q=%s  TCP=(%.0f, %.0f, %.0f)  限位余量 %.1f°" % (
                    [round(v, 1) for v in q], x, y, z, min(min(q[i] - joint_limits_deg(kin)[i][0],
                                                             joint_limits_deg(kin)[i][1] - q[i]) for i in range(7))))
                return q, p6, ck
            last = ck
        print("    过渡点 (%.0f, %.0f, %.0f) 无通过解%s" % (x, y, z, ("：" + str(last)) if last else ""))
    return None, None, last


def solve_display(kin, q_from, waist, head_deg, left7, table_z):
    """展示位：掌心正上（palm normal = +Z），手指朝前；优先选手腕自然、离过渡点近的解。"""
    heights = [DISPLAY_ABOVE_TABLE, DISPLAY_ABOVE_TABLE - 20.0, DISPLAY_ABOVE_TABLE + 20.0, DISPLAY_ABOVE_TABLE - 40.0]
    natural = [0.0, 0.0, 0.0, 0.0, 90.0, 0.0, 0.0]
    seeds = [natural, [0.0, -5.0, 0.0, -11.0, 94.0, -2.0, -11.0], [0.0] * 7, q_from,
             [10.0, 0.0, 0.0, 0.0, 90.0, 0.0, 0.0], [-10.0, 0.0, 0.0, -10.0, 90.0, 0.0, 0.0]]
    last = None
    for h in heights:
        p6 = [DISPLAY_XY[0], DISPLAY_XY[1], table_z + h] + PALM_UP_RPY
        cands = []
        for sd in seeds:
            try:
                r = kin.ik_arm(ARM, p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True, position_only=False, max_iters=500)
            except Exception:
                continue
            if not r.success or r.pos_err_mm > 1.0 or r.rot_err_deg > 0.5:
                continue
            q = [float(v) for v in r.q_deg]
            if any(max(abs(a - b) for a, b in zip(q, c)) < 1.0 for c in cands):
                continue
            if limits_bad(q, joint_limits_deg(kin), tol=0.5):
                continue
            # 排除“手臂绕到身后”的怪解：肩俯仰不要大幅向后，肘不要超过 -60°
            if q[0] > 25.0 or q[3] < -60.0:
                continue
            cands.append(q)
        # 先按离自然种子的距离排序（自然托盘位优先），同分再看离过渡点
        cands.sort(key=lambda q: (max(abs(a - b) for a, b in zip(q, natural)), max(abs(a - b) for a, b in zip(q, q_from))))
        for q in cands[:10]:
            ck = check_path(kin, q_from, q, waist, head_deg, left7, table_z, exempt_box=False, verbose=False)
            if ck["ok"]:
                print("    展示位 IK：q=%s  TCP=(%.0f, %.0f, %.0f)  离桌 %.0f  掌心朝上 %.1f°" % (
                    [round(v, 1) for v in q], p6[0], p6[1], p6[2], h, 0.0))
                return q, p6, ck
            last = ck
        print("    展示位高度 %.0f 无通过解%s" % (h, ("：" + str(last)) if last else ""))
    return None, None, last


def make_segments(name, q0, q1, exempt_box=False):
    pts = split_path(q0, q1, MAX_STEP)
    out = []
    for i in range(len(pts) - 1):
        mx, dur = seg_dur(pts[i], pts[i + 1], SPEED)
        out.append({"name": "%s#%d" % (name, i + 1) if len(pts) > 2 else name,
                    "group": ARM, "q0_deg": [round(v, 3) for v in pts[i]], "q1_deg": [round(v, 3) for v in pts[i + 1]],
                    "dmax_deg": round(mx, 2), "dur_s": dur, "holding": False, "speed_deg_s": SPEED,
                    "motion_class": "fine", "exempt_box": bool(exempt_box)})
    return out


def build_plan(kin, q_start, q_swing, q_disp, waist, head_deg, left7, table_z, hips_mm, q6_start):
    seg_raise = make_segments("raise", q_start, q_swing, exempt_box=True)
    seg_disp = make_segments("display", q_swing, q_disp)
    seg_ret = make_segments("return", q_disp, q_swing)
    seg_park = make_segments("park", q_swing, q_start, exempt_box=True)
    steps = []
    # 每个子段都验一次（与执行器逐段关卡一致）
    for nm, segs, exempt in (("raise", seg_raise, True), ("display", seg_disp, False),
                             ("return", seg_ret, False), ("park", seg_park, True)):
        for s in segs:
            ck = check_path(kin, s["q0_deg"], s["q1_deg"], waist, head_deg, left7, table_z,
                            exempt_box=exempt, n=18, verbose=False)
            s["check"] = ck
            steps.append((s["name"], ck))
            if not ck["ok"]:
                raise RuntimeError("子段 %s 路径检查失败：%s" % (s["name"], ck))
            if ck["step_deg"] > MAX_STEP + 0.01:
                raise RuntimeError("子段 %s 单关节行程 %.1f° > %.0f°" % (s["name"], ck["step_deg"], MAX_STEP))
    plan = {
        "plan": "display_pose_v1",
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "arm": "right",
        "ok": True,
        "units": "deg / mm",
        "table": {"z": table_z, "edge_x": TABLE_EDGE_X},
        "state": {"waist_deg": waist, "head_deg": head_deg, "hips_height_mm": hips_mm,
                  "right_arm_deg": [round(v, 3) for v in q_start], "hand6_deg": r6(q6_start)},
        "display": {"tcp": [round(v, 1) for v in pose6(kin, q_disp, waist)[:3]], "q_deg": [round(v, 3) for v in q_disp],
                    "rpy": PALM_UP_RPY, "hand6_deg": GUARD_Q6},
        "swing": {"tcp": [round(v, 1) for v in pose6(kin, q_swing, waist)[:3]], "q_deg": [round(v, 3) for v in q_swing]},
        "phases": [{"name": "raise", "segments": [s["name"] for s in seg_raise]},
                   {"name": "hand_guard"},
                   {"name": "display", "segments": [s["name"] for s in seg_disp]},
                   {"name": "hold"},
                   {"name": "return", "segments": [s["name"] for s in seg_ret]},
                   {"name": "hand_restore"},
                   {"name": "park", "segments": [s["name"] for s in seg_park]}],
        "segments": seg_raise + seg_disp + seg_ret + seg_park,
    }
    return plan


# ============================================================================ 执行
class Runner(object):
    def __init__(self, args, plan, st, hand):
        self.args = args
        self.plan = plan
        self.st = st
        self.hand = hand
        self.cmd_file, self.state_file = CMD_FILE, STATE_FILE
        self.log_path = os.path.join(args.out, time.strftime("display_run_%Y%m%d_%H%M%S.jsonl"))
        os.makedirs(args.out, exist_ok=True)
        self.counter = 0
        self.hand_stopped = False

    def log(self, ev, **kw):
        rec = {"t": round(time.time(), 2), "event": ev}
        rec.update(kw)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
        print("    [%s] %s %s" % (time.strftime("%H:%M:%S"), ev, " ".join("%s=%s" % (k, v) for k, v in kw.items())))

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
        if abs(float(st.get("hips_mm") or 0) - float(self.plan["state"]["hips_height_mm"])) > 5.0:
            probs.append("升降高度 %.1f 与规划时 %.1f 差 >5 mm" % (
                float(st.get("hips_mm") or 0), float(self.plan["state"]["hips_height_mm"])))
        ref = st.get("ref_deg") or []
        if len(ref) != 17:
            probs.append("保持器状态里没有 17 轴参考")
        else:
            q0 = self.plan["segments"][0]["q0_deg"]
            dev = max(abs(ref[IDX0 + k] - q0[k]) for k in range(7))
            if dev > TR.REF_CHAIN_TOL_DEG:
                probs.append("右臂参考与首段起点偏差 %.2f°（姿态变了，请重新规划）" % dev)
        if self.args.arm != "right":
            probs.append("本程序只支持右臂")
        if probs:
            return False, "；".join(probs)
        self.log("PRECHECK", hold="ok", hips_mm=st.get("hips_mm"), ref=r6(ref[IDX0:IDX0 + 7]))
        return True, "预检通过：HOLD/FSM=2/17轴/推流 %.0f Hz" % float(st.get("rate_hz") or 0)

    def arm_move(self, s):
        st = self.hold_state()
        ref = st.get("ref_deg") or []
        if len(ref) != 17:
            return False, "读不到保持器 17 轴参考"
        dev = max(abs(ref[IDX0 + k] - s["q0_deg"][k]) for k in range(7))
        if dev > TR.REF_CHAIN_TOL_DEG:
            return False, "段 %s：保持器参考与段起点偏差 %.2f°" % (s["name"], dev)
        self.counter += 1
        cid = int(time.time() * 1000) % 1000000000 + self.counter
        cmd = {"id": cid, "cmd": "move", "axes": {ARM: [float(v) for v in s["q1_deg"]]},
               "expect_now_deg": {ARM: [float(v) for v in s["q0_deg"]]}, "dur_s": float(s["dur_s"]),
               "motion_class": "fine"}
        HCMD.write_cmd(cmd, self.cmd_file)
        self.log("ARM-START", seg=s["name"], dur_s=s["dur_s"], dmax=s["dmax_deg"])
        status, info = HCMD.wait_result(cid, max(10.0, float(s["dur_s"]) + 15.0), self.state_file)
        time.sleep(0.4)
        st = self.hold_state()
        ok, why = TR.gate_segment(status, info, s, st, IDX0)
        self.log("ARM-DONE" if ok else "ARM-FAIL", seg=s["name"], why=why)
        return ok, why

    def run_segments(self, names):
        for nm in names:
            ok, why = self.arm_move(self.seg(nm))
            if not ok:
                return False, why
        return True, "全部臂段到位"

    def hand_move(self, q6, what):
        if self.hand is None:
            return True, "跳过手部（--no-hand）"
        m = self.hand.preshape(q6, speed=40.0, what=what)
        ok, why = TR.gate_preshape(m, q6)
        print("    [HAND] %s：%s" % (what, why))
        if ok:
            self.hand.keepalive_start()
        return ok, why

    def wait_human(self, reset):
        """等待 Enter 或复位文件；--hold-s 到点也返回。"""
        f = RESET_FILE if reset else CONTINUE_FILE
        try:
            os.remove(f)
        except OSError:
            pass
        t0 = time.time()
        deadline = t0 + float(self.args.hold_s) if (reset and self.args.hold_s > 0) else None
        print("\n" + "=" * 78)
        if reset:
            print("展示位保持中。请把纪念品放到掌心并拍照。")
            print("复位前请先取走纪念品（复位会移动手，未取走可能掉落）。")
            print("取走后按 Enter，或另开终端执行： touch %s" % f)
            print("（也可用 --hold-s 自动定时复位；Ctrl+C 只停程序、不复位）")
        else:
            print("已到检查点。确认后按 Enter，或另开终端执行： touch %s" % f)
        print("=" * 78, flush=True)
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
        ok, why = self.precheck()
        if not ok:
            print("[BLOCK] " + why)
            return 2
        print("[1/7] 起始 → 高位过渡点（保持起始手型）")
        segs = self.plan["phases"][0]["segments"]
        ok, why = self.run_segments(segs)
        if not ok:
            print("[STOP] raise 失败：%s（保持器仍在 HOLD；请人工确认）" % why)
            return 3
        if "raise" in self.args.pause:
            self.wait_human(False)
        print("[2/7] 摆展示手型（四指%s° / 拇指弯%.0f°/转%.0f°）" % (
            "/".join("%.0f" % v for v in GUARD_Q6[:4]), GUARD_Q6[4], GUARD_Q6[5]))
        ok, why = self.hand_move(GUARD_Q6, "展示手型")
        if not ok:
            print("[STOP] 手型未到位：%s（保持器仍在 HOLD；请人工确认）" % why)
            return 3
        if "hand_guard" in self.args.pause:
            self.wait_human(False)
        print("[3/7] 高位过渡点 → 展示位（掌心朝上）")
        segs = self.plan["phases"][2]["segments"]
        ok, why = self.run_segments(segs)
        if not ok:
            print("[STOP] display 失败：%s（保持器仍在 HOLD；请人工确认）" % why)
            return 3
        print("[4/7] 展示位保持")
        self.wait_human(True)
        print("[5/7] 展示位 → 高位过渡点（原路）")
        segs = self.plan["phases"][4]["segments"]
        ok, why = self.run_segments(segs)
        if not ok:
            print("[STOP] return 失败：%s（保持器仍在 HOLD；请人工确认）" % why)
            return 3
        print("[6/7] 还原起始手型")
        q6_start = self.plan["state"]["hand6_deg"]
        if q6_start is None:
            print("    （没有起始手型读数，跳入手部还原）")
        else:
            ok, why = self.hand_move(q6_start, "还原起始手型")
            if not ok:
                print("[STOP] 手型还原未到位：%s（保持器仍在 HOLD；请人工确认）" % why)
                return 3
        print("[7/7] 高位过渡点 → 起始关节角")
        segs = self.plan["phases"][6]["segments"]
        ok, why = self.run_segments(segs)
        if not ok:
            print("[STOP] park 失败：%s（保持器仍在 HOLD；请人工确认）" % why)
            return 3
        print("\n完成：已回到起始关节角，手型已还原。")
        return 0

    def close(self):
        if self.hand is not None:
            try:
                self.hand.close()
            except Exception:
                pass


# ============================================================================ main
def main():
    global SPEED, DISPLAY_ABOVE_TABLE
    ap = argparse.ArgumentParser(description="展示姿态：前举托盘 + 四指/拇指护栏（右臂）")
    ap.add_argument("--go", action="store_true", help="真正执行（默认干跑：只规划+打印）")
    ap.add_argument("--arm", choices=("right",), default="right", help="本版本只支持右臂")
    ap.add_argument("--out", default=os.path.join(HERE, "out"), help="计划/日志输出目录")
    ap.add_argument("--table-z", type=float, default=None,
                    help="桌面在基座系的高度（mm）；默认 -35（12-04 现场）。若升降高度变了，用 --table-z 或按差值修正")
    ap.add_argument("--display-h", type=float, default=DISPLAY_ABOVE_TABLE, help="展示位掌心离桌高度（默认 305）")
    ap.add_argument("--hold-s", type=float, default=0.0, help="展示位保持秒数；0=等 Enter/复位文件")
    ap.add_argument("--hand-test", action="store_true", help="只到高位过渡点摆展示手型再还原（验证手型，不上展示位）")
    ap.add_argument("--no-hand", action="store_true", help="不动手（仅臂；用于调试）")
    ap.add_argument("--pause", default="", help="在这些相位后暂停等 Enter：raise,hand_guard,display（逗号分隔）")
    ap.add_argument("--speed", type=float, default=SPEED, help="臂峰值角速度 deg/s（默认 6，保持器 fine 上限 8）")
    ap.add_argument("--skip-precheck", action="store_true", help="跳过保持器预检（仅调试，不推荐）")
    args = ap.parse_args()
    args.pause = tuple(x.strip() for x in args.pause.split(",") if x.strip())
    SPEED = float(args.speed)
    DISPLAY_ABOVE_TABLE = float(args.display_h)
    if SPEED <= 0 or SPEED > 8.0:
        print("[BLOCK] --speed 只允许 (0, 8]（保持器 fine 上限 8°/s）")
        return 2
    os.makedirs(args.out, exist_ok=True)

    st = read_hold_state()
    if not st:
        print("[BLOCK] 读不到保持器状态（%s）。请先启动保持器并进入 HOLD。" % STATE_FILE)
        return 2
    if not args.skip_precheck:
        for k, good in (("phase", "HOLD"), ("fsm", 2)):
            if st.get(k) != good:
                print("[BLOCK] 保持器 %s=%s，要求 %s" % (k, st.get(k), good))
                return 2
    ref = st.get("ref_deg") or []
    qnow = st.get("q_now_deg") or []
    if len(ref) != 17:
        print("[BLOCK] 保持器状态缺少 17 轴 ref_deg")
        return 2
    waist = float(ref[0])
    head_deg = [float(ref[15]), float(ref[16])]
    left7 = [float(v) for v in ref[1:8]]
    q_start = [float(v) for v in ref[IDX0:IDX0 + 7]]     # 用保持器参考（执行器同一条链），不用实测
    hips_mm = float(st.get("hips_mm") or 0.0)
    table_z = float(args.table_z) if args.table_z is not None else TABLE_Z_REF

    # 本地离线测试：允许从环境变量替换 task_run 的路径
    TR.SORTING = SORTING
    if os.environ.get("DISPLAY_JOINT_LIMIT"):
        TR.LIMITS = os.environ["DISPLAY_JOINT_LIMIT"]
        HCMD.CH.LIMITS = os.environ["DISPLAY_JOINT_LIMIT"]
    arm = TR.Arm(waist, SPEED, arm=ARM)
    kin = arm.kin
    global KIN_MOD
    KIN_MOD = arm.K
    p_start = pose6(kin, q_start, waist)
    print("=" * 86)
    print("展示姿态规划  右臂  桌面 z=%.0f  hips=%.1f  起始 TCP=(%.0f, %.0f, %.0f)  rpy=(%.0f, %.0f, %.0f)" % (
        table_z, hips_mm, p_start[0], p_start[1], p_start[2], p_start[3], p_start[4], p_start[5]))
    print("=" * 86)

    print("\n[1] 高位过渡点（保持起始手型）")
    q_swing, p_swing, ck_s = solve_swing(kin, q_start, p_start, waist, head_deg, left7, table_z)
    if q_swing is None:
        print("[BLOCK] 高位过渡点不可达/路径不安全")
        return 2

    print("\n[2] 展示位（掌心朝上，四指/拇指护栏）")
    q_disp, p_disp, ck_d = solve_display(kin, q_swing, waist, head_deg, left7, table_z)
    if q_disp is None:
        print("[BLOCK] 展示位不可达/路径不安全")
        return 2

    # 展示位的掌心是否真的朝上（用 TCP 系 Y 轴与竖直的夹角复核）
    Td = kin.fk_arm_se3(ARM, np.radians(q_disp), waist_q_rad=math.radians(waist), use_tcp=True)
    palm_up = math.degrees(math.acos(min(1.0, abs(float(Td[1, 2])))))
    tilt = math.degrees(math.acos(min(1.0, abs(float(Td[2, 2])))))
    print("    掌心朝上偏差 %.2f°（要求 ≤0.5°）；手 Z 轴与竖直夹角 %.1f°（掌面水平时=90°）" % (palm_up, tilt))
    if palm_up > 0.5:
        print("[BLOCK] 展示位掌法线不是正上")
        return 2

    # 手型可达性（只做数值检查，不连 DDS）：GUARD_Q6 在 hand_ctl 的限位内
    if not args.no_hand:
        try:
            import atom_skill.tools.hand_ctl as HCTL
            for i, v in enumerate(GUARD_Q6):
                lo, hi = HCTL.LIMITS_DEG[HCTL.ROLES[i]]
                if not (lo <= v <= hi):
                    print("[BLOCK] GUARD_Q6 第 %d 通道 %.1f° 超出 [%.1f, %.1f]" % (i + 1, v, lo, hi))
                    return 2
        except Exception as e:
            print("    [WARN] 无法读 hand_ctl 限位（%s），继续但请在 PC2 上复核" % e)

    q6_start = None
    if not args.no_hand and not args.hand_test:
        # 干跑时读一次手状态只用于记录“起始手型”；没有 DDS 时留空
        try:
            from atom_skill.tools.calibrate_a2 import ReadOnlyAtomDDS
            from atom_skill.tools import hand_ctl as HCTL
            dds = ReadOnlyAtomDDS()
            time.sleep(0.4)
            q, _ = HCTL.fresh_hands_q_deg(dds)
            dds.close()
            if q is not None:
                q6_start = [round(float(v), 1) for v in q[0:6]]
                print("    起始手型：%s" % q6_start)
        except Exception as e:
            print("    [WARN] 干跑读不到手状态（%s）；上机时会在 --go 前再读" % e)

    print("\n[3] 生成计划（逐段复核）")
    try:
        plan = build_plan(kin, q_start, q_swing, q_disp, waist, head_deg, left7, table_z, hips_mm, q6_start)
    except RuntimeError as e:
        print("[BLOCK] " + str(e))
        return 2
    plan["display_above_table_mm"] = DISPLAY_ABOVE_TABLE
    plan_path = os.path.join(args.out, "display_plan_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
    json.dump(plan, open(plan_path, "w", encoding="utf-8"), indent=2, ensure_ascii=False)
    print("\n计划：%s" % plan_path)
    print("展示位 TCP=(%.0f, %.0f, %.0f)  离桌 %.0f  肘 %.1f°" % (
        p_disp[0], p_disp[1], p_disp[2], p_disp[2] - table_z, q_disp[3]))
    print("过渡点 TCP=(%.0f, %.0f, %.0f)  离桌 %.0f  肘 %.1f°" % (
        p_swing[0], p_swing[1], p_swing[2], p_swing[2] - table_z, q_swing[3]))
    print("段清单：")
    for s in plan["segments"]:
        print("  %-10s q0=%s → q1=%s  dmax=%5.1f°  %.2fs  桌净空 %s 自碰 %.1f" % (
            s["name"], " ".join("%6.1f" % v for v in s["q0_deg"]), " ".join("%6.1f" % v for v in s["q1_deg"]),
            s["dmax_deg"], s["dur_s"], s["check"]["table_min_mm"], s["check"]["self_min_mm"]))

    # 保持器 validate_move 对拍（有官方 jointLimit.json 时）
    try:
        CH = HCMD.CH
        if os.path.exists(CH.LIMITS):
            lim = CH.load_limits()
            print("\n[4] ctrl_hold.validate_move 对拍")
            for s in plan["segments"]:
                cmd = {"cmd": "move", "axes": {ARM: s["q1_deg"]}, "expect_now_deg": {ARM: s["q0_deg"]},
                       "dur_s": s["dur_s"], "motion_class": "fine"}
                q_ref17 = [0.0] * 17
                q_ref17[IDX0:IDX0 + 7] = s["q0_deg"]
                q_ref17_rad = [math.radians(v) for v in q_ref17]      # validate_move 的 q_ref/q_meas 是弧度
                q_meas_rad = list(q_ref17_rad)
                okv, whyv = CH.validate_move(cmd, q_ref17_rad, q_meas_rad, lim, "HOLD", False, False)
                print("  %-10s %s %s" % (s["name"], "OK" if okv else "REJECT", "" if okv else whyv))
                if not okv:
                    print("[BLOCK] 保持器会拒绝该段")
                    return 2
        else:
            print("\n[4] 无官方 jointLimit.json，跳过 validate_move 对拍（PC2 上会做）")
    except Exception as e:
        print("\n[4] validate_move 对拍跳过：%s" % e)

    if not args.go:
        print("\n干跑完成：未发送任何指令。确认后用 --go 执行。")
        return 0

    # ---- 真机执行 ----
    if not args.skip_precheck:
        # 再读一次状态，避免规划期间被切走
        st2 = read_hold_state()
        if st2.get("phase") != "HOLD" or st2.get("fsm") != 2:
            print("[BLOCK] 规划期间状态变化：phase=%s fsm=%s" % (st2.get("phase"), st2.get("fsm")))
            return 2

    hand = None
    if not args.no_hand:
        try:
            hand = TR.Hand(args.out, side="right")
        except Exception as e:
            print("[BLOCK] 手部初始化失败：%s" % e)
            return 2
        fsmh = hand.fsm()
        m0 = hand.measured6()
        if fsmh != 2 or m0 is None:
            print("[BLOCK] 手部预检失败：FSM=%s measured6=%s" % (fsmh, r6(m0)))
            hand.close()
            return 2
        plan["state"]["hand6_deg"] = r6(m0)
        if not args.hand_test and q6_start is None:
            q6_start = plan["state"]["hand6_deg"]
        print("手部预检：FSM=2  实测 %s" % r6(m0))

    runner = Runner(args, plan, st, hand)
    try:
        if args.hand_test:
            # 只到 swing，摆展示手型，等确认后还原；不上展示位
            ok, why = runner.precheck()
            if not ok:
                print("[BLOCK] " + why)
                return 2
            print("[hand-test 1/4] 起始 → 高位过渡点")
            ok, why = runner.run_segments(plan["phases"][0]["segments"])
            if not ok:
                print("[STOP] %s" % why)
                return 3
            print("[hand-test 2/4] 摆展示手型")
            ok, why = runner.hand_move(GUARD_Q6, "展示手型（hand-test）")
            if not ok:
                print("[STOP] %s" % why)
                return 3
            print("[hand-test 3/4] 观察手型；按 Enter 还原")
            runner.wait_human(False)
            ok, why = runner.hand_move(plan["state"]["hand6_deg"] or [176.7] * 4 + [53.6, 165.0], "还原起始手型")
            if not ok:
                print("[STOP] %s" % why)
                return 3
            print("[hand-test 4/4] 高位过渡点 → 起始")
            ok, why = runner.run_segments(plan["phases"][6]["segments"])
            if not ok:
                print("[STOP] %s" % why)
                return 3
            print("hand-test 完成。")
            return 0
        return runner.execute()
    except KeyboardInterrupt:
        print("\n[INTERRUPT] 用户中断：臂保持器仍在 HOLD；手部保持流已停。未自动复位。")
        return 4
    finally:
        runner.close()


if __name__ == "__main__":
    sys.exit(main())
