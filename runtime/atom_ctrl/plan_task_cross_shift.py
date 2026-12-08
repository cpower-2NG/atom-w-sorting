# -*- coding: utf-8 -*-
"""完整分拣任务规划器（一次一瓶）：抓取段 + 短抬 + 投篮段 + 回位，全部路径检查通过才输出可执行计划。
只规划、不执行。执行由 task_run.py 按计划把各段交给 ctrl_hold.py（同一条 100Hz 推流）并穿插手部动作完成。

与 plan_trial.py 的关系：在 plan_trial.py（2026-12-03 21:53 版）基础上改：
  1. 抓取几何换成抓取调研（docs/grasp_action_handover.md §3.5）的 pinch 方案所需位姿：
       腕轴离桌 zt=85（窗口 65~105）、瓶轴沿手指 X_w=205（185~235）、瓶轴在掌平面前 Y_w=35（25~55）。
     臂侧 TCP = wrist_yaw_link + (170, +35, 0) mm（config/robot_config.yaml end_effector.tcp_offset），
     所以 TCP 目标 = [瓶轴x − (170 − X_w), 瓶轴y − (Y_w − 35), 桌面 + zt] = [bx − 35, by, tz + 85]。
     侧向进入直接在抓取高度进行（不再 +30 再下探）；预置手型 pinch_ready 在手臂移动前由 task_run.py 摆好。
  2. 抓到之后的段（短抬/转运/悬停）用"手 + 瓶"包络检查：瓶按 Ø66+余量、底在腕下 85、顶在腕上 80，
     且瓶轴可能在 TCP 前后 ±35（合拢时瓶会被推 20~70mm 朝腕一侧）→ 用半径 73 的粗圆柱保守包络。
     拾取段要求手 Z 轴全程竖直（瓶不倾）；投放段按 VR 遥操作示范放宽到倾斜 ≤35°（瓶包络跟随手倾斜）。
  3. 投放段按 2026-12-04 遥操作实录（vr_demo）：倾斜上提 → 高位平移到篮子上方 → 下放 → 松手让瓶落入篮 → 原路撤回 → 回位。
  4. 长段自动按 60° 拆分（保持器单条指令单关节 ≤100°）。
  5. 2026-12-05：抓取偏置按"该臂真实世界基座系"分臂配置（左臂应用时 dy 取反）；默认 --park ready
     把臂停在本轮 transit 点（连续多轮不回垂位，下一轮检测到高位起步就跳过 lift_vert）；
     --lift-side 控制抬升点外让距离；pre_hover 改为 transit 同高横移 + 允许下降倾斜。

用法（须 FSM=2、上肢 17/17 使能、无报警、头部已在观察位；Atom 环境）：
  ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py --out ~/atom_ctrl/plans/task_xxx [--capture-dir 旧采集目录]
退出码：0 计划可用；2 状态/视觉/IK 失败；3 路径检查未通过。
"""
from __future__ import annotations
import json
import math
import os
import sys
import time

import numpy as np
import yaml

# -I 模式下脚本/runpy 入口目录可能不在 sys.path；把 atom_ctrl（sdk_limits 所在目录）加回去。
_HERE_SL = os.path.dirname(os.path.abspath(__file__))
for _p_sl in (_HERE_SL, os.path.abspath(os.path.join(_HERE_SL, ".."))):
    if _p_sl not in sys.path:
        sys.path.insert(0, _p_sl)
import sdk_limits as SL

N_ARM = 17
ATOM_ROOT = os.environ.get("ATOM_ROOT", "/home/dobotpc2/atom_sorting")       # 本机离线镜像用 ATOM_ROOT 指过去；PC2 上不设即为原路径
SDK_CFG = os.environ.get("ATOM_SDK_CFG", os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config"))
PARAMS = os.path.join(SDK_CFG, "atomW_controlParams.json")
LIMITS = os.path.join(SDK_CFG, "jointLimit.json")
_LIM_PLAN = {"v": None}      # 左臂模式：规划帧内的左臂限位（deg，由左臂标称限位按 S 镜像；main 里设置）

# ---- 安全参数（沿用 plan_trial.py / 组员实机标定） ----
HAND_DROP_MM = 42.0      # TCP 轴线到手指最低点（小指侧）的竖直距离：抓取调研 URDF+STL 量得 36~38 mm，这里留 4 mm 余量。
                         # （旧值 50 是队友按"两次蹭桌"回推的经验值，那次更可能是未建模的重力下垂 12~24 mm；
                         #   下垂由执行器按实测关节校正并另设实测离桌检查。）
TABLE_MARGIN = 25.0      # 最低点离桌面的最小净空
SELF_MIN = 20.0          # 自碰撞最小距离
TABLE_EXTEND_MM = 40.0
LINK_R = 35.0
JOINT_R = 40.0
LINK_STEP = 0.02
TORSO_Z = 0.1833
HAND_AXIS_MM = (0.0, 35.0, 70.0, 105.0, 140.0, 170.0, 205.0, 240.0)   # 腕→TCP 170，指尖再 +70
OBST_MIN_H_MM = 30.0
OBST_MARGIN_MM = 15.0
OBST_EXCL_MM = 12.0
R2D = 180.0 / math.pi
DEBUG = bool(os.environ.get("PLAN_DEBUG"))      # 置 1 时打印每个失败候选的障碍最差点（定位路径检查用，不影响规划结果）
# ---- pinch 抓取几何（抓取调研 §3.5，W 系 = wrist_yaw_link 系） ----
TCP_OFF_X, TCP_OFF_Y = 170.0, 35.0    # 臂侧 TCP 相对 wrist_yaw_link 的偏置（robot_config.yaml）
X_W, Y_W, ZT = 205.0, 35.0, 85.0      # 名义：瓶轴沿手指 205、掌平面前 35、腕轴离桌 85
# ---- 持瓶包络 ----
BOTTLE_R = 33.0        # 实测上瓶身最粗 Ø60~66 → 半径 33
BOTTLE_BELOW = 85.0    # 瓶底在腕轴下方（= zt）
BOTTLE_above = 80.0    # 瓶顶在腕轴上方（总高 165 − 85）
HOLD_R = BOTTLE_R + 5.0 + 35.0        # 73：瓶轴可能在 TCP 前后 ±35 → 以 TCP 轴为心的保守粗圆柱
HOLD_DROP = HAND_DROP_MM               # 手本身仍按 −HAND_DROP
BOTTLE_LIFT_TOL_MM = -10.0            # 持瓶瓶底相对桌面的起抬容差（负值 = 允许低于倾斜桌面 10 mm，仅抓取离桌瞬间有意义）
                                      #   2026-12-04 16:3x：桌面实测倾斜 6.9°，保守包络半径 73 的底圈远端比轴心处桌面高 8.8 mm
                                      #   （实瓶半径 33 只高 4 mm）→ -6 会误判"穿桌 -2.4"；只放松瓶，手的 TABLE_MARGIN 不变
UPRIGHT_MAX_DEG = 10.0                 # 航点处手 Z 轴与竖直夹角上限
UPRIGHT_PATH_DEG = 15.0                # 路径采样处上限
MAX_SEG_STEP = 60.0                    # 单段单关节最大行程（拆分用）
ELBOW_OK = (15.0, 110.0)               # 右肘只在真机验证过的区间取解
ELBOW = {"v": ELBOW_OK}                # 当前生效的肘角区间（投放段放宽，见 7；拾取段保持 ELBOW_OK）
UPRIGHT = {"wp": UPRIGHT_MAX_DEG, "path": UPRIGHT_PATH_DEG}   # 当前生效的持瓶竖直上限（航点 / 路径采样）
ELBOW_PLACE = (0.0, 110.0)             # 投放段：VR 示范持瓶时肘角 3~73°；官方 SDK 下限 −25.2°，这里留 25° 余量
UPRIGHT_PLACE = (35.0, 40.0)           # 投放段：VR 示范持瓶时手倾斜到 33°（航点 / 路径采样上限）
# VR 遥操作示范（2026-12-04 00:30，EmbodyLink 采集 selectbottle1/20261204003025，右臂，同一张桌、同一只红篮）：
# 用本项目 FK 从 trajectory.txt 还原的三个关键姿态。关节 deg；TCP 为基座系 mm、rpy deg。
# 人的做法：夹住后倾斜上提（rise）→ 高位平移到篮子上方（over）→ 下放（hover）→ 松手让瓶落入篮。
# 手保持水平时近身高处够不到，人靠手倾斜约 30° 才把瓶提到离桌 270~330。
VR_DEMO = {
    "grasp_xy": [394.0, -129.0],
    "rise":  {"q": [2.82, -5.50, -0.62, 11.49, -6.25, -41.70, -9.66], "tcp": [410.0, -201.0, 225.5], "rpy": [-8.0, -28.4, -3.2]},
    "over":  {"q": [-31.41, -6.49, 2.87, 31.32, -13.32, -20.72, -11.24], "tcp": [580.0, -207.0, 283.5], "rpy": [-17.5, -23.1, -4.4]},
    "hover": {"q": [-51.79, 0.0, 9.53, 70.31, -10.34, -17.44, -24.23], "tcp": [655.0, -188.0, 196.5], "rpy": [-16.6, -5.0, -14.0]},
}
VR_TZ = -43.5                          # 示范期间桌面在基座系的高度（离桌高度 = tcp_z − VR_TZ；当时升降 507）
VR_BASKET_XY = [666.0, -188.0]         # 示范期间目标篮心（与 21:52 深度采集的红篮一致）
EXTRA_SEEDS = [[73.8, -16.6, -4.4, 17.4, 14.8, -85.3, 29.2], [0.3, -3.0, 0.2, 32.2, 3.5, -32.5, 0.8],
               [-6.9, 6.7, 5.7, 52.7, -8.3, -44.8, -13.2]]


# ---- 手系几何：斜向进近 ψ（绕基座 Z 轴；右手臂 ψ>0 = 掌心法线从 +Y 朝 +X 偏，即"斜向前伸"） ----
def hand_yaw_rot(psi_deg):
    """ψ → 2x2 旋转矩阵，与 rpy 的 Rz(ψ) 一致。"""
    c, s = math.cos(math.radians(psi_deg)), math.sin(math.radians(psi_deg))
    return np.array([[c, -s], [s, c]], dtype=float)


def wrist_target_xy(bx, by, xw, yw, psi_deg, y_sign=1.0):
    """由瓶轴 (bx,by) 与手系窗口 (X_w 沿手指, Y_w 沿掌法线) 反算腕轴 (wx,wy)。

    ψ=0 时退化为 [bx − X_w, by − y_sign·Y_w]，与旧代码等价。
    y_sign：右臂 +1（瓶在腕轴的 +Y 侧），左臂 −1。"""
    v = np.array([float(xw), float(y_sign) * float(yw)], dtype=float)
    w = np.array([float(bx), float(by)], dtype=float) - hand_yaw_rot(psi_deg) @ v
    return float(w[0]), float(w[1])


def tcp_target_xy(bx, by, xw, yw, psi_deg, y_sign=1.0, tcp_off=(170.0, 35.0)):
    """由瓶轴反算 TCP（掌心）目标；ψ=0 时 = [bx − (xw − 170), by − (yw − 35)]，与旧代码等价。"""
    back = float(xw) - float(tcp_off[0])
    tw = float(y_sign) * (float(yw) - float(tcp_off[1]))
    w = np.array([float(bx), float(by)], dtype=float) - hand_yaw_rot(psi_deg) @ np.array([back, tw], dtype=float)
    return float(w[0]), float(w[1])


def approach_unit(psi_deg, y_sign=1.0):
    """侧入方向（从 pre_approach 指向抓取位的单位向量）= 手系 +Y 轴在基座系的方向。"""
    c, s = math.cos(math.radians(psi_deg)), math.sin(math.radians(psi_deg))
    return float(y_sign) * (-s), float(y_sign) * c


def bottle_in_hand_frame(bx, by, wx, wy, psi_deg, y_sign=1.0):
    """把"瓶轴 − 腕轴"的基座系差旋回手系，返回 (X_w, Y_w)；Y_w 已按手别取正。"""
    d = np.array([float(bx) - float(wx), float(by) - float(wy)], dtype=float)
    p = hand_yaw_rot(-float(psi_deg)) @ d
    return float(p[0]), float(y_sign) * float(p[1])


# ---- 速度档位：只有空手、高位、远离桌面的过渡段走 transit（ctrl_hold 侧对应 16°/s 上限） ----
# "ready->transit"：从准备位（高位）起步时替代 lift->transit；"transit->pre_hover"：空手高位横移。
TRANSIT_PREFIXES = ("lift_vert", "lift->transit", "ready->transit", "prep->ready", "transit->pre_hover",
                    "transit->lift_vert", "retreat", "hover->retreat")
# 持瓶高位搬运档（carry）：默认 speed=8（不改变计划），显式 --carry-speed 10/12 才提速。
CARRY = {"prefixes": (), "speed": 8.0}   # main() 里按 --carry-speed 启用
FINE_NAMES = ("transit->pre_approach", "pre->grasp", "grasp->lift_short")


def motion_class_for(name):
    """段名 → 速度档位。默认 fine；空手高位过渡 transit；持瓶高位搬运 carry（仅显式提速时）。"""
    n = name.split("#")[0]
    if n in FINE_NAMES:
        return "fine"
    if CARRY["prefixes"] and any(n.startswith(p) for p in CARRY["prefixes"]):
        return "carry"
    if any(n.startswith(p) for p in TRANSIT_PREFIXES):
        return "transit"
    return "fine"


def load_grasp_offsets(src):
    """读 grasp_offsets: {物体类名: {arm: {offset_xyz_mm: [dx,dy,dz]}}}。

    src 可以是 yaml 路径，也可以是已解析的 dict（pipeline.load_runtime 返回的 calib 字典）；
    缺省/坏格式一律返回 {}（没有偏置 = 不补偿，不会因配置缺失而改变行为）。"""
    raw = src
    if isinstance(src, str):
        if not src or not os.path.exists(src):
            return {}
        try:
            with open(src, "r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}
        except Exception:
            return {}
    if not isinstance(raw, dict):
        return {}
    offs = raw.get("grasp_offsets") or {}
    return offs if isinstance(offs, dict) else {}


def pick_grasp_offset(offsets, cls_name, arm="right_arm"):
    """取某类某臂的 [dx,dy,dz]（mm）；没有就返回 None。"""
    entry = (offsets or {}).get(cls_name) or {}
    per_arm = entry.get(arm) or {}
    v = per_arm.get("offset_xyz_mm")
    if v is None:
        return None
    try:
        return [float(v[0]), float(v[1]), float(v[2] if len(v) > 2 else 0.0)]
    except Exception:
        return None


def parse_offset_arg(s):
    """--grasp-offset "dx,dy[,dz]" → [dx,dy,dz]。"""
    parts = [float(x) for x in str(s).replace(" ", "").split(",") if x != ""]
    if len(parts) not in (2, 3):
        raise ValueError("--grasp-offset 需要 dx,dy[,dz]，收到 %r" % (s,))
    return [parts[0], parts[1], parts[2] if len(parts) == 3 else 0.0]


def parse_exclude_xy(items):
    """--exclude-xy x,y[,r] 列表 → [(x, y, r)]，r 缺省 30mm。"""
    out = []
    for s in items or []:
        v = [float(x) for x in str(s).replace(" ", "").split(",") if x != ""]
        if len(v) not in (2, 3):
            raise ValueError("--exclude-xy 需要 x,y[,r]，收到 %r" % (s,))
        out.append((v[0], v[1], v[2] if len(v) == 3 else 30.0))
    return out


def is_excluded(x, y, excludes):
    return any(math.hypot(float(x) - ex, float(y) - ey) <= er for ex, ey, er in (excludes or ()))


def filter_targets(objs, cls_name, max_reach=700.0, excludes=None):
    """可抓取候选：同类 + 有圆柱轴拟合 + 不在篮内 + 可达 + 不在排除圈里。

    纯函数，便于离线单测。返回 (候选列表, 被篮内跳过数, 被排除圈跳过数)。"""
    cands, n_basket, n_excl = [], 0, 0
    for o in objs or []:
        if o.get("cls") != cls_name:
            continue
        if not o.get("axis_fit"):
            continue
        if o.get("in_basket"):
            n_basket += 1
            continue
        p = (o.get("base_xyz_mm") or [None, None])[:2]
        if p[0] is None or p[1] is None:
            continue
        if math.hypot(float(p[0]), float(p[1])) >= float(max_reach):
            continue
        ax = (o.get("axis_fit") or {}).get("axis_xy") or [p[0], p[1]]
        if is_excluded(ax[0], ax[1], excludes):
            n_excl += 1
            continue
        cands.append(o)
    return cands, n_basket, n_excl


def connect():
    sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain Id="0"><General><Interfaces>'
        '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
        '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
        '<MaxMessageSize>65500B</MaxMessageSize>'
        '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.sub import DataReader
    from dobot_atom.msg import dds_
    dp = DomainParticipant(0)
    ru = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
    rn = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
    time.sleep(0.8)
    return dp, ru, rn, dds_


def read_q(ru):
    s = [x for x in ru.take(64) if x is not None and hasattr(x, "motor_state")]
    if not s:
        return None, None
    u = s[-1]
    return (np.array([float(m.q) for m in u.motor_state[:N_ARM]]), int(u.fsm_id))


def sdk_limits_ok(q7_deg, j0=20, tol_out=0.0):
    """7 关节是否在官方标称限位内（留 0.5° 余量）。tol_out：两端各放宽多少度（只用于检查"起始姿态"）。

    限位读取/左右臂映射统一在 sdk_limits.py（与 task_run/ctrl_hold 同一份逻辑）：
    左臂模式用"左臂限位镜像进规划帧"（_LIM_PLAN），右臂模式用文件 20..26。"""
    if _LIM_PLAN["v"] is not None:
        pairs = _LIM_PLAN["v"]
    else:
        pairs = SL.arm_pairs_deg("right_arm", raw=SL.load_raw(LIMITS))
    return SL.check_deg(q7_deg, pairs, tol_out=tol_out)


_LIM_ARMS = {}


def limits_margin(q7_deg, j0=20):
    """7 关节离限位的最小余量（deg）。左臂模式用镜像后的左臂限位。"""
    if _LIM_PLAN["v"] is not None:
        pairs = _LIM_PLAN["v"]
    else:
        if "v" not in _LIM_ARMS:
            raw = json.load(open(LIMITS))
            _LIM_ARMS["v"] = [(float(raw[j0 + k]["min_angle"]) * R2D, float(raw[j0 + k]["max_angle"]) * R2D) for k in range(7)]
        pairs = _LIM_ARMS["v"]
    return min(min(t - lo, hi - t) for t, (lo, hi) in zip(q7_deg, pairs))


# 臂从下垂位起步（肘 > 60°）时第一个停车点的 IK 种子：在"当前 TCP 正上方、手水平"这一族对折解里，
# 这几个离限位余量大（≥ 28°）；离种子最近的解腕俯会到 −87°，离 −90° 限位只剩 3°（2026-12-04 离线实测）。
FOLD_SEEDS = [[61.1, 18.2, -39.5, 3.4, 46.2, -53.1, 74.2], [62.5, 16.2, -36.4, 4.1, 47.5, -55.1, 72.5],
              [57.4, 21.7, -46.4, 2.1, 44.8, -48.0, 79.0]]
TRANSIT_MARGIN = 15.0       # 过渡点（lift_vert / transit）优先要的限位余量
LIFT_SIDE_MM = 50.0         # 抬升点向身体外侧让开的距离（右臂 = −y 方向）。2026-12-04 现场：竖直抬升贴躯干太近
READY_MIN_CLEAR_MM = 140.0  # 起始 TCP 离桌 ≥ 该值且在工作区盒内 → 认为已在"高位准备位"，跳过 lift_vert
                            #   （连续多轮：上一轮停在准备位，省掉 ~8 s 的"先垂直抬起再横移"）


def smooth(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def seg_dur(q0, q1, speed):
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    return mx, math.ceil(max(1.2, 1.5 * mx / speed) * 1.02 * 100) / 100.0


def split_path(q0, q1, max_step=MAX_SEG_STEP):
    """关节空间直线按 smoothstep 曲线取子航点，使每段单关节行程 ≤ max_step（各段几何路径不变）。"""
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    k = int(math.ceil(mx / max_step))
    if k <= 1:
        return [[float(v) for v in q0], [float(v) for v in q1]]
    return [[float(a + (b - a) * smooth(i / k)) for a, b in zip(q0, q1)] for i in range(k + 1)]


def main():
    import argparse
    ap = argparse.ArgumentParser(description="完整分拣任务规划器（只规划不执行）")
    ap.add_argument("--out", default=os.path.expanduser("~/atom_ctrl/plans/task_" + time.strftime("%Y%m%d_%H%M%S")))
    ap.add_argument("--speed", type=float, default=6.0,
                    help="精动作段（进近/侧入/持瓶）关节峰值角速度上限 deg/s（需与 ctrl_hold.MOVE_PEAK_DEG_S 一致）")
    ap.add_argument("--transit-speed", type=float, default=None,
                    help="空手高位过渡段（lift_vert/lift->transit/retreat）的峰值角速度 deg/s；"
                         "默认 = --speed（即不分档）。上限受 ctrl_hold.MOVE_PEAK_TRANSIT_DEG_S 约束")
    ap.add_argument("--approach-yaw-deg", type=float, default=0.0,
                    help="斜向前伸角（deg）。0 = 现状纯侧向进近；>0 = 手掌绕竖直轴朝 +X 前倾，"
                         "手腕沿前倾后的掌法线插入（瓶仍以同一 (X_w,Y_w) 滑入虎口，手指仍水平）")
    ap.add_argument("--grasp-offset", default=None,
                    help="抓取偏置 dx,dy[,dz]（mm，加到检测到的瓶轴坐标上）；+dx = 手往前多走、瓶子更靠掌根（虎口）。"
                         "不给则读 calibration.yaml 的 grasp_offsets")
    ap.add_argument("--table-margin", type=float, default=TABLE_MARGIN)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--max-reach", type=float, default=700.0)
    ap.add_argument("--capture-dir", default=None, help="用该目录已存的 pose.json/depth_m.npy/rgb.png，不重新取帧")
    ap.add_argument("--zt", type=float, default=ZT, help="腕轴离桌高度（窗口 65~105，名义 85）")
    ap.add_argument("--xw", type=float, default=X_W, help="瓶轴沿手指方向距腕轴（窗口 185~235，名义 205）")
    ap.add_argument("--yw", type=float, default=17.0,
                    help="瓶轴离掌面的距离（mm）。默认 17：比名义 35 深 18 mm，把瓶身夹进虎口再闭手（2026-12-04 真机反馈："
                         "27 仍只有手指接触、没进虎口）")
    ap.add_argument("--side-offset", type=float, default=100.0,
                    help="最后侧向进入行程 mm（pre_approach→grasp，默认 100）")
    ap.add_argument("--hover-offset", type=float, default=145.0,
                    help="悬停/下降点离抓取点的行程 mm（默认 145）；先竖直下降，再 XY 靠近 pre_approach。"
                         "2026-12-04 20:05/20:16 现场：side-offset=100 时 pre_approach 距真实瓶轴仅约 62 mm，"
                         "拇指投影会压瓶盖")
    ap.add_argument("--hover-shift-x", type=float, default=0.0,
                    help="悬停/下放点沿基座 +x 平移 mm（正=远离机器人，负=朝机器人本体回缩）；与 --hover-shift-y 垂直")
    ap.add_argument("--hover-shift-y", type=float, default=0.0,
                    help="悬停点沿基座 +y 平移 mm（正=机器人左侧）；用于把悬停/下降点放到拇指能夹住瓶子的一侧")
    ap.add_argument("--lift-short", type=float, default=40.0, help="夹住后先竖直短抬的高度")
    ap.add_argument("--lift-side", type=float, default=LIFT_SIDE_MM,
                    help="竖直抬升点向身体外侧让开的距离 mm（默认 %.0f）。两臂在规划帧里镜像同值："
                         "对左右臂都是'离开躯干'的方向；贴躯干时加大到 70~100" % LIFT_SIDE_MM)
    ap.add_argument("--park", choices=("ready", "hang"), default="ready",
                    help="任务结束后停在哪：ready=高位准备位（本次 transit 点，手臂在身前、手在肩下，"
                         "连续多轮不必再回下垂位）；hang=回到规划时的当前姿态（旧行为）")
    ap.add_argument("--lift-skip-clear", type=float, default=READY_MIN_CLEAR_MM,
                    help="起始 TCP 离桌 ≥ 该值且在工作区盒内时跳过 lift_vert（连续多轮从准备位起步省 ~8 s）；"
                         "设很大（如 9999）可强制保留旧的两段式起步")
    ap.add_argument("--carry-speed", type=float, default=8.0,
                    help="持瓶高位搬运段（rise->over）的峰值角速度 deg/s。默认 8 = 不改变计划；"
                         "显式 10/12 才提速（保持器 carry 档上限 12）。首次上机建议 10，确认瓶稳定后再 12")
    ap.add_argument("--transit-dz", type=float, default=250.0, help="（已不用：投放改为 VR 示范式，高度取自 VR_DEMO）")
    ap.add_argument("--release-clear", type=float, default=30.0, help="（已不用：投放改为 VR 示范式）")
    ap.add_argument("--place-back", type=float, default=25.0, help="（已不用：投放改为 VR 示范式）")
    ap.add_argument("--exclude-xy", action="append", default=None,
                    help="排除圈 x,y[,r]（可重复）：轴心落在圈内的目标不参与选择。任务循环在连续失败后用它跳过该瓶")
    ap.add_argument("--pick-only", action="store_true", help="只规划到短抬（不规划投放）")
    ap.add_argument("--target-xy", default=None,
                    help="指定目标瓶，格式 x,y（基座系 mm）：取检测到的同类别瓶里离它最近的一个。默认取置信度最高的")
    ap.add_argument("--target-cls", default="orange_bottle",
                    help="目标瓶类别（默认 orange_bottle→红篮；green_bottle→蓝篮）。篮别按 config 的 sorting_rules")
    ap.add_argument("--arm", choices=("right", "left"), default="right",
                    help="规划哪条臂。left = 把真实场景镜像（y→−y）到右臂坐标系里跑同一套规划，再把结果镜像回左臂世界；"
                         "计划里写 arm=left，执行器必须用 --arm left")
    ap.add_argument("--offline", action="store_true",
                    help="纯离线复现场景：不接 DDS、不读机器人状态（须配合 --capture-dir）；计划标记 offline=true，不可上机执行")
    args = ap.parse_args()
    if args.offline and not args.capture_dir:
        ap.error("--offline 必须配合 --capture-dir（离线模式不开相机、不读机器人）")
    if args.approach_yaw_deg < -60.0 or args.approach_yaw_deg > 60.0:
        ap.error("--approach-yaw-deg 只允许 [-60, 60]：再大就不是'斜向前伸'而是换抓法了")
    SPEED = float(args.speed)
    TRANSIT_SPEED = float(args.transit_speed) if args.transit_speed else SPEED
    CARRY["speed"] = float(args.carry_speed)
    if CARRY["speed"] > 20.0:
        ap.error("--carry-speed 上限 20.0（ctrl_hold.MOVE_PEAK_ABS_DEG_S 硬上限）")
    # 默认 8 = 与 fine 同速，不改变计划；只有显式 > --speed 才把 rise->over 标成 carry 档。
    CARRY["prefixes"] = ("rise->over",) if CARRY["speed"] > SPEED + 1e-9 else ()
    if TRANSIT_SPEED < SPEED:
        ap.error("--transit-speed 不能小于 --speed（过渡段只会更慢，不会更快）")
    if TRANSIT_SPEED > 12.0:
        ap.error("--transit-speed 上限 12.0（ctrl_hold.MOVE_PEAK_TRANSIT_DEG_S）；再快保持器会拒收")
    if SPEED > 12.0:
        ap.error("--speed 上限 12.0；再快保持器会拒收")
    # 对右臂：手掌法线 = 手系 +Y。绕基座 Z 转 +ψ 会把 +Y 转向 -X（向后），所以"朝前倾"要用 -ψ。
    # PSI 是实际施加的 rpy 偏航角（写进计划、执行器按它旋回手系）；CLI 的 approach-yaw 取正 = 朝前倾。
    PSI = -float(args.approach_yaw_deg)
    zt_, xw_, yw_ = float(args.zt), float(args.xw), float(args.yw)
    TM = float(args.table_margin)     # 手/臂离桌最小净空（--table-margin 真正生效；之前写死常量 25 是个坑）
    TCP_BACK = xw_ - TCP_OFF_X                      # = 35：瓶轴在 TCP 前方多少 → TCP 目标 x = 瓶轴 x − TCP_BACK（TCP 在瓶轴后方）
    os.makedirs(args.out, exist_ok=True)

    # =================== 左臂镜像 ===================
    # 左臂与右臂严格镜像（2026-12-04 数值验证 0.000 mm/0.000°）：
    #   关节 q_left = S∘q_right，S=[1,−1,−1,1,−1,1,−1]（轴序 y,x,z,y,x,y,z）；腰 waist_left = −waist_right；
    #   位姿镜像 (x,y,z,rx,ry,rz) → (x,−y,z,−rx,ry,−rz)。
    # 所以左臂规划 = 把真实场景镜像成"右臂场景"，原规划器一行不改地跑，输出前再镜像回左臂世界。
    # 注意：相机图像/点云是物理的，感知与高度图必须用真实腰/头位姿，只在查询和结果处做 y→−y。
    MIRROR = (args.arm == "left")
    S_MIRROR = (1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0)

    def mq_(q7):
        """关节角镜像（S 是对合：左→右、右→左同一公式）。"""
        return [s_ * float(v) for s_, v in zip(S_MIRROR, q7)]

    def mpose_(p6):
        """TCP 位姿镜像；长度 3 = 纯位置（段的 tcp0/tcp1），长度 6 = 位姿。右臂模式下原样返回。"""
        if not MIRROR:
            return [float(v) for v in p6]
        if len(p6) == 3:
            return [float(p6[0]), -float(p6[1]), float(p6[2])]
        return [float(p6[0]), -float(p6[1]), float(p6[2]), -float(p6[3]), float(p6[4]), -float(p6[5])]

    if MIRROR:
        # 规划帧内的左臂限位：真实左臂限位（13..19）按 q_left = S∘q_plan 镜像回规划帧；
        # 映射统一在 sdk_limits.py（与 task_run/ctrl_hold 同一份逻辑）。
        _pairs = SL.mirrored_pairs_deg("left_arm", raw=SL.load_raw(LIMITS))
        _LIM_PLAN["v"] = _pairs
        print("    左臂限位（规划帧）：%s" % "  ".join(
            "j%d[%.1f,%.1f]" % (k + 1, lo_, hi_) for k, (lo_, hi_) in enumerate(_pairs)))

    sys.path.insert(0, ATOM_ROOT)
    sys.path.insert(0, os.path.join(ATOM_ROOT, "atom_skill"))
    sys.path.insert(0, os.path.join(ATOM_ROOT, "scripts"))
    os.chdir(ATOM_ROOT)

    from atom_skill.kinematics import AtomKinematics, rot_axis, make_se3, rot_z
    from atom_skill.collision_volume import CollisionVolume
    from atom_skill.perception import CameraIntrinsics
    import self_collision_check as SCC
    import pipeline as PL
    from ik_multiseed import default_seeds

    cfg = yaml.safe_load(open("config/robot_config.yaml", encoding="utf-8"))
    kin = AtomKinematics.from_config(cfg)
    cfg_r, cd, kinx, calib, perc = PL.load_runtime()
    lim_box = cfg["robot"]["safety"]["workspace_limits_mm"]["right_arm"]
    rules = cfg.get("perception", {}).get("sorting_rules", {})

    print("=" * 86)
    print("完整分拣任务规划（只规划不执行）  %s臂  zt=%.0f X_w=%.0f  speed=%.1f°/s" % (
        "左" if MIRROR else "右", zt_, xw_, SPEED))
    print("=" * 86)

    # =================== 1. 状态 ===================
    if args.offline:
        # 纯离线复现场景：不创建 DDS 参与者、不读机器人状态，位姿与场景全部取自已存采集。
        # 产出的计划带 offline=true，执行器拒绝上机执行（场景可能已变，上机必须现场重新规划）。
        print("\n[1] 离线模式：不接 DDS、不读机器人状态（计划标记 offline=true，仅供离线验证，不可上机执行）")
    else:
        dp, ru, rn, dds_ = connect()
        q, fsm = read_q(ru)
        if q is None:
            print("[BLOCK] 读不到 rt/upper/state")
            return 2
        waist = float(q[0] * R2D)
        head = [float(q[15] * R2D), float(q[16] * R2D)]
        left = [float(v * R2D) for v in q[1:8]]
        q_now = [float(v * R2D) for v in q[8:15]]
        print("\n[1] 状态  FSM=%d  腰=%.2f°  头=[%.2f, %.2f]°  右臂=%s" % (fsm, waist, head[0], head[1], [round(v, 1) for v in q_now]))
        en, bad = {}, []
        ns = [s for s in rn.take(16) if s is not None and hasattr(s, "left_leg")]
        if ns:
            nd = ns[-1]
            for part in ("waist", "left_arm", "right_arm", "head"):
                a = getattr(nd, part, None)
                lst = [] if a is None else ([a] if hasattr(a, "servo_state") else list(a))
                e = sum(1 for x in lst if int(x.servo_state) == 3)
                errs = [i for i, x in enumerate(lst) if int(x.error_code) or int(x.pos_err_code)]
                en[part] = (e, len(lst), errs)
                print("    %-10s 使能 %d/%d  报警 %s" % (part, e, len(lst), errs))
        else:
            bad.append("读不到 rt/main/nodes/state")
        if fsm != 2:
            bad.append("FSM=%d 必须为2" % fsm)
        for k, (e, t, errs) in en.items():
            if e != t:
                bad.append("%s 使能不全" % k)
            if errs:
                bad.append("%s 报警 %s" % (k, errs))
        if bad:
            print("[BLOCK] " + "；".join(bad))
            return 2
        print("    ✓ 上肢 17/17 使能、零报码（升降状态由保持器监视，本规划器不碰升降）")

    # =================== 2. 视觉 ===================
    print("\n[2] 取帧 + 瓶轴拟合")
    if args.capture_dir:
        import cv2
        pose = json.load(open(os.path.join(args.capture_dir, "pose.json")))
        depth = np.load(os.path.join(args.capture_dir, "depth_m.npy"))
        color = cv2.imread(os.path.join(args.capture_dir, "rgb.png"))
        meta = {"drift_deg": 0.0, "stable": True}
        intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5, width=depth.shape[1], height=depth.shape[0],
                                depth_scale=0.001)
        print("    使用已存采集：%s" % args.capture_dir)
    else:
        color, depth, intr, pose, meta = PL.grab_frame_with_pose(warmup=12)
        print("    漂移 %.3f°  %s" % (meta["drift_deg"], "STABLE" if meta.get("stable") else "不稳定"))
        if not meta.get("stable"):
            print("    [BLOCK] 取帧期间位姿不稳")
            return 2
    waist_t = float(pose["waist_deg"])
    head_t = [float(v) for v in pose["head_deg"]]
    qL_t = [float(v) for v in pose["left_arm_deg"]]
    qR_t = [float(v) for v in pose["right_arm_deg"]]
    if MIRROR:                                   # 左臂：规划帧状态 = 真实状态的镜像
        waist, head = -waist_t, [-head_t[0], head_t[1]]
        q_now, left = mq_(qL_t), mq_(qR_t)       # 规划帧"右臂"= 真实左臂；"左臂"（另一条）= 真实右臂
    else:
        waist, head, left, q_now = waist_t, list(head_t), list(qL_t), list(qR_t)
    # 回位目标：当前姿态若小幅超出标称限位（实机软限位与文件不一致，左肘 88~90° vs 标称 84.8°），
    # 保持器允许保持但拒绝把目标发到更外面，所以回位点要夹回限位内（首段起点仍用真实 q_now）。
    q_home = list(q_now)
    if _LIM_PLAN["v"] is not None:
        q_home = [min(max(float(v), lo_ + 0.8), hi_ - 0.8) for v, (lo_, hi_) in zip(q_now, _LIM_PLAN["v"])]
        _dhome = max(abs(a - b) for a, b in zip(q_home, q_now))
        if _dhome > 0.05:
            print("    回位点修正 %.1f°：当前姿态小幅越界，回位目标夹到限位内 %s" % (
                _dhome, [round(v, 1) for v in q_home]))
    print("    腰=%.2f 头=[%.2f, %.2f]  高度 hips=%.1f mm%s" % (
        waist_t, head_t[0], head_t[1], float(pose.get("hips_height_mm", float("nan"))),
        "   ← 左臂模式：规划帧内 y 已镜像，日志坐标在真实世界取反 y 即可" if MIRROR else ""))
    json.dump(pose, open(os.path.join(args.out, "pose.json"), "w"), indent=2)
    import cv2
    try:
        cv2.imwrite(os.path.join(args.out, "rgb.png"), color)
        np.save(os.path.join(args.out, "depth_m.npy"), depth)
    except Exception as e:
        print("    [WARN] 存图失败 %s" % e)

    objs, plane = PL.detect_and_locate(color, depth, intr, calib, waist_t, head_t, conf=args.conf)
    # [环境扫描] 场景相对机器人基座的平移：SCENE_DX_MM>0 = 桌子更远（盆骨前端→桌前沿距离更大）；
    # SCENE_DZ_MM>0 = 桌子更高（等效机身更低）；SCENE_DZ_MM<0 = 机身更高。
    # 绝对参数（优先）：
    #   HIPS_MM = 升降/髋部实测高度（state.hips_height_mm）；采集基准 508.41 mm
    #   EDGE_MM = 盆骨前端→桌前沿距离；采集基准 250 mm（可 EDGE_REF_MM 覆盖）
    _hips_cap = float(pose.get("hips_height_mm", 0.0))
    _hips_env = os.environ.get("HIPS_MM")
    _edge_env = os.environ.get("EDGE_MM")
    if _hips_env not in (None, ""):
        _hips_set = float(_hips_env)
        SCENE_DZ = _hips_cap - _hips_set          # 机身升高 = 场景相对降下
        pose["hips_height_mm"] = _hips_set        # 让计划/预检的 hips 也是参数值
        print("    [param] HIPS_MM=%.2f（采集基准 %.2f mm，Δ=%+.1f）" % (_hips_set, _hips_cap, _hips_set - _hips_cap))
    else:
        SCENE_DZ = float(os.environ.get("SCENE_DZ_MM", "0"))
    if _edge_env not in (None, ""):
        _edge_ref = float(os.environ.get("EDGE_REF_MM", "250"))
        SCENE_DX = float(_edge_env) - _edge_ref
        print("    [param] EDGE_MM=%.0f（基准 %.0f mm，Δ=%+.0f）" % (float(_edge_env), _edge_ref, SCENE_DX))
    else:
        SCENE_DX = float(os.environ.get("SCENE_DX_MM", "0"))
    if abs(SCENE_DX) > 1e-9 or abs(SCENE_DZ) > 1e-9:
        for o_ in objs:
            for k_ in ("base_xyz_mm", "roi_xyz_mm"):
                p_ = o_.get(k_)
                if p_ is not None:
                    o_[k_] = [float(p_[0]) + SCENE_DX, float(p_[1]), float(p_[2]) + SCENE_DZ]
            af_ = o_.get("axis_fit")
            if af_:
                if af_.get("axis_xy") is not None:
                    af_["axis_xy"] = [float(af_["axis_xy"][0]) + SCENE_DX, float(af_["axis_xy"][1])]
                af_["z_low"] = float(af_["z_low"]) + SCENE_DZ
                af_["z_high"] = float(af_["z_high"]) + SCENE_DZ
        print("    [env-scan] 场景平移 dx=%+.0f dz=%+.0f mm（机身升高 %+.0f，桌距 %+.0f）" % (
            SCENE_DX, SCENE_DZ, -SCENE_DZ, SCENE_DX))
    if MIRROR:                                   # 感知结果在真实基座系 → 镜像进规划帧（相机图像本身不能镜像）
        for o in objs:
            af = o.get("axis_fit")
            if af and af.get("axis_xy") is not None:
                af["axis_xy"] = [float(af["axis_xy"][0]), -float(af["axis_xy"][1])]
            for key in ("base_xyz_mm", "roi_xyz_mm"):
                p = o.get(key)
                if p is not None:
                    o[key] = [float(p[0]), -float(p[1]), float(p[2])]
    tgt = None
    excludes = parse_exclude_xy(args.exclude_xy)
    if MIRROR:
        excludes = [(ex, -ey, er) for ex, ey, er in excludes]
    bottles_, n_basket, n_excl = filter_targets(objs, args.target_cls, args.max_reach, excludes)
    if n_basket:
        print("    已在篮内、跳过 %d 个 %s（不再作为抓取目标）" % (n_basket, args.target_cls))
    if n_excl:
        print("    在排除圈内、跳过 %d 个 %s（上一轮连续失败）：%s"
              % (n_excl, args.target_cls, ", ".join("(%.0f,%.0f)r%.0f" % e for e in excludes)))
    if args.target_xy:
        tx_, ty_ = [float(v) for v in args.target_xy.split(",")]
        if MIRROR:
            ty_ = -ty_
        if bottles_:
            tgt = min(bottles_, key=lambda o: float(np.hypot(o["axis_fit"]["axis_xy"][0] - tx_, o["axis_fit"]["axis_xy"][1] - ty_)))
    else:
        for o in sorted(objs, key=lambda x: -x["conf"]):
            if o in bottles_:
                tgt = o
                break
    print("    检测到 %d 个目标：%s" % (len(objs), [(o["cls"], round(o["conf"], 2)) for o in objs]))
    if tgt is None:
        print("    [BLOCK] 没找到可达的 %s" % args.target_cls)
        return 2
    fit = tgt["axis_fit"]
    bx, by = [float(v) for v in fit["axis_xy"]]
    r_bot = float(fit["radius_mm"])
    print("    目标 %s conf=%.2f  轴心 [%.1f, %.1f]  拟合半径 %.1f  瓶高 z[%.1f, %.1f]（画面截断，仅参考）"
          % (tgt["cls"], tgt["conf"], bx, by, r_bot, fit["z_low"], fit["z_high"]))
    # ---- 抓取偏置：把"检测/几何模型"的系统性残差一次吃掉（手册 6.5~6.7 的一致点补偿） ----
    # 语义（2026-12-05 起）：offset 是**该臂自己的真实世界基座系**偏置，加到"检测到的瓶轴坐标"上
    # = 这只手实际要多走这么多。左右臂各自独立配置，左臂不再沿用右臂的规划帧数值——
    # 左臂规划在镜像帧里跑，所以应用时把 dy 取反（真实 +y ↔ 规划帧 −y），dx/dz 不变。
    # 来源优先级：--grasp-offset > calibration.yaml 的 grasp_offsets[类][臂] > 左臂无专用项时按镜像借右臂 (dx,−dy,dz) > 无。
    off_src, off = "none", None          # off：真实世界、该臂的偏置
    if args.grasp_offset:
        off, off_src = parse_offset_arg(args.grasp_offset), "命令行 --grasp-offset（真实世界基座系）"
    else:
        arm_key = "left_arm" if MIRROR else "right_arm"
        offs_cfg = load_grasp_offsets(cd)
        off = pick_grasp_offset(offs_cfg, tgt["cls"], arm_key)
        off_src = "calibration.yaml grasp_offsets.%s.%s" % (tgt["cls"], arm_key) if off else "none"
        if off is None and arm_key == "left_arm":
            off_r = pick_grasp_offset(offs_cfg, tgt["cls"], "right_arm")
            if off_r is not None:
                # 左右臂严格镜像：同一物理残差在左臂上的真实世界方向是右臂的 (dx,−dy,dz)
                off = [off_r[0], -off_r[1], off_r[2]]
                off_src = ("calibration.yaml grasp_offsets.%s.right_arm 的镜像 (dx,−dy,dz)"
                           "（左臂无专用项）" % tgt["cls"])
    # 规划帧偏置：左臂规划帧 y 是真实世界的镜像
    off_plan = None if off is None else ([off[0], -off[1], off[2]] if MIRROR else list(off))
    if off is not None and any(abs(v) > 1e-9 for v in off):
        print("    抓取偏置 [%.1f, %.1f, %.1f] mm（%s）" % (off[0], off[1], off[2], off_src))
        if MIRROR:
            print("      真实世界基座系 → 规划帧（左臂 y 镜像）：[%.1f, %.1f, %.1f] mm"
                  % (off_plan[0], off_plan[1], off_plan[2]))
    elif off is not None:
        print("    抓取偏置 = 0（%s）" % off_src)
    p3 = tgt.get("base_xyz_mm")
    if p3:
        dxy = math.hypot(bx - float(p3[0]), by - float(p3[1]))
        print("    交叉检查：圆柱轴心 vs 检测框 3D 中心 %.1f mm%s" % (
            dxy, "  ← 偏大：瓶子可能被遮挡/误检，抓取前务必目视确认，必要时换目标" if dxy > 25.0 else ""))

    # =================== 3. 桌面 ===================
    print("\n[3] 桌面平面")
    T_bc = calib.get_T_base_cam(waist_t, head_t[0], head_t[1])     # 相机变换必须用真实位姿（图像是物理的）
    cvol = CollisionVolume(cell_mm=10.0).build(depth, intr, T_bc)
    if abs(SCENE_DX) > 1e-9 or abs(SCENE_DZ) > 1e-9:
        # 桌子/场景整体平移：局部高度图随桌面走，原点/桌面高度/平面 d 一起改
        cvol.origin = np.asarray(cvol.origin, dtype=float) + np.array([SCENE_DX, 0.0, SCENE_DZ])
        cvol.table_z_base_mm = float(cvol.table_z_base_mm) + SCENE_DZ
        cvol.plane_height_mm = float(cvol.plane_height_mm) - float(
            np.dot(np.asarray(cvol.plane_normal, dtype=float), np.array([SCENE_DX, 0.0, SCENE_DZ])))
    n_pl = np.asarray(cvol.plane_normal, dtype=float)
    d_pl = float(cvol.plane_height_mm)
    if MIRROR:                                   # 平面方程 n·p+d=0：镜像后 n_y→−n_y、d 不变
        n_pl = np.array([n_pl[0], -n_pl[1], n_pl[2]], dtype=float)

    def tz_at(x, y):
        return float((-d_pl - n_pl[0] * float(x) - n_pl[1] * float(y)) / n_pl[2])

    tilt = float(np.degrees(np.arccos(min(1.0, abs(n_pl[2])))))
    print("    法向=[%.5f %.5f %.5f] 倾斜 %.2f°  瓶处桌面 z=%.1f" % (n_pl[0], n_pl[1], n_pl[2], tilt, tz_at(bx, by)))
    hm = cvol.hmap
    flat = np.isfinite(hm) & (np.abs(hm) < 30.0)
    ii, jj = np.nonzero(flat)
    lx = cvol.x0 + (jj + 0.5) * cvol.cell
    ly = cvol.y0 + (ii + 0.5) * cvol.cell
    px = cvol.local_to_base(np.c_[lx, ly, np.zeros(len(lx))])
    if MIRROR:
        px[:, 1] = -px[:, 1]
    TX0, TX1 = float(px[:, 0].min()) - TABLE_EXTEND_MM, float(px[:, 0].max()) + TABLE_EXTEND_MM
    TY0, TY1 = float(px[:, 1].min()) - TABLE_EXTEND_MM, float(px[:, 1].max()) + TABLE_EXTEND_MM
    print("    桌面占地(外扩%.0f) x[%.0f, %.0f] y[%.0f, %.0f]" % (TABLE_EXTEND_MM, TX0, TX1, TY0, TY1))
    # 平面拟合健全性：2026-12-04 现场出现过一次把竖直面（纸箱/篮壁）当桌面（倾斜 89.6°、z=-85585 mm），
    # 下游 IK/路径检查全变垃圾。正常桌面倾斜 ~3°、瓶处 z 在 -100~-20 之间。
    if tilt > 10.0 or not (-200.0 <= tz_at(bx, by) <= 50.0):
        print("    [BLOCK] 桌面平面拟合异常（倾斜 %.1f°、瓶处桌面 z=%.1f mm）——可能拍到了竖直面；请重新取帧或调整头部" % (
            tilt, tz_at(bx, by)))
        return 2

    def hmap_h(x, y):
        if MIRROR:                                   # 规划帧查询 → 真实世界查询
            y = -y
        lp = cvol.base_to_local(np.array([x, y, cvol.table_z_base_mm]))
        ix_, iy_ = int((lp[0] - cvol.x0) / cvol.cell), int((lp[1] - cvol.y0) / cvol.cell)
        if 0 <= ix_ < cvol.nx and 0 <= iy_ < cvol.ny:
            h_ = cvol.hmap[iy_, ix_]
            return float(h_) if np.isfinite(h_) else None
        return None

    # =================== 4. 通用：IK 候选 / 包络 / 路径检查 ===================
    def ik_cands(p6, seed, pos_only=False, limit=14, extra=()):
        cands = []
        for sd in [list(seed)] + [list(e) for e in extra] + EXTRA_SEEDS + default_seeds("right_arm", seed)[1:]:
            try:
                r = kin.ik_arm("right_arm", p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True,
                               position_only=pos_only, max_iters=200)
            except Exception:
                continue
            if not r.success or r.pos_err_mm > 2.0:
                continue
            qq = [float(v) for v in r.q_deg]
            if not (ELBOW["v"][0] <= qq[3] <= ELBOW["v"][1]):
                continue
            if any(max(abs(a - b) for a, b in zip(qq, c)) < 1.0 for c in cands):
                continue
            cands.append(qq)
        cands.sort(key=lambda qq: max(abs(a - b) for a, b in zip(qq, seed)))
        return cands[:limit]

    def axes(q7):
        T = kin.fk_arm_se3("right_arm", np.radians(list(q7)), waist_q_rad=np.radians(waist), use_tcp=True)
        return T[:3, 0], T[:3, 1], T[:3, 2]

    def upright_deg(q7):
        return float(np.degrees(np.arccos(min(1.0, abs(axes(q7)[2][2])))))   # TCP z 轴与竖直夹角（瓶不倾）

    def hand_sane(q7):
        """位置 IK（姿态自由）解的朝向合理性：掌心仍朝瓶、手指水平朝前~前上方。

        按"斜向前伸 ψ"预期的手系方向判，ψ=0 时与旧判据等价（xax[0]≥0.8、yax[1]≥0.9）。"""
        xax, yax, _ = axes(q7)
        c, s = math.cos(math.radians(PSI)), math.sin(math.radians(PSI))
        ex = np.array([c, s, 0.0])          # 手指应有的水平方向（Rz(ψ)·X）
        ey = np.array([-s, c, 0.0])         # 掌法线应有的水平方向（Rz(ψ)·Y）
        return bool(float(xax @ ex) >= 0.85 and 0.0 <= float(xax[2]) <= 0.7 and float(yax @ ey) >= 0.85)

    def envelope(q7, holding=False):
        """球链 + 手部（腕→指尖 8 点，最低点 = 轴线 − 50）；holding 时加"瓶"粗圆柱（底/中/顶三圈）。"""
        T = make_se3([0, 0, TORSO_Z], rot_z(np.radians(waist)))
        fr = [T.copy()]
        for i, (xyz, axis, lo, hi) in enumerate(kin._chain("right_arm")):
            T = T @ make_se3(xyz, rot_axis(axis, np.radians(q7[i])))
            fr.append(T.copy())
        pts = []
        for i in range(1, 8):
            p = fr[i][:3, 3] * 1000
            pts.append((p[0], p[1], p[2], JOINT_R, False, False))
        for i in range(1, 7):
            a, b = fr[i][:3, 3], fr[i + 1][:3, 3]
            nseg = max(1, int(np.ceil(float(np.linalg.norm(b - a)) / LINK_STEP)))
            for k in range(1, nseg):
                p = (a + (b - a) * (k / nseg)) * 1000
                pts.append((p[0], p[1], p[2], LINK_R, False, False))
        Tw = fr[7]                                    # TCP 系：X 沿手指、Z 沿瓶轴（手水平时 = 竖直向上）
        for sd_mm in HAND_AXIS_MM:                    # 手部最低点：手系里沿 −Z 下移 HAND_DROP（手倾斜时跟着手转）
            p = (Tw @ np.array([sd_mm / 1000.0, 0, -HAND_DROP_MM / 1000.0, 1.0]))[:3] * 1000
            pts.append((p[0], p[1], p[2], 0.0, True, False))
        if holding:
            # 瓶与手固连：瓶轴过 TCP 前方 35（沿手指），沿手 Z 轴向下 85（瓶底）、向上 80（瓶顶）。
            # 半径 73 = 瓶轴相对 TCP 前后 ±35 + 瓶半径 + 5，是绕"过 TCP 的手 Z 轴"的圆柱；手倾斜时圆柱跟着倾斜。
            for dz in (-BOTTLE_BELOW, -BOTTLE_BELOW * 0.5, 0.0, BOTTLE_above):
                for k in range(8):
                    a = 2 * math.pi * k / 8
                    p = (Tw @ np.array([(TCP_OFF_X + HOLD_R * math.cos(a)) / 1000.0, (TCP_OFF_Y + HOLD_R * math.sin(a)) / 1000.0,
                                        dz / 1000.0, 1.0]))[:3] * 1000
                    pts.append((p[0], p[1], p[2], 0.0, True, True))
        return pts

    # ---- 起始姿态自己的点云不能当障碍（2026-12-05） ----
    # --park ready 让臂停在桌面工作区上方，下一帧深度图里会出现自己的手/臂（实测 TCP 投影到
    # 图像 (605,393)，仍在大图内）。高度图会把它记成 ~200 mm 障碍，起步段和回程都会被判"穿障"。
    # 处理：把起始姿态包络在 XY 上 45 mm 内的 hmap 格置 NaN（未知）。只影响"表上障碍"，
    # 自碰撞仍由运动学球链独立检查；真障碍若恰好被停住的手挡住，本来也是深度盲区。
    _fp = envelope(q_now, holding=False)
    _masked = 0
    for (_px, _py, _pz, _r, _ish, _isb) in _fp:
        _qy = -_py if MIRROR else _py
        _lp0 = cvol.base_to_local(np.array([_px, _qy, cvol.table_z_base_mm]))
        _ix0 = int((_lp0[0] - cvol.x0) / cvol.cell)
        _iy0 = int((_lp0[1] - cvol.y0) / cvol.cell)
        for _dix in range(-6, 7):                              # 45 mm / 10 mm 格 + 余量
            for _diy in range(-6, 7):
                _ix, _iy = _ix0 + _dix, _iy0 + _diy
                if not (0 <= _ix < cvol.nx and 0 <= _iy < cvol.ny):
                    continue
                _bp = cvol.local_to_base(np.array([cvol.x0 + (_ix + 0.5) * cvol.cell,
                                                   cvol.y0 + (_iy + 0.5) * cvol.cell,
                                                   cvol.table_z_base_mm]))
                if math.hypot(float(_bp[0]) - _px, float(_bp[1]) - _qy) > 45.0:
                    continue
                if np.isfinite(cvol.hmap[_iy, _ix]):
                    cvol.hmap[_iy, _ix] = np.nan
                    _masked += 1
    if _masked:
        print("    起始姿态自遮挡：高度图置未知 %d 格（%d 个自包络点，45 mm，仅本帧规划用）" % (_masked, len(_fp)))

    WALL = {"v": None}         # 投放段启用：目标篮近沿实心墙 (x0, x1, y0, y1, 高度 mm)

    def seg_check(name, q0, q1, n=60, exempt_box=False, holding=False, verbose=True, exclude_bottle=None):
        """逐点：穿桌（球底 < 桌面 + 余量）、障碍（手/瓶最低点 < 高程图障碍顶 + 余量）、自碰、盒内、限位；
        holding 时另查手 Z 轴竖直（≤ UPRIGHT_PATH_DEG）。exclude_bottle=(x,y,r)：抓取目标瓶自身不算障碍。"""
        viol, min_clear, worst = 0, 1e9, None
        obs_viol, obs_min, obs_worst = 0, 1e9, None
        up_max = 0.0
        up_end = None
        # 悬停/进近的"手平举"：高空 lift->transit / transit->pre_hover 允许倾斜（左臂 29° 高空段会被误拦）；
        # 到达 pre 的段只要求"终点平举"；贴瓶侧入 pre->grasp 全程平举（2026-12-04 现场：拇指压瓶盖）。
        _base = str(name).split("#")[0].split("(")[0]
        need_up = holding or _base == "pre->grasp"
        need_end = _base in ("transit->pre_approach", "pre_hover_low->pre_approach")
        _up_lim = UPRIGHT["path"] if holding else 10.0     # 空手进近要求更平（手平举悬停/下降）
        for s in range(n + 1):
            qq = (np.array(q0) + (np.array(q1) - np.array(q0)) * smooth(s / n)).tolist()
            if need_up or need_end:
                _u = upright_deg(qq)
                if need_up:
                    up_max = max(up_max, _u)
                if need_end:
                    up_end = _u
            for (x, y, z_low, r, is_hand, is_bottle) in envelope(qq, holding):
                if TX0 <= x <= TX1 and TY0 <= y <= TY1:
                    # 手/臂留 TABLE_MARGIN 余量；持着的瓶在抓取瞬间瓶底就贴着桌面，只要求不穿桌。
                    # 瓶包络是绕 TCP 半径 73 的保守圆柱，桌面倾斜 3.7° 时圈上远端的桌面高出约 5 mm → 起抬容差 6 mm
                    cl = z_low - r - (tz_at(x, y) + (BOTTLE_LIFT_TOL_MM if is_bottle else TM))
                    if cl < min_clear:
                        min_clear, worst = cl, (s / n, x, y, z_low - r)
                    if cl < 0:
                        viol += 1
                if is_hand:
                    if exclude_bottle and float(np.hypot(x - exclude_bottle[0], y - exclude_bottle[1])) < exclude_bottle[2] + OBST_EXCL_MM:
                        continue
                    wl = WALL["v"]                     # 目标篮近沿实心墙 (x0, x1, y0, y1, 高度)：高度图对网眼篮壁有空洞
                    if wl and wl[0] <= x <= wl[1] and wl[2] <= y <= wl[3]:
                        cl_w = (z_low - tz_at(x, y)) - wl[4]
                        if cl_w < obs_min:
                            obs_min, obs_worst = cl_w, (s / n, x, y, wl[4], z_low - tz_at(x, y), "篮沿墙")
                        if cl_w < OBST_MARGIN_MM:
                            obs_viol += 1
                    h_ = hmap_h(x, y)
                    if h_ is not None and h_ > OBST_MIN_H_MM:
                        cl_o = (z_low - tz_at(x, y)) - h_
                        if cl_o < obs_min:
                            obs_min, obs_worst = cl_o, (s / n, x, y, h_, z_low - tz_at(x, y), "瓶" if is_bottle else "手")
                        if cl_o < OBST_MARGIN_MM:
                            obs_viol += 1
        worst_path, vlist = SCC.check_path(kin, [q0, q1], waist, head, left, 18)
        lim = lim_box

        def inb(qq):
            p = kin.fk_arm_pose("right_arm", qq, waist_q_deg=waist, use_tcp=True)
            return (lim["x"][0] <= p[0] <= lim["x"][1] and lim["y"][0] <= p[1] <= lim["y"][1]
                    and lim["z"][0] <= p[2] <= lim["z"][1])

        ob = inb(q1) or exempt_box
        # 起始姿态只在"盒外豁免"的段上检查（那是机器人当前所在姿态）。起始姿态可能因标称限位与实机不符
        # 而小幅越界（左肘 88~90° vs 标称 84.8°），保持器允许存在 → 用 tol_out=10° 只拦真正离谱的姿态。
        lbad = sdk_limits_ok(q1) + (sdk_limits_ok(q0, tol_out=10.0) if exempt_box else [])
        up_ok = (not need_up) or up_max <= _up_lim
        if need_end:
            up_ok = up_ok and (up_end is not None and up_end <= 10.0)
        ok = (viol == 0) and (obs_viol == 0) and (worst_path["min_mm"] >= SELF_MIN) and (len(vlist) == 0) \
            and ob and not lbad and up_ok
        ck = {"table_min_clear_mm": (None if min_clear >= 1e8 else round(min_clear, 1)), "table_viol": viol,
              "obst_min_clear_mm": (None if obs_min >= 1e8 else round(obs_min, 1)), "obst_viol": obs_viol,
              "self_min_mm": round(float(worst_path["min_mm"]), 1), "self_danger": len(vlist), "in_box": bool(ob),
              "box_exempt": bool(exempt_box), "limits_bad": lbad, "upright_max_deg": round(up_max, 1),
              "upright_limit_deg": float(UPRIGHT["path"]), "holding": bool(holding), "ok": bool(ok)}
        if verbose:
            print("    %-26s 桌内净空 %5s  穿桌 %-3d 障碍净空 %5s  穿障 %-3d 自碰 %4.0f 危险 %d 盒内 %-5s 限位 %-4s 竖直 %4.1f° %s"
                  % (name, ("%.0f" % min_clear) if min_clear < 1e8 else "桌外", viol,
                     ("%.0f" % obs_min) if obs_min < 1e8 else "无障碍", obs_viol, worst_path["min_mm"], len(vlist),
                     ("豁免" if exempt_box else ob), "OK" if not lbad else lbad, up_max, "OK" if ok else "FAIL"))
            if worst and min_clear < 1e8:
                print("        最差点 t=%.2f (%.0f, %.0f) 球底 %.0f" % worst)
            if obs_worst:
                print("        障碍最差点 t=%.2f (%.0f, %.0f) 障碍高 %.0f 高差 %.0f %s" % obs_worst)
        if DEBUG and not verbose and (obs_worst or worst):
            print("        [DEBUG] %-22s %s %s" % (
                name, ("障碍 t=%.2f (%.0f, %.0f) 障碍高 %.0f 高差 %.0f %s" % obs_worst) if obs_worst else "",
                ("桌 t=%.2f (%.0f, %.0f) 球底 %.0f" % worst) if (worst and min_clear < 1e8) else ""))
        ck["summary"] = "桌内净空 %s mm 穿桌 %d 障碍净空 %s mm 穿障 %d 自碰 %.0f mm 危险 %d 盒内 %s 限位 %s 竖直 %.1f°" % (
            ck["table_min_clear_mm"], viol, ck["obst_min_clear_mm"], obs_viol, ck["self_min_mm"], len(vlist), ob,
            "OK" if not lbad else lbad, up_max)
        return ok, ck

    def choose(name, p6, seed, q_from, exempt_box=False, pos_only=False, hand_check=False, holding=False,
               exclude_bottle=None, extra_seeds=(), min_margin=None, margin_required=False):
        """按离上一航点由近到远遍历 IK 候选（航点须竖直），取第一个路径检查通过的。返回 (q, ck, 尝试数)。
        min_margin：优先要"离官方限位余量 ≥ min_margin"的解；没有时若 margin_required 则视为无解，否则退回第一个通过的解
        （用于不要求精度的过渡点）。"""
        n_try = 0
        last_ck = None
        first = None
        for qq in ik_cands(p6, seed, pos_only, extra=extra_seeds):
            if hand_check and not hand_sane(qq):
                continue
            if holding and upright_deg(qq) > UPRIGHT["wp"]:
                continue
            n_try += 1
            ok, ck = seg_check(name, q_from, qq, exempt_box=exempt_box, holding=holding,
                               verbose=(DEBUG and bool(os.environ.get("PLAN_DEBUG_VERBOSE"))), n=36,
                               exclude_bottle=exclude_bottle)
            last_ck = ck
            if ok:
                if min_margin is None or limits_margin(qq) >= min_margin:
                    return qq, ck, n_try
                if first is None:
                    first = (qq, ck, n_try)
        if first is not None and not margin_required:
            print("        (%s：没有限位余量 ≥%.0f° 的解，退回第一个通过的解，余量 %.1f°)" % (name, min_margin, limits_margin(first[0])))
            return first
        if first is not None:
            print("        (%s：有通过路径检查的解但限位余量都 <%.0f°（最大 %.1f°），按要求不用)" % (name, min_margin, limits_margin(first[0])))
        if n_try:
            print("        (%s：%d 个候选均未通过路径检查；最后一个候选 → %s)" % (name, n_try, last_ck.get("summary")))
        return None, None, n_try

    def fk_tcp(q7):
        p = kin.fk_arm_pose("right_arm", list(q7), waist_q_deg=waist, use_tcp=True)
        return [round(float(p[0]), 1), round(float(p[1]), 1), round(float(p[2]), 1)]

    def in_box_q(q7):
        """该关节解的 TCP 是否在软限位盒内（回程停车点豁免判断用）。"""
        p = kin.fk_arm_pose("right_arm", list(q7), waist_q_deg=waist, use_tcp=True)
        return (lim_box["x"][0] <= p[0] <= lim_box["x"][1] and lim_box["y"][0] <= p[1] <= lim_box["y"][1]
                and lim_box["z"][0] <= p[2] <= lim_box["z"][1])

    def fk6(q7):
        """规划解的实际 TCP 位姿 [x, y, z, rx, ry, rz]（mm / deg）。位置 IK 兜底出的解姿态未必是期望值，
        执行器做重力下垂校正时要以"这个解"为基准和种子，所以航点记的是 FK 而不是期望位姿。"""
        p = kin.fk_arm_pose("right_arm", list(q7), waist_q_deg=waist, use_tcp=True)
        return [round(float(v), 4) for v in p]

    segments, waypoints = [], {}

    def add_path(name, q0, q1, holding, exempt_box=False, exclude_bottle=None):
        """把 q0→q1（已通过 seg_check 的整段）按 60° 拆成保持器可接受的子段，登记进 segments。

        速度按段名分档：空手高位过渡段走 TRANSIT_SPEED（保持器 16°/s 上限），其余走 SPEED（8°/s）。
        每段的档位和时长都写进计划，执行器原样转发给 ctrl_hold，不在执行期重新猜。
        单关节行程 <0.05° 的子段直接丢弃：保持器 validate_move 会以"目标与当前参考相同"拒收
        （连续多轮从准备位起步时，首个 ready->transit 常常正好是同一点）。"""
        pts_ = split_path(q0, q1)
        out = []
        for i in range(len(pts_) - 1):
            sub_name = "%s%s" % (name, "" if len(pts_) == 2 else "#%d" % (i + 1))
            mclass = motion_class_for(sub_name)
            spd = TRANSIT_SPEED if mclass == "transit" else (CARRY["speed"] if mclass == "carry" else SPEED)
            mx, dur = seg_dur(pts_[i], pts_[i + 1], spd)
            if mx < 0.05:
                continue
            segments.append({"name": sub_name, "group": "right_arm",
                             "q0_deg": [round(v, 3) for v in pts_[i]], "q1_deg": [round(v, 3) for v in pts_[i + 1]],
                             "dmax_deg": round(mx, 2), "dur_s": dur, "holding": bool(holding),
                             "speed_deg_s": spd, "motion_class": mclass,
                             "exempt_box": bool(exempt_box), "excl_bottle": exclude_bottle is not None,
                             "excl": ([float(v) for v in exclude_bottle] if exclude_bottle else None),
                             "wall": (None if WALL["v"] is None else [float(v) for v in WALL["v"]]),
                             "upright_path": float(UPRIGHT["path"]),
                             "tcp0": fk_tcp(pts_[i]), "tcp1": fk_tcp(pts_[i + 1]), "included": True})
            out.append(sub_name)
        return out

    # =================== 5. 抓取段（pinch 几何）===================
    # 轴心兜底：拟合半径 <22（2026-12-04 现场偏到 16，实际 ~30）或轴心离点云质心 >10 mm 时，
    # 改用点云质心作抓取轴心（直立瓶从上往下看，轮廓质心≈轴心；检测的 axis_fit 偏前表面）
    pts_axis = []
    for dx_ in range(-80, 81, 10):
        for dy_ in range(-80, 81, 10):
            xx_, yy_ = bx + dx_, by + dy_
            v_ = hmap_h(xx_, yy_)
            if v_ is not None and v_ > 60.0:
                pts_axis.append((xx_, yy_))
    if pts_axis:
        cxa = sum(p[0] for p in pts_axis) / len(pts_axis)
        cya = sum(p[1] for p in pts_axis) / len(pts_axis)
        da = math.hypot(cxa - bx, cya - by)
        if r_bot < 22.0 or da > 10.0:
            print("    轴心修正：检测 (%.1f, %.1f) r=%.1f → 点云质心 (%.1f, %.1f)（差 %.1f mm，%d 个格）"
                  % (bx, by, r_bot, cxa, cya, da, len(pts_axis)))
            bx, by = float(cxa), float(cya)
    # 抓取偏置必须加在"轴心修正之后"：修正会用点云质心覆盖 bx/by，若先加偏置就会被它抹掉。
    # 语义：offset = 手实际要多走多少，加到抓取目标上。注意它只移动"手要去的地方"，
    # 不移动"瓶子真实在哪"——排除圈/障碍图必须仍以真实瓶轴为中心，否则手会把目标瓶自己当成障碍。
    bx_det, by_det = float(bx), float(by)
    if off_plan is not None and any(abs(v) > 1e-9 for v in off_plan):
        print("    抓取偏置（规划帧）[%.1f, %.1f, %.1f] mm → 抓取目标 [%.1f, %.1f] 修正为 [%.1f, %.1f]"
              % (off_plan[0], off_plan[1], off_plan[2], bx, by, bx + off_plan[0], by + off_plan[1]))
        bx, by = bx + off_plan[0], by + off_plan[1]
        zt_ = zt_ + off_plan[2]
    p_cur = kin.fk_arm_pose("right_arm", q_now, waist_q_deg=waist, use_tcp=True)
    print("\n[4] 抓取段（pinch：腕轴离桌 %.0f、瓶轴沿手指 %.0f、瓶轴离掌面 %.0f——掌心贴瓶身；TCP = 腕 + (170,35,0)）"
          % (zt_, xw_, yw_))
    # TCP 目标：瓶轴后方 TCP_BACK（X_w − 170）；y 方向按"瓶轴离掌面 Y_w"推深：TCP_y = by − (Y_w − 35)。
    # Y_w=35 时 TCP_y=by；Y_w=30 时再向瓶子推 5 mm，让掌心贴住瓶面（2026-12-04 真机：Y_w 实际 46.8 → 掌心悬空 17 mm，
    # 只有手指接触，闭合时把瓶挤跑）。
    # 斜向前伸 ψ：整条进近绕基座 Z 轴转 ψ，瓶轴相对腕轴仍落在手系窗口 (X_w, Y_w) 内——
    # 只是"往前多伸一段、侧向少挪一段"，让掌心能贴到瓶身而不必把腕轴平移到瓶子侧面。
    # ψ=0 时 hand_yaw_rot=单位阵，退化成旧式 [bx − TCP_BACK, by − TW]。
    gx, gy = tcp_target_xy(bx, by, xw_, yw_, PSI, +1.0, (TCP_OFF_X, TCP_OFF_Y))
    wx_w, wy_w = wrist_target_xy(bx, by, xw_, yw_, PSI, +1.0)
    ux, uy = approach_unit(PSI, +1.0)
    tcp_chk = np.array([wx_w, wy_w]) + hand_yaw_rot(PSI) @ np.array([TCP_OFF_X, TCP_OFF_Y])
    if abs(tcp_chk[0] - gx) > 1e-6 or abs(tcp_chk[1] - gy) > 1e-6:
        print("    [BLOCK] 抓取位换算自检失败（腕轴 + 旋转后 TCP 偏置 ≠ TCP 目标）")
        return 2
    # 自检：由腕轴目标反算回手系，必须还原 (X_w, Y_w)
    xw_c, yw_c = bottle_in_hand_frame(bx, by, wx_w, wy_w, PSI, +1.0)
    if abs(xw_c - xw_) > 1e-6 or abs(yw_c - yw_) > 1e-6:
        print("    [BLOCK] 抓取位换算自检失败（手系还原 %.3f/%.3f ≠ %.3f/%.3f）" % (xw_c, yw_c, xw_, yw_))
        return 2
    pre_x, pre_y = gx - args.side_offset * ux + float(args.hover_shift_x), gy - args.side_offset * uy + float(args.hover_shift_y)
    hover_x, hover_y = gx - args.hover_offset * ux, gy - args.hover_offset * uy
    side_y = pre_y                                  # 仅供旧打印/高点沿用（ψ=0 时二者一致）
    # 排除半径取 max(拟合半径, 名义瓶半径)：2026-12-04 现场拟合半径偏到 16（实际 ~30），
    # 排除圈太小 → 侧入时手擦过目标瓶自己的点云被误判为障碍（净空 -90 mm）。
    r_excl = max(float(r_bot), BOTTLE_R)
    # 排除圈以"真实瓶轴"为中心（bx_det/by_det），不是带偏置的抓取目标：
    # 否则偏置一加大，目标瓶自己的点云就跑到圈外，手会被判成"撞上目标瓶"。
    excl = (bx_det, by_det, r_excl)
    # 夹住后的短抬/转运高点：瓶已在手里，原位置是空的，但高度图里还留着它站立的点云（半径按 r+25 覆盖噪声）
    excl_hold = (bx_det, by_det, r_excl + 25.0)
    print("    抓取位 TCP=[%.1f, %.1f, 桌面+%.0f]  悬停 [%.1f, %.1f]（离抓取点 %.0f）→ 最后 %.0f mm 沿 (%.2f, %.2f) 侧入 [%.1f, %.1f]"
          % (gx, gy, zt_, hover_x, hover_y, args.hover_offset, args.side_offset, ux, uy, pre_x, pre_y))
    # 相对"真实瓶轴"的等效手系位置：这才是判断"瓶子进没进虎口"的数。
    # 有偏置时手多走了 (dx,dy)，瓶子在手里就相应往里挪；窗口复核打印的是相对"补偿后目标"的值，不能直接看。
    if off_plan is not None and any(abs(v) > 1e-9 for v in off_plan):
        c_, s_ = math.cos(math.radians(-PSI)), math.sin(math.radians(-PSI))
        ex_ = -(c_ * off_plan[0] - s_ * off_plan[1])
        ey_ = -(s_ * off_plan[0] + c_ * off_plan[1])
        print("    等效手系位置（真实瓶轴相对腕轴）：X_w≈%.1f  Y_w≈%.1f  ← 判断虎口深度看这两个数"
              "（X_w 越小=瓶越靠掌根；Y_w 越小=掌面越贴瓶身）" % (xw_ + ex_, yw_ + ey_))
    print("    手部最低点 = 桌面 +%.0f（要求 ≥ %.0f）" % (zt_ - HAND_DROP_MM, TM))
    if zt_ - HAND_DROP_MM < TM:
        print("    [BLOCK] zt 太低：手指离桌不足")
        return 2

    tz_cur = tz_at(p_cur[0], p_cur[1])
    z_cur_clear = float(p_cur[2] - tz_cur)             # 起始 TCP 离桌高度
    # 连续多轮：上一轮把臂停在"高位准备位"，这一轮就不该再走"先垂直抬起、再横移"的两段式起步。
    # 判据：TCP 已高于 READY_MIN_CLEAR_MM 且在工作区盒内（下垂位在盒外/桌下，不会误判）。
    high_start = (z_cur_clear >= float(args.lift_skip_clear)) and in_box_q(q_now)
    q_lift = None
    if high_start:
        q_lift = list(q_now)
        lift_names = []
        print("    起步姿态已在高位（TCP 离桌 %.0f mm ≥ %.0f，盒内）：跳过 lift_vert，直接去 transit（省 ~8 s）"
              % (z_cur_clear, float(args.lift_skip_clear)))
    else:
        hanging = float(q_now[3]) > 60.0          # 臂从下垂位起步：停车点只能是对折姿态，要挑限位余量大的解
        fold = tuple(FOLD_SEEDS) if hanging else ()
        if hanging:                               # 空手过渡点：肘下限放到 0°（VR 示范持瓶用过 3~5°，SDK 下限 −25.2°）；余量大的对折解肘角都在 2~4°
            ELBOW["v"] = ELBOW_PLACE
        for need_margin in ((True, False) if hanging else (False,)):
            for dz in (250.0, 230.0, 210.0, 190.0, 180.0, 160.0):
                qq, ck, n_try = choose("lift_vert", [p_cur[0], p_cur[1] - float(args.lift_side), tz_cur + dz, 0, 0, 0], q_now, q_now,
                                       exempt_box=True, extra_seeds=fold, min_margin=TRANSIT_MARGIN, margin_required=need_margin)
                if qq is None:
                    qq, ck, n_try = choose("lift_vert", [p_cur[0], p_cur[1] - float(args.lift_side), tz_cur + dz, 0, 0, 0], q_now, q_now,
                                           exempt_box=True, pos_only=True, hand_check=True, extra_seeds=fold,
                                           min_margin=TRANSIT_MARGIN, margin_required=need_margin)
                if qq is not None:
                    q_lift, lift_dz = qq, dz
                    break
            if q_lift is not None:
                break
        ELBOW["v"] = ELBOW_OK
        if q_lift is None:
            print("    [BLOCK] lift_vert 无通过路径检查的解")
            return 2
        print("    lift_vert(+%.0f)  q=%s  TCP=%s  限位余量 %.1f°%s" % (
            lift_dz, [round(v, 1) for v in q_lift], fk_tcp(q_lift), limits_margin(q_lift), "（下垂位起步）" if hanging else ""))
        lift_names = add_path("lift_vert", q_now, q_lift, False, exempt_box=True)

    q_transit = None
    transit_tcp_z = None
    tz_side = tz_at(pre_x, pre_y)
    if high_start:
        # 先从"当前高度"横移过去（省掉无谓的上抬），不行再按旧阶梯从高到低试
        base_dz = max(zt_ + 60.0, min(250.0, z_cur_clear))
        dz_list = tuple(dict.fromkeys([base_dz] + [250.0, 230.0, 210.0, 190.0, 180.0, 170.0, 160.0, 150.0, 140.0, 130.0, 120.0]))
        transit_name = "ready->transit"
    else:
        dz_list = (250.0, 230.0, 210.0, 190.0, 180.0, 170.0, 160.0, 150.0, 140.0, 130.0, 120.0)
        transit_name = "lift->transit"
    for dz in dz_list:
        zz = max(tz_at(gx, gy) + zt_ + 60.0, tz_side + dz)
        qq, ck, n_try = choose(transit_name, [pre_x, pre_y, zz, 0, 0, PSI], q_lift, q_lift, min_margin=TRANSIT_MARGIN)
        if qq is None:
            qq, ck, n_try = choose(transit_name, [pre_x, pre_y, zz, 0, 0, PSI], q_lift, q_lift,
                                   pos_only=True, hand_check=True, min_margin=TRANSIT_MARGIN)
        if qq is not None:
            q_transit, transit_dz = qq, zz - tz_side
            transit_tcp_z = float(fk_tcp(qq)[2])          # 实际到达的 TCP 高度（IK 可能略偏离目标 z）
            print("    transit(+%.0f)    q=%s  TCP=%s  限位余量 %.1f°" % (
                transit_dz, [round(v, 1) for v in qq], fk_tcp(qq), limits_margin(qq)))
            break
    if q_transit is None:
        print("    [BLOCK] transit 无通过路径检查的解")
        return 2
    # 从停车位（可能在软限位盒外，例如手臂自然下垂）往工作区走的这一段：起点在盒外时豁免盒检查。
    # 2026-12-04 现场：拆分子段 lift->transit#1 的端点落在盒外（x<180）被最终复查判 FAIL。
    transit_names = add_path(transit_name, q_lift, q_transit, False, exempt_box=(not in_box_q(q_lift)))

    qs, wp_tcp = {}, {}               # wp_tcp：各航点 TCP 位姿，执行器按实测关节做重力下垂校正后据此重解 IK
    prev_q = q_transit
    pre_segs, insert_segs = [], []
    # 抓前两段手姿态强制 (0,0,ψ)、不退回位置 IK：掌心朝瓶、手指水平，最后 side_offset 才是沿（旋转后）掌法线的纯侧向平移。
    # ψ 只绕竖直轴转手，手指仍水平、手 Z 轴仍竖直，所以 pinch 窗口 (X_w, Y_w) 仍然有效。
    # "approach" 相位到瓶旁 side_offset 处（pre_approach）为止；"insert" 相位单独成段，执行器现场校正后重解再执行。
    for seg_name, p6, wp in (("transit->pre_approach", [pre_x, pre_y, tz_at(pre_x, pre_y) + zt_, 0, 0, PSI], "pre_approach"),
                             ("pre->grasp", [gx, gy, tz_at(gx, gy) + zt_, 0, 0, PSI], "grasp")):
        qq, ck, n_try = choose(seg_name, p6, prev_q, prev_q, exclude_bottle=excl)
        if qq is None:
            print("    [BLOCK] %s：%d 个姿态 (0,0,%.0f) 的候选都没通过路径检查（抓前段不允许退回位置 IK）"
                  % (seg_name, n_try, PSI))
            return 2
        qs[wp], wp_tcp[wp] = qq, fk6(qq)
        sub = add_path(seg_name, prev_q, qq, False, exclude_bottle=excl)
        if wp == "pre_approach":
            pre_segs += sub
        else:
            insert_segs += sub
        print("    %-20s q=%s  TCP=%s" % (seg_name, [round(v, 1) for v in qq], fk_tcp(qq)))
        prev_q = qq
    q_grasp = qs["grasp"]
    # 复核抓取位在手系下的 (X_w, Y_w, zt)：ψ≠0 时必须旋回手系再比，不能直接用基座系差
    Tw = kin.fk_arm_se3("right_arm", np.radians(q_grasp), waist_q_rad=np.radians(waist), use_tcp=False)
    wpos = Tw[:3, 3] * 1000
    Xw_r, Yw_r = bottle_in_hand_frame(bx, by, wpos[0], wpos[1], PSI, +1.0)
    zt_r = float(wpos[2] - tz_at(wpos[0], wpos[1]))
    print("    抓取位复核（腕轴手系，ψ=%.0f°）：X_w=%.1f（窗口 185~235）Y_w=%.1f（目标 %.0f，允许 8~55）zt=%.1f（65~105）  %s"
          % (PSI, Xw_r, Yw_r, yw_, zt_r, "OK" if (185 <= Xw_r <= 235 and 8 <= Yw_r <= 55 and 65 <= zt_r <= 105) else "超出窗口!"))
    if not (185 <= Xw_r <= 235 and 8 <= Yw_r <= 55 and 65 <= zt_r <= 105):
        print("    [BLOCK] 抓取位超出 pinch 容差窗口")
        return 3
    all_ok = True

    # =================== 6. 短抬（持瓶包络）===================
    print("\n[5] 夹住后短抬 %.0f mm（手 + 瓶包络，要求竖直）" % args.lift_short)
    # 短抬终点回到 rpy_z=0：斜向前伸只用于"进瓶"这一下，一旦夹住就在短抬段里把腕轴转回 0
    # （绕竖直轴旋转，瓶跟着绕自身轴转，不会倾倒），这样后面的投放链与 ψ=0 时完全一致。
    # 同时把短抬点退回"真实瓶轴"对应的名义 TCP：贪心前伸进虎口后，手已经握住瓶，往回带 20~30mm
    # 瓶子不会脱手（瓶随手整体平移，握持关系不变），但能让后续投放链从一个不那么伸展的臂构型起步，
    # 避免"抓得越深、投放越够不到篮子"。
    gx_nom, gy_nom = tcp_target_xy(bx_det, by_det, xw_, yw_, PSI, +1.0, (TCP_OFF_X, TCP_OFF_Y))
    if abs(gx_nom - gx) > 1e-6 or abs(gy_nom - gy) > 1e-6:
        print("    短抬点退回名义位：抓取 TCP [%.1f, %.1f] → 短抬 TCP [%.1f, %.1f]（回带 %.1f mm）"
              % (gx, gy, gx_nom, gy_nom, math.hypot(gx_nom - gx, gy_nom - gy)))
    p_ls = [gx_nom, gy_nom, tz_at(gx_nom, gy_nom) + zt_ + args.lift_short, 0, 0, 0]
    # 短抬已是"夹住瓶"阶段：手保持水平时，瓶子离身体近会让肘角降到 3~5°（VR 示范持瓶正是 0~5°）。
    # 拾取段 15° 下限是为了侧入留余量，不该限制短抬；这里临时放开到 ELBOW_PLACE（0~110°）。
    ELBOW["v"] = ELBOW_PLACE
    q_lift_short, ck, n_try = choose("grasp->lift_short", p_ls, q_grasp, q_grasp, holding=True, exclude_bottle=excl_hold)
    if q_lift_short is None:       # 兜底同样要过路径检查（持瓶包络 + 手 Z 轴 ≤10°），不能裸取 IK 解
        q_lift_short, ck, n_try = choose("grasp->lift_short", p_ls, q_grasp, q_grasp, pos_only=True, hand_check=True, holding=True,
                                         exclude_bottle=excl_hold)
    ELBOW["v"] = ELBOW_OK
    if q_lift_short is None:
        print("    [BLOCK] 短抬无通过路径检查的解")
        return 2
    lift_segs = add_path("grasp->lift_short", q_grasp, q_lift_short, True, exclude_bottle=excl_hold)
    waypoints.update({"lift_short": q_lift_short})
    wp_tcp["lift_short"] = fk6(q_lift_short)

    phases = [{"name": "preshape", "hand": "pinch_ready"},
              {"name": "approach", "segments": lift_names + transit_names + pre_segs},
              {"name": "insert", "segments": insert_segs},
              {"name": "grasp", "profile": "pinch", "gate": {"require_trapped": True, "min_finger_contact": 2}},
              {"name": "lift_short", "segments": lift_segs, "gate": "holding"}]

    # =================== 7. 投放段 ===================
    place_chain = None
    if args.pick_only:
        print("\n[6] --pick-only：不规划投放")
    else:
        print("\n[6] 投放段")
        dest = rules.get(tgt["cls"])
        basket = None
        for o in objs:
            if o["cls"] == dest:
                basket = o
                break
        if basket is None:
            print("    [BLOCK] 没检测到目标篮 %s" % dest)
            return 2
        bbox = [float(v) for v in basket["bbox"]]
        print("    目标篮 %s conf=%.2f bbox=%s" % (dest, basket["conf"], bbox))
        # 篮内采样：框内缩 22%，反投影到基座系，只留贴桌面的点（按 (x,y) 处桌面高度筛，纠正倾斜）
        H_, W_ = depth.shape
        x1, y1, x2, y2 = bbox
        cands = []
        for v in np.linspace(y1 + (y2 - y1) * 0.22, y2 - (y2 - y1) * 0.22, 9):
            for u in np.linspace(x1 + (x2 - x1) * 0.22, x2 - (x2 - x1) * 0.22, 9):
                uu, vv = int(np.clip(u, 0, W_ - 1)), int(np.clip(v, 0, H_ - 1))
                z = float(depth[vv, uu])
                if not (0.2 < z < 1.8):
                    zs = depth[max(0, vv - 2):vv + 3, max(0, uu - 2):uu + 3]
                    zs = zs[(zs > 0.2) & (zs < 1.8)]
                    if len(zs) == 0:
                        continue
                    z = float(np.median(zs))
                p_cam = np.array([(uu - intr.cx) * z / intr.fx, (vv - intr.cy) * z / intr.fy, z])
                pb = calib.cam_point_to_base_mm(p_cam, waist_q_deg=waist_t, head_yaw_deg=head_t[0], head_pitch_deg=head_t[1])
                pb = np.array([float(pb[0]) + SCENE_DX, float(pb[1]), float(pb[2]) + SCENE_DZ])
                if MIRROR:                           # 相机反投影给的是真实世界点 → 镜像进规划帧
                    pb = np.array([float(pb[0]), -float(pb[1]), float(pb[2])])
                if abs(pb[2] - tz_at(pb[0], pb[1])) <= 40.0:
                    cands.append([float(pb[0]), float(pb[1])])
        cands = np.array(cands) if cands else np.zeros((0, 2))
        print("    篮内贴桌面候选 %d 个  x[%.0f, %.0f] y[%.0f, %.0f]" % (
            len(cands), cands[:, 0].min() if len(cands) else 0, cands[:, 0].max() if len(cands) else 0,
            cands[:, 1].min() if len(cands) else 0, cands[:, 1].max() if len(cands) else 0))
        if len(cands) == 0:
            print("    [BLOCK] 篮内没有有效落点")
            return 2
        ctr = cands.mean(axis=0)
        order = np.argsort(np.linalg.norm(cands - ctr, axis=1))

        def in_box(pt):
            return (lim_box["x"][0] + 10 <= pt[0] <= lim_box["x"][1] - 10 and lim_box["y"][0] + 10 <= pt[1] <= lim_box["y"][1] - 10)

        valid = [oi for oi in order if in_box(cands[oi])]          # 先剔除盒外点，再取最靠篮心的 12 个
        print("    篮心约 [%.0f, %.0f]：%s；盒内候选 %d/%d" % (
            ctr[0], ctr[1], "在工作空间盒内" if in_box(ctr) else
            "超出右臂工作空间盒（x 上限 %.0f）%.0f mm —— 只能投到篮子近侧" % (lim_box["x"][1], ctr[0] - lim_box["x"][1]), len(valid), len(order)))
        # ---- 投放路径 = VR 示范式：短抬位 → 倾斜上提（short->rise）→ 高位平移到篮子上方（rise->over）→ 下放（over->hover）→ 松手 ----
        # 依据 2026-12-04 00:30 的遥操作实录（VR_DEMO）：手保持水平时近身高处够不到（离线实测瓶正上方离桌 +145 以上无解），
        # 人是手倾斜约 30° 把瓶提到离桌 270~330，再平移过篮，然后下放到篮子上方松手，让瓶落入篮。
        # 持瓶约束只在投放段放宽到示范用过的范围（肘 0~110°、手倾斜 ≤35°）；拾取段仍用真机验证过的 15~110° / ≤10°。
        ELBOW["v"], UPRIGHT["wp"], UPRIGHT["path"] = ELBOW_PLACE, UPRIGHT_PLACE[0], UPRIGHT_PLACE[1]
        # 红篮近沿建成一道实心墙：深度图对网眼篮壁有空洞（离线实测 y=-210/-240 两行篮沿无数据），不能只靠高度图防撞。
        # 注意：扫描从"篮内候选最小 x − 150"开始，可能先撞到**目标瓶自己**（2026-12-04 12:14 现场：瓶轴 (412.8,-151.9)、
        # 半径 30，扫描在 x=430 命中瓶身并当成篮沿，建出错误实心墙压住抓取位）。扫描时必须跳过目标瓶及近旁物体。
        xs_near = []
        for yy_ in np.arange(float(cands[:, 1].min()) - 20.0, float(cands[:, 1].max()) + 21.0, 10.0):
            for xx_ in np.arange(float(cands[:, 0].min()) - 150.0, float(cands[:, 0].min()) + 20.0, 10.0):
                if float(np.hypot(xx_ - bx, yy_ - by)) < r_bot + 30.0:      # 目标瓶自身（含余量）不算篮沿
                    continue
                hh_ = hmap_h(xx_, yy_)
                if hh_ is not None and hh_ >= 60.0:
                    xs_near.append(xx_)
                    break
        x_near = float(min(xs_near)) if xs_near else float(cands[:, 0].min()) - 60.0
        wall_y = (float(cands[:, 1].min()) - 20.0, float(cands[:, 1].max()) + 20.0)
        print("    红篮近沿：高度图上首个 ≥60mm 的格 x=%.0f（%s）；篮内 y[%.0f, %.0f]；建成实心墙 x[%.0f, %.0f]" % (
            x_near, "高度图实测" if xs_near else "未采到，按候选点内缩 60mm 估计", wall_y[0], wall_y[1], x_near - 25.0, x_near + 45.0))
        # VR 交叉实录的 over/hover 关节姿态（右臂；规划帧同样适用）：
        #   over  t=50.1 TCP(563,102,262)  q=[-59.6,-0.0,73.4,45.7,38.2,-12.5,-19.8]
        #   hover t=53.1 TCP(587,85,230)   q=[-67.2,-0.0,81.3,51.1,47.4,-1.9,-11.5]
        VR_CROSS_OVER_Q = [-59.6, -0.0, 73.4, 45.7, 38.2, -12.5, -19.8]
        VR_CROSS_HOVER_Q = [-67.2, -0.0, 81.3, 51.1, 47.4, -1.9, -11.5]
        def _jmin(q7):
            pairs_ = _LIM_PLAN["v"] if _LIM_PLAN["v"] is not None else _LIM_ARMS["v"]
            ms_ = [(min(t - lo, hi - t), k + 1, t, lo, hi) for k, (t, (lo, hi)) in enumerate(zip(q7, pairs_))]
            return min(ms_)
        _chain7 = kin._chain("right_arm")
        _reach_max = sum(float(np.linalg.norm(np.array(c_[0]))) for c_ in _chain7) * 1000.0 + TCP_OFF_X
        def _reach_ratio(q7):
            T0_ = make_se3([0.0, 0.0, TORSO_Z], rot_z(np.radians(waist)))
            Tt_ = kin.fk_arm_se3("right_arm", np.radians(list(q7)), waist_q_rad=np.radians(waist), use_tcp=True)
            d_ = float(np.linalg.norm(Tt_[:3, 3] - T0_[:3, 3])) * 1000.0
            return d_, d_ / _reach_max
        gx0, gy0 = VR_DEMO["grasp_xy"]
        off_rise = (VR_DEMO["rise"]["tcp"][0] - gx0, VR_DEMO["rise"]["tcp"][1] - gy0, VR_DEMO["rise"]["tcp"][2] - VR_TZ)
        off_over = (VR_DEMO["over"]["tcp"][0] - VR_BASKET_XY[0], VR_DEMO["over"]["tcp"][1] - VR_BASKET_XY[1],
                    VR_DEMO["over"]["tcp"][2] - VR_TZ)
        off_hov = (VR_DEMO["hover"]["tcp"][0] - VR_BASKET_XY[0], VR_DEMO["hover"]["tcp"][1] - VR_BASKET_XY[1],
                   VR_DEMO["hover"]["tcp"][2] - VR_TZ)
        print("    VR 示范 → 规划偏置：上提点相对抓取位 (%+.0f, %+.0f) 离桌 %.0f；过篮点相对篮心 (%+.0f, %+.0f) 离桌 %.0f；"
              "悬停点相对篮心 (%+.0f, %+.0f) 离桌 %.0f（x 不超过盒上限 −8 = %.0f）" % (
                  off_rise[0], off_rise[1], off_rise[2], off_over[0], off_over[1], off_over[2], off_hov[0], off_hov[1], off_hov[2],
                  lim_box["x"][1] - 8.0))
        rim_all = [hmap_h(float(ctr[0]) + dx_, float(ctr[1]) + dy_) for dx_ in (-140, -70, 0, 70, 140) for dy_ in (-140, -70, 0, 70, 140)]
        rim_ok = [h_ for h_ in rim_all if h_ is not None and 60.0 <= h_ <= 200.0]   # 只认篮壁高度，篮后纸箱不算
        rim_h = float(np.median(rim_ok)) if rim_ok else 110.0
        WALL["v"] = (x_near - 25.0, x_near + 45.0, wall_y[0], wall_y[1], rim_h)
        cross_mode = float(ctr[1]) > float(lim_box["y"][1])   # 目标篮在另一条臂那一侧（规划帧 y 超盒上限）
        if cross_mode:
            # 跨侧近沿投放：不投篮心，只取盒内且靠近 VR 可达甜点 (585, 90) 的落点。
            valid_sorted = sorted(valid, key=lambda oi: math.hypot(float(cands[oi][0]) - 585.0, float(cands[oi][1]) - 90.0))
            drops = [cands[oi] for oi in valid_sorted[:6]]
            print("    [cross] 跨侧近沿投放：篮心 y=%.0f 超出盒上限 %.0f；用近沿落点 %s" % (
                ctr[1], lim_box["y"][1], ", ".join("(%.0f,%.0f)" % (p[0], p[1]) for p in drops)))
        else:
            drops = [ctr] + [cands[oi] for oi in valid[:8] if float(np.linalg.norm(cands[oi] - ctr)) > 15.0]
        place_chain = [["short->rise", "rise"], ["rise->over", "transit_high"], ["over->hover", "hover"]]
        # 上提点候选阶梯：VR 主选贴着篮子近沿时，手/指尖可能从篮沿墙里穿过（2026-12-04 12:14 现场实测
        # 抓取位 y=-152、上提点 (394,-224) 与红篮近沿墙 x[405,475] 相交，净空 -32 mm）。
        # 主选不行就换方向（反向绕开篮子 / 更靠机器人侧）或抬高，逐个过路径检查。
        if cross_mode:
            # VR 跨侧实录：在抓取位附近先高位提到 ~295，再横移；不要把手臂先带到身体侧。
            rise_cands = [(30.0, -15.0, 295.0, "VR 跨侧（高位横移）"),
                          (30.0, -15.0, 269.0, "VR 跨侧（低一点）"),
                          (0.0, -15.0, 295.0, "近身位抬高"),
                          (-20.0, -15.0, 295.0, "稍靠身体侧"),
                          (30.0, -60.0, 295.0, "更外再抬高"),
                          (30.0, 20.0, 295.0, "更靠中心")]
        else:
            rise_cands = [(off_rise[0], off_rise[1], off_rise[2], "VR 示范（朝篮子）"),
                          (-40.0, off_rise[1], off_rise[2], "左移40 绕开篮沿"),
                          (-60.0, off_rise[1], off_rise[2], "左移60 绕开篮沿"),
                          (-40.0, -100.0, off_rise[2], "左移40+后移"),
                          (off_rise[0], -off_rise[1], off_rise[2], "反向绕开篮子"),
                          (off_rise[0], 96.0, off_rise[2], "更靠机器人侧"),
                          (off_rise[0], off_rise[1], off_rise[2] + 40.0, "朝篮子+抬高40"),
                          (off_rise[0], -off_rise[1], off_rise[2] + 40.0, "反向+抬高40")]
        place_ok = False
        for cx, cy in drops:
            q_rise, rise_desc = None, None
            for rdx, rdy, rdz, rdesc in rise_cands:
                rx_, ry_ = gx + rdx, gy + rdy
                p_rise = [rx_, ry_, tz_at(rx_, ry_) + rdz] + VR_DEMO["rise"]["rpy"]
                print("        上提候选：%s [%.0f, %.0f] 离桌 %.0f" % (rdesc, rx_, ry_, rdz))
                q_rise, _, n_try = choose("short->rise", p_rise, VR_DEMO["rise"]["q"], q_lift_short, holding=True,
                                          exclude_bottle=excl_hold)
                if q_rise is None and cross_mode:
                    q_rise, _, n_try2 = choose("short->rise", p_rise, VR_DEMO["rise"]["q"], q_lift_short, holding=True,
                                               exclude_bottle=excl_hold, pos_only=True)
                    n_try = max(n_try, n_try2)
                if q_rise is not None:
                    rise_desc = (rdesc, rx_, ry_, rdz)
                    break
                print("          → 失败（%d 个 IK 候选）" % n_try)
            if q_rise is None:
                print("        倾斜上提点所有候选都不可达/不安全，换落点")
                continue
            print("        上提点 [%.0f, %.0f] 离桌 %.0f（%s）" % (rise_desc[1], rise_desc[2], rise_desc[3], rise_desc[0]))
            if cross_mode:
                # VR 跨侧：over = 落点 + (-25, +17)，离桌 262；hover 就在落点，离桌 240（不再减 11mm）
                ox_, oy_ = float(cx) - 25.0, float(cy) + 17.0
                p_over = [ox_, oy_, tz_at(ox_, oy_) + 262.0] + VR_DEMO["over"]["rpy"]
                hx_, hy_ = float(cx), float(cy)
                p_hov = [hx_, hy_, tz_at(hx_, hy_) + 240.0] + VR_DEMO["hover"]["rpy"]
            else:
                ox_, oy_ = float(cx) + off_over[0], float(cy) + off_over[1]          # 高度按"该点自己的桌面"取（桌面倾斜 3°）
                p_over = [ox_, oy_, tz_at(ox_, oy_) + off_over[2]] + VR_DEMO["over"]["rpy"]
                hx_, hy_ = min(float(cx) + off_hov[0], lim_box["x"][1] - 8.0), float(cy) + off_hov[1]
                p_hov = [hx_, hy_, tz_at(hx_, hy_) + off_hov[2]] + VR_DEMO["hover"]["rpy"]
            if cross_mode:
                q_hi = None
                for _sd, _po in ((VR_CROSS_OVER_Q, True), (VR_CROSS_OVER_Q, False),
                                 (VR_DEMO["over"]["q"], True), (VR_DEMO["over"]["q"], False)):
                    q_hi, _, _ = choose("rise->over", p_over, _sd, q_rise, holding=True,
                                        exclude_bottle=excl_hold, pos_only=_po)
                    if q_hi is not None:
                        break
            else:
                q_hi, _, _ = choose("rise->over", p_over, VR_DEMO["over"]["q"], q_rise, holding=True, exclude_bottle=excl_hold)
            if q_hi is None:
                print("        过篮点 [%.0f, %.0f] 不可达/不安全，换落点" % (p_over[0], p_over[1]))
                continue
            if cross_mode:
                q_rel = None
                for _sd, _po in ((VR_CROSS_HOVER_Q, True), (VR_CROSS_HOVER_Q, False),
                                 (VR_DEMO["hover"]["q"], True), (VR_DEMO["hover"]["q"], False)):
                    q_rel, _, _ = choose("over->hover", p_hov, _sd, q_hi, holding=True,
                                         exclude_bottle=excl_hold, pos_only=_po)
                    if q_rel is not None:
                        break
            else:
                q_rel, _, _ = choose("over->hover", p_hov, VR_DEMO["hover"]["q"], q_hi, holding=True, exclude_bottle=excl_hold)
            if q_rel is None:
                print("        悬停点 [%.0f, %.0f] 不可达/不安全，换落点" % (p_hov[0], p_hov[1]))
                continue
            f_r, f_o, f_h = fk_tcp(q_rise), fk_tcp(q_hi), fk_tcp(q_rel)
            up_r, up_o, up_h = upright_deg(q_rise), upright_deg(q_hi), upright_deg(q_rel)
            z_drop = tz_at(cx, cy)
            print("        落点 [%.0f, %.0f]（篮沿高 %.0f）" % (cx, cy, rim_h))
            for nm_, f_, up_, q_ in (("rise", f_r, up_r, q_rise), ("over", f_o, up_o, q_hi), ("hover", f_h, up_h, q_rel)):
                print("        %-5s TCP=[%.0f, %.0f, %.0f] 离桌 %.0f  手倾斜 %.0f°  肘 %.1f°  q=%s" % (
                    nm_, f_[0], f_[1], f_[2], f_[2] - tz_at(f_[0], f_[1]), up_, q_[3], [round(v, 1) for v in q_]))
            print("        hover 处：瓶底相对篮沿 %+.0f，手最低点相对篮沿 %+.0f（瓶倾斜 %.0f°，松手后落入篮）" % (
                f_h[2] - z_drop - BOTTLE_BELOW * math.cos(math.radians(up_h)) - rim_h, f_h[2] - z_drop - HAND_DROP_MM - rim_h, up_h))
            _r_r, _r_o, _r_h = _reach_ratio(q_rise), _reach_ratio(q_hi), _reach_ratio(q_rel)
            _j_r, _j_o, _j_h = _jmin(q_rise), _jmin(q_hi), _jmin(q_rel)
            print("        关节限位余量 rise %.1f°(j%d) / over %.1f°(j%d) / hover %.1f°(j%d)；臂展比 rise %.2f / over %.2f / hover %.2f（肩→TCP %.0f/%.0f/%.0f mm）" % (
                _j_r[0], _j_r[1], _j_o[0], _j_o[1], _j_h[0], _j_h[1],
                _r_r[1], _r_o[1], _r_h[1], _r_r[0], _r_o[0], _r_h[0]))
            bottom_clear = f_h[2] - z_drop - BOTTLE_BELOW * math.cos(math.radians(up_h)) - rim_h
            if bottom_clear < 30.0:
                print("        瓶底高出篮沿 %.0f < 30，换落点" % bottom_clear)
                continue
            rise_segs = add_path("short->rise", q_lift_short, q_rise, True, exclude_bottle=excl_hold)
            over_segs = add_path("rise->over", q_rise, q_hi, True, exclude_bottle=excl_hold)
            hover_segs = add_path("over->hover", q_hi, q_rel, True, exclude_bottle=excl_hold)
            # 松手后的回程（空手包络）：篮上升回高位 → 抓取来路的 transit → [准备位 | lift_vert → 初始]。
            # 2026-12-05：--park ready（默认）时回程只走到本次的 transit 点（手臂在身前、手在肩下、
            # 离躯干 ~100 mm），连续多轮下一轮从这里起步——不必再回下垂位，单轮省 ~9 s 回程 + ~8 s 再出发。
            # --park hang 保留旧行为（回到规划时的当前姿态），给"任务结束要收臂"的场合用。
            park_exempt = not in_box_q(q_lift)
            park_mode = str(args.park)
            back = None
            if park_mode == "ready":
                if seg_check("hover->retreat", q_rel, q_hi, n=60, exclude_bottle=excl_hold)[0] \
                        and seg_check("retreat->transit", q_hi, q_transit, n=60, exempt_box=park_exempt,
                                      exclude_bottle=excl_hold)[0]:
                    back = add_path("hover->retreat", q_rel, q_hi, False)
                    back += add_path("retreat->transit", q_hi, q_transit, False, exempt_box=park_exempt,
                                     exclude_bottle=excl_hold)
                else:
                    print("        [WARN] 回程到准备位不通，退回 --park hang 路线")
            if back is None:
                park_mode = "hang"
                for route in ((("retreat->transit", q_transit), ("transit->lift_vert", q_lift)), (("retreat->lift_vert", q_lift),)):
                    prev_, ok_all = q_hi, True
                    for nm_, qq_ in route:
                        # 目标瓶已被拿走；回程空手经过抓取位时排除它的点云“幽灵”（跨侧回程会从瓶位正上方经过）
                        if not seg_check(nm_, prev_, qq_, n=60, exempt_box=(park_exempt and nm_.endswith("lift_vert")),
                                         exclude_bottle=excl_hold)[0]:
                            ok_all = False
                            break
                        prev_ = qq_
                    if ok_all and seg_check("lift_vert->home", prev_, q_home, n=60, exempt_box=True,
                                            exclude_bottle=excl_hold)[0]:
                        back = add_path("hover->retreat", q_rel, q_hi, False)
                        prev_ = q_hi
                        for nm_, qq_ in route:
                            back += add_path(nm_, prev_, qq_, False, exempt_box=(park_exempt and nm_.endswith("lift_vert")),
                                             exclude_bottle=excl_hold)
                            prev_ = qq_
                        back += add_path("lift_vert->home", prev_, q_home, False, exempt_box=True,
                                         exclude_bottle=excl_hold)
                        break
            if back is None:
                print("        回程路径检查未通过，换落点")
                segments = [s_ for s_ in segments if not s_["name"].startswith(("short->rise", "rise->over", "over->hover"))]
                continue
            waypoints.update({"rise": q_rise, "transit_high": q_hi, "hover": q_rel, "drop_xy": [float(cx), float(cy)], "rim_h": rim_h,
                              "release_h": f_h[2] - z_drop, "carry_h": f_o[2] - z_drop, "style": "vr_demo",
                              "park_mode": park_mode, "park_q": (q_transit if park_mode == "ready" else q_home)})
            print("        回程停位：%s（%s）" % ("准备位 / transit 点" if park_mode == "ready" else "规划时的当前姿态",
                                              "连续多轮可直接从这里起步" if park_mode == "ready" else "旧行为"))
            wp_tcp["rise"], wp_tcp["transit_high"], wp_tcp["hover"] = fk6(q_rise), fk6(q_hi), fk6(q_rel)
            phases += [{"name": "place", "segments": rise_segs + over_segs + hover_segs},
                       {"name": "release", "hand": "release_sequence"},
                       {"name": "retreat", "segments": back}]
            place_ok = True
            break
        ELBOW["v"], UPRIGHT["wp"], UPRIGHT["path"] = ELBOW_OK, UPRIGHT_MAX_DEG, UPRIGHT_PATH_DEG
        WALL["v"] = None
        if not place_ok:
            print("    [BLOCK] 没有可达且路径安全的投放落点")
            return 3

    # =================== 7.5 悬停点外移（只改 approach，不动 grasp/place 分支） ===================
    # 2026-12-04 20:05/20:16：side_offset=100 时 pre_approach 距真实瓶轴只有 ~62 mm，
    # 拇指投影在下降时压瓶盖。这里保留原 pre_approach/grasp 关节解不变，
    # 在它前面插入一个更远的 pre_hover：先在高位横移到 145，再竖直下降，
    # 最后在 zt 高度横移回原 pre_approach，再执行原 100 mm 侧入。
    if args.hover_offset > args.side_offset + 1.0 and pre_segs:
        old_pre = [x for x in segments if x["name"] in pre_segs]
        if old_pre:
            q_start = list(old_pre[0]["q0_deg"])
            q_pre_keep = list(old_pre[-1]["q1_deg"])
            zh = max(tz_at(gx, gy) + zt_ + 60.0, min(transit_tcp_z, tz_at(hover_x, hover_y) + 250.0))
            # 高位 pre_hover 就取"transit 的实际高度"：先在瓶外 145 mm 处横移过去（同高，关节变化最小），
            # 再竖直下降——不要为了横向 45 mm 先把手臂抬到 +250（近身高位水平手常常无解，IK 会甩出
            # 30°+ 的腕转，白花十几秒）。下降途中允许小幅倾斜；到 pre_approach 前由
            # pre_hover_low->pre_approach 段摆平（该段强制端点水平）。
            q_hh = None
            for zh_try in (zh, zh - 40.0, zh - 80.0):
                q_hh, _ck1, _n1 = choose("transit->pre_hover",
                                         [hover_x, hover_y, zh_try, 0, 0, PSI], q_start, q_start,
                                         exclude_bottle=excl)
                if q_hh is None:
                    q_hh, _ck1, _n1 = choose("transit->pre_hover",
                                             [hover_x, hover_y, zh_try, 0, 0, PSI], q_start, q_start,
                                             pos_only=True, hand_check=True, exclude_bottle=excl)
                if q_hh is None:
                    q_hh, _ck1, _n1 = choose("transit->pre_hover",
                                             [hover_x, hover_y, zh_try, 0, 0, PSI], q_start, q_start,
                                             pos_only=True, exclude_bottle=excl)
                if q_hh is not None:
                    break
            q_hl = None
            if q_hh is not None:
                q_hl, _ck2, _n2 = choose("pre_hover->pre_hover_low",
                                         [hover_x, hover_y, tz_at(hover_x, hover_y) + zt_, 0, 0, PSI],
                                         q_hh, q_hh, exclude_bottle=excl)
                if q_hl is None:
                    q_hl, _ck2, _n2 = choose("pre_hover->pre_hover_low",
                                             [hover_x, hover_y, tz_at(hover_x, hover_y) + zt_, 0, 0, PSI],
                                             q_hh, q_hh, pos_only=True, hand_check=True, exclude_bottle=excl)
                if q_hl is None:
                    q_hl, _ck2, _n2 = choose("pre_hover->pre_hover_low",
                                             [hover_x, hover_y, tz_at(hover_x, hover_y) + zt_, 0, 0, PSI],
                                             q_hh, q_hh, pos_only=True, exclude_bottle=excl)
            ok_detour = False
            _ck3 = None
            if q_hl is not None:
                ok_detour, _ck3 = seg_check("pre_hover_low->pre_approach", q_hl, q_pre_keep,
                                            exclude_bottle=excl)
            if DEBUG:
                print("        [hover-dbg] q_hh=%s q_hl=%s detour=%s ck3=%s" % (
                    None if q_hh is None else "ok", None if q_hl is None else "ok", ok_detour,
                    None if _ck3 is None else _ck3.get("summary")))
            if ok_detour:
                # 删除原 transit->pre_approach，换成 高位横移→竖直下降→低位横移回原 pre
                segments[:] = [x for x in segments if x["name"] not in pre_segs]
                n1 = add_path("transit->pre_hover", q_start, q_hh, False, exclude_bottle=excl)
                n2 = add_path("pre_hover->pre_hover_low", q_hh, q_hl, False, exclude_bottle=excl)
                n3 = add_path("pre_hover_low->pre_approach", q_hl, q_pre_keep, False, exclude_bottle=excl)
                new_pre = n1 + n2 + n3
                for ph in phases:
                    if ph.get("name") == "approach":
                        ph["segments"] = [x for x in ph["segments"] if x not in pre_segs] + new_pre
                pre_segs = new_pre
                print("    [hover] 已插入 pre_hover（离抓取点 %.0f）：%s → %s → %s" %
                      (args.hover_offset, "→".join(n1), "→".join(n2), "→".join(n3)))
            else:
                print("    [WARN] pre_hover 插入失败，保留原 pre_approach（侧入点仅 %.0f mm）" % args.side_offset)

    # =================== 8. 高分辨率复查 + 汇总 ===================
    print()
    print("[7] 全段复查（每段 60 点）")
    for s in segments:
        WALL["v"] = tuple(s["wall"]) if s.get("wall") else None
        UPRIGHT["path"] = float(s.get("upright_path", UPRIGHT_PATH_DEG))
        ok_, ck_ = seg_check(s["name"], s["q0_deg"], s["q1_deg"], n=60, exempt_box=s["exempt_box"], holding=s["holding"],
                             exclude_bottle=(tuple(s["excl"]) if s.get("excl") else None))
        s["check"] = ck_
        if not ok_:
            all_ok = False
    WALL["v"], UPRIGHT["path"] = None, UPRIGHT_PATH_DEG
    total = sum(s["dur_s"] for s in segments)
    print("\n[8] 段清单（共 %d 段，臂运动合计 %.0fs，不含手部动作与关卡）" % (len(segments), total))
    for s in segments:
        print("    %s %-22s %-7s dmax=%5.1f° dur=%5.1fs  q1=%s" % (
            "瓶" if s["holding"] else " ", s["name"], s.get("motion_class", "fine"), s["dmax_deg"], s["dur_s"],
            [round(v, 1) for v in s["q1_deg"]]))
    plan = {"plan": os.path.basename(args.out), "kind": "task", "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "source": "plan_task.py（基于 plan_trial.py 21:53 版 + 抓取调研 pinch 几何）", "ok": bool(all_ok),
            "offline": bool(args.offline), "capture_dir": (None if not args.capture_dir else os.path.abspath(args.capture_dir)),
            "units": "关节角 deg（保持器内部转弧度）；位置 mm（基座系）；时长 s",
            "geometry": {"zt": zt_, "x_w": xw_, "y_w": yw_, "tcp_off": [TCP_OFF_X, TCP_OFF_Y, 0.0],
                         "side_offset": args.side_offset, "hover_offset": args.hover_offset,
                         "lift_short": args.lift_short, "transit_dz": args.transit_dz, "release_clear": args.release_clear,
                         "lift_side": float(args.lift_side), "lift_skip_clear": float(args.lift_skip_clear),
                         "park": str(waypoints.get("park_mode") or args.park), "high_start": bool(high_start),
                         "bottle": {"r": BOTTLE_R, "below": BOTTLE_BELOW, "above": BOTTLE_above},
                         "speed_deg_s": SPEED, "transit_speed_deg_s": TRANSIT_SPEED,
                         "carry_speed_deg_s": float(CARRY["speed"]),
                         "speed_policy": {"fine_names": list(FINE_NAMES), "transit_prefixes": list(TRANSIT_PREFIXES),
                                          "carry_prefixes": list(CARRY["prefixes"]),
                                          "carry_speed_deg_s": float(CARRY["speed"])},
                         "approach_yaw_deg": PSI,
                         "grasp_offset": (off or [0.0, 0.0, 0.0]),          # 真实世界基座系（该臂自己的方向）
                         "grasp_offset_plan": (off_plan or [0.0, 0.0, 0.0]),  # 规划帧（左臂 y 已镜像）
                         "grasp_offset_src": off_src,
                         "pre_hover_xy": [hover_x, hover_y], "pre_approach_xy": [pre_x, pre_y], "approach_dir": [ux, uy],
                         "grasp_check": {"X_w": Xw_r, "Y_w": Yw_r, "zt": zt_r}},
            "hand": {"preshape": [140.0, 140.0, 140.0, 140.0, 53.6, 90.0], "profile": "pinch",
                     "finger_q": 75.0, "thumb_rot": 90.0, "thumb_press": 38.0},
            "state": {"waist_deg": waist, "head_deg": head, "hips_height_mm": pose.get("hips_height_mm"),
                      "right_arm_deg": q_now, "left_arm_deg": left},
            "target": {"cls": tgt["cls"], "conf": float(tgt["conf"]), "axis_xy": [bx, by], "radius_mm": r_bot,
                       "grasp_tcp": [gx, gy, tz_at(gx, gy) + zt_]},
            "table": {"normal": [float(v) for v in n_pl], "d": d_pl, "tilt_deg": tilt, "z_at_bottle": tz_at(bx, by)},
            "waypoints_deg": waypoints, "waypoint_tcp": wp_tcp, "phases": phases, "segments": segments,
            "place_chain": place_chain}
    if MIRROR:
        # ---- 输出镜像回真实左臂世界：q→S∘q，位姿 (x,y,z,rx,ry,rz)→(x,−y,z,−rx,ry,−rz)，所有 y 坐标取反 ----
        for s in plan["segments"]:
            s["group"] = "left_arm"
            s["q0_deg"], s["q1_deg"] = mq_(s["q0_deg"]), mq_(s["q1_deg"])
            s["tcp0"], s["tcp1"] = mpose_(s["tcp0"]), mpose_(s["tcp1"])
            if s.get("excl"):
                s["excl"] = [float(s["excl"][0]), -float(s["excl"][1]), float(s["excl"][2])]
            if s.get("wall"):
                w = s["wall"]
                s["wall"] = [float(w[0]), float(w[1]), -float(w[3]), -float(w[2]), float(w[4])]
        for k, p in list((plan.get("waypoint_tcp") or {}).items()):
            plan["waypoint_tcp"][k] = mpose_(p)
        wps = plan.get("waypoints_deg") or {}
        for k, v in list(wps.items()):
            if isinstance(v, (list, tuple)) and len(v) == 7:
                wps[k] = mq_(v)
        if wps.get("drop_xy"):
            wps["drop_xy"] = [float(wps["drop_xy"][0]), -float(wps["drop_xy"][1])]
        g = plan["geometry"]
        g["approach_yaw_deg"] = -float(g["approach_yaw_deg"])
        g["pre_approach_xy"] = [float(g["pre_approach_xy"][0]), -float(g["pre_approach_xy"][1])]
        g["pre_hover_xy"] = [float(g["pre_hover_xy"][0]), -float(g["pre_hover_xy"][1])]
        g["approach_dir"] = [float(g["approach_dir"][0]), -float(g["approach_dir"][1])]
        tg = plan["target"]
        tg["axis_xy"] = [float(tg["axis_xy"][0]), -float(tg["axis_xy"][1])]
        tg["grasp_tcp"] = [float(tg["grasp_tcp"][0]), -float(tg["grasp_tcp"][1]), float(tg["grasp_tcp"][2])]
        n_ = plan["table"]["normal"]
        plan["table"]["normal"] = [float(n_[0]), -float(n_[1]), float(n_[2])]
        st = plan["state"]
        st["left_arm_deg"], st["right_arm_deg"] = mq_(st["right_arm_deg"]), mq_(st["left_arm_deg"])
        st["waist_deg"] = -float(st["waist_deg"])
        st["head_deg"] = [-float(st["head_deg"][0]), float(st["head_deg"][1])]
        dxy = wps.get("drop_xy") or [float("nan"), float("nan")]
        print("\n    已镜像回左臂世界：目标轴心 [%.1f, %.1f]  松手落点 [%.1f, %.1f]  腰 %.2f°"
              % (tg["axis_xy"][0], tg["axis_xy"][1], dxy[0], dxy[1], st["waist_deg"]))
    plan["arm"] = args.arm
    json.dump(plan, open(os.path.join(args.out, "task_plan.json"), "w"), indent=2, ensure_ascii=False)
    try:
        img = color.copy()
        for o in objs:
            b = o.get("bbox")
            if b:
                col = (0, 255, 0) if (o is tgt or (not args.pick_only and o.get("cls") == rules.get(tgt["cls"]))) else (200, 200, 200)
                cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), col, 2)
        cv2.imwrite(os.path.join(args.out, "annotated.png"), img)
    except Exception as e:
        print("[WARN] 标注图失败 %s" % e)
    print("\n    已保存 %s/task_plan.json  ok=%s" % (args.out, all_ok))
    print("=" * 86)
    return 0 if all_ok else 3


if __name__ == "__main__":
    sys.exit(main())
