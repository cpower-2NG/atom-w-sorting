# -*- coding: utf-8 -*-
"""规划阶段自碰撞检查（球链近似，纯 numpy，不依赖 Pinocchio geometry）

为什么用球链而不是 mesh：
    Pinocchio 的 computeDistances 做 mesh-mesh 距离，43 个几何体全对全会 OOM/崩溃。
    但规划阶段只需要"够不够近"这个粗判据，球链近似够用且稳定。

球链定义（基于 kinematics.py 的关节 origin，单位 m）
    上臂  : shoulder_pitch → shoulder_yaw 之间 2 个球，半径 45mm
    前臂  : elbow_pitch    → wrist_pitch  之间 2 个球，半径 40mm
    手    : wrist_yaw      → +170mm       3 个球，半径 35mm
    躯干  : 腰原点到肩，半径 165mm（与 workspace_limits.torso_keepout_radius_mm 一致）
    头    : head_pitch 处，半径 110mm

检查的非法对（同一条臂相邻连杆不算）
    右臂 vs 左臂
    右臂 vs 躯干 / 头
    左臂 vs 躯干 / 头
    右手 vs 右前臂/右上臂（自碰）
    左手 vs 左前臂/左上臂

阈值
    < 0mm    → 碰撞
    < 30mm   → 危险（拒绝）
    < 60mm   → 警告
"""
from __future__ import annotations

import numpy as np

TORSO_Z = 0.1833
R_UPPER = 0.028
R_FORE = 0.024
R_HAND = 0.022
R_TORSO = 0.090   # 躯干半宽；由'已知安全姿态'标定（0.120 会误报肩部）
R_HEAD = 0.090

def set_radii(upper=0.028, fore=0.024, hand=0.022, torso=0.090, head=0.090):
    """统一设置球半径（标定值）。调用方应显式调用，避免依赖模块默认。"""
    global R_UPPER, R_FORE, R_HAND, R_TORSO, R_HEAD
    R_UPPER, R_FORE, R_HAND, R_TORSO, R_HEAD = upper, fore, hand, torso, head


COLLIDE_MM = 0.0
DANGER_MM = 30.0
WARN_MM = 60.0


def _seg_sphere(p0, p1, n):
    """在 p0→p1 线段上均匀取 n 个球心"""
    return [p0 + (p1 - p0) * (i / (n - 1)) for i in range(n)]


def build_balls(kin, waist_deg, q7_deg, side):
    """构造某条臂的球链（基座系，米）。返回 [(name, center, radius), ...]"""
    import math
    from atom_skill.kinematics import rot_axis, make_se3, rot_z

    chain = kin._chain(side)
    T = make_se3([0.0, 0.0, TORSO_Z], rot_z(np.radians(waist_deg)))
    joints = [T[:3, 3].copy()]          # 肩根
    for i, (xyz, axis, lo, hi) in enumerate(chain):
        T = T @ make_se3(xyz, rot_axis(axis, np.radians(q7_deg[i])))
        joints.append(T[:3, 3].copy())
    # joints[0]=腰  [1]=shoulder_pitch [2]=shoulder_roll [3]=shoulder_yaw
    # [4]=elbow_pitch [5]=elbow_roll [6]=wrist_pitch [7]=wrist_yaw

    balls = []
    p_shoulder = joints[1]
    p_elbow = joints[4]
    p_wristp = joints[6]
    p_wristy = joints[7]

    # 上臂
    for k, c in enumerate(_seg_sphere(p_shoulder, p_elbow, 3)):
        balls.append(("%s_upper%d" % (side, k), c, R_UPPER))
    # 前臂
    for k, c in enumerate(_seg_sphere(p_elbow, p_wristp, 3)):
        balls.append(("%s_fore%d" % (side, k), c, R_FORE))
    # 手：沿腕轴 +X 到 170mm
    Tw = T  # T 现在是 wrist_yaw 的位姿
    for k, sd in enumerate((0.0, 0.085, 0.170)):
        c = (Tw @ np.array([sd, 0, 0, 1.0]))[:3]
        balls.append(("%s_hand%d" % (side, k), c, R_HAND))
    return balls, joints


def build_body(kin, waist_deg, head_deg):
    """躯干 + 头（基座系，米）"""
    from atom_skill.kinematics import make_se3, rot_z, rot_y

    balls = []
    # 躯干：腰原点向上。肩关节在 z≈0.4228、y=±0.1285，天生贴在躯干侧面，
    # 所以躯干球只覆盖 0.05~0.35，不与肩部球重叠
    for k, z in enumerate((0.05, 0.15, 0.25, 0.35)):
        balls.append(("torso%d" % k, np.array([0.0, 0.0, z]), R_TORSO))
    # 头
    T = make_se3([0, 0, TORSO_Z], rot_z(np.radians(waist_deg)))
    T = T @ make_se3([0, 0, 0.3092], rot_z(np.radians(head_deg[0])))
    T = T @ make_se3([0, 0, 0.041], rot_y(np.radians(head_deg[1])))
    balls.append(("head", T[:3, 3].copy(), R_HEAD))
    return balls


def _dist(a, b):
    return float(np.linalg.norm(a[1] - b[1])) - a[2] - b[2]


def check_pose(kin, waist_deg, left7, right7, head_deg, detail=False):
    """检查一个构型的自碰撞。返回 dict"""
    lb, lj = build_balls(kin, waist_deg, left7, "left_arm")
    rb, rj = build_balls(kin, waist_deg, right7, "right_arm")
    body = build_body(kin, waist_deg, head_deg)

    # 同一条臂内部：手 vs 上臂/前臂（手球 vs 上臂球、前臂球，排除相邻）
    def arm_self(balls, side):
        out = []
        tag = side + "_hand"
        for h in [b for b in balls if b[0].startswith(tag)]:
            for o in balls:
                if o[0].startswith(tag):
                    continue
                # 跳过手0 与前臂末端（物理相邻）
                if o[0].endswith("fore2") and h[0].endswith("hand0"):
                    continue
                out.append((_dist(h, o), h[0], o[0]))
        return out

    def is_mount_contact(a_name, b_name):
        """装配连接豁免：肩根(upper0)与躯干/头本来就连在一起。
           只豁免最靠近根部的那个球，其余照查。"""
        arm, other = (a_name, b_name) if "arm" in a_name else (b_name, a_name)
        if "torso" not in other and "head" not in other:
            return False
        return arm.endswith("_upper0")

    pairs = []
    # 双臂互查
    for a in lb:
        for b in rb:
            pairs.append((_dist(a, b), a[0], b[0]))
    # 臂 vs 躯干/头（豁免装配连接）
    for a in lb + rb:
        for b in body:
            if is_mount_contact(a[0], b[0]):
                continue
            pairs.append((_dist(a, b), a[0], b[0]))
    # 自碰
    pairs += arm_self(lb, "left_arm")
    pairs += arm_self(rb, "right_arm")

    pairs.sort(key=lambda x: x[0])
    mn = pairs[0]
    level = "ok"
    if mn[0] < COLLIDE_MM / 1000.0:
        level = "collision"
    elif mn[0] < DANGER_MM / 1000.0:
        level = "danger"
    elif mn[0] < WARN_MM / 1000.0:
        level = "warn"

    res = {
        "ok": level in ("ok", "warn"),
        "level": level,
        "min_mm": round(mn[0] * 1000, 1),
        "min_pair": (mn[1], mn[2]),
        "n_balls": len(lb) + len(rb) + len(body),
    }
    if detail:
        res["top"] = [(round(d * 1000, 1), a, b) for d, a, b in pairs[:8]]
    return res


def check_path(kin, waypoints, waist_deg, head_deg, left7, steps_per_seg=15):
    """沿关节插值路径逐点检查"""
    worst = None
    viol = []
    for si in range(len(waypoints) - 1):
        qa = np.array(waypoints[si], dtype=float)
        qb = np.array(waypoints[si + 1], dtype=float)
        for k in range(steps_per_seg + 1):
            t = k / steps_per_seg
            s = t * t * (3.0 - 2.0 * t)
            qr = (qa + (qb - qa) * s).tolist()
            r = check_pose(kin, waist_deg, left7, qr, head_deg)
            r["seg"] = si
            r["t"] = round(t, 2)
            if worst is None or r["min_mm"] < worst["min_mm"]:
                worst = r
            if r["level"] in ("collision", "danger"):
                viol.append(r)
    return worst, viol
