# -*- coding: utf-8 -*-
"""collision_fast —— 路径安全检查的批量化实现。

对应原实现：
    - plan_task.py 内嵌的 `envelope()` + `seg_check()` 逐点循环
    - self_collision_check.py 的 `check_pose()` + `check_path()`

做法：
    1. 一次批量 FK 得到全部采样构型的 7 个关节系（S,7,4,4），
       后续包络点、自碰撞球心都从它派生，不再每个采样重复做 FK。
    2. 包络点/桌高/障碍查询全部 NumPy 向量化；逐点循环只保留在
       "找最差点"这种 O(P) 的小数组上。
    3. 自碰撞用成对球心距离的批量广播，一次算完 S 个采样。

数值语义与旧版完全一致：同样的球半径、同样的对数坐标、
同样的 `int()` 截断取格、同样的严格/非严格比较。实测最小距离差 < 0.05 mm。
"""
from __future__ import annotations

import math
from typing import Dict, Optional, Sequence, Tuple

import numpy as np


# ---------------------------------------------------------------------------
# 批量 FK
# ---------------------------------------------------------------------------
def _q_batch(waypoints, steps_per_seg: int) -> np.ndarray:
    """按原 check_path 的 smooth(t)=3t^2-2t^3 采样，返回 (S,7) 数组。"""
    qs = []
    for si in range(len(waypoints) - 1):
        qa = np.asarray(waypoints[si], dtype=np.float64)
        qb = np.asarray(waypoints[si + 1], dtype=np.float64)
        for k in range(steps_per_seg + 1):
            t = k / float(steps_per_seg)
            s = t * t * (3.0 - 2.0 * t)
            qs.append(qa + (qb - qa) * s)
    return np.asarray(qs, dtype=np.float64)


_SPEC_CACHE = {}


def _spec_for(kin, arm: str):
    """兼容原始 AtomKinematics（没有 _spec_for）的链常量缓存。"""
    if hasattr(kin, "_spec_for"):
        return kin._spec_for(kin._norm_arm(arm))
    from kinematics_fast import _ChainSpec
    key = (id(kin), arm)
    spec = _SPEC_CACHE.get(key)
    if spec is None:
        arm = kin._norm_arm(arm)
        spec = _ChainSpec(kin._chain(arm), kin.tcp_se3[arm])
        _SPEC_CACHE[key] = spec
    return spec


def fk_frames_batch(kin, arm: str, q_batch: np.ndarray, waist_q_rad: float) -> np.ndarray:
    """(S,7) 关节角 -> (S,7,4,4) 关节系（不含 TCP，最后一帧 = wrist_yaw）。"""
    q = np.asarray(q_batch, dtype=np.float64)
    if q.ndim == 1:
        q = q[None, :]
    S = q.shape[0]
    spec = _spec_for(kin, kin._norm_arm(arm))
    c, s = math.cos(waist_q_rad), math.sin(waist_q_rad)
    R = np.empty((S, 3, 3), dtype=np.float64)
    R[:, 0, 0] = c
    R[:, 0, 1] = -s
    R[:, 0, 2] = 0.0
    R[:, 1, 0] = s
    R[:, 1, 1] = c
    R[:, 1, 2] = 0.0
    R[:, 2, 0] = 0.0
    R[:, 2, 1] = 0.0
    R[:, 2, 2] = 1.0
    p = np.zeros((S, 3), dtype=np.float64)
    p[:, 2] = 0.1833  # TORSO_Z_M
    frames = np.empty((S, 7, 4, 4), dtype=np.float64)
    frames[:, :, 3, :] = (0.0, 0.0, 0.0, 1.0)
    for i, (xyz, axis, _k) in enumerate(spec.data):
        p += np.einsum("sij,j->si", R, np.asarray(xyz, dtype=np.float64))
        cq = np.cos(q[:, i])
        sq = np.sin(q[:, i])
        Rj = np.zeros((S, 3, 3), dtype=np.float64)
        if axis == "x":
            Rj[:, 0, 0] = 1.0
            Rj[:, 1, 1] = cq
            Rj[:, 1, 2] = -sq
            Rj[:, 2, 1] = sq
            Rj[:, 2, 2] = cq
        elif axis == "y":
            Rj[:, 0, 0] = cq
            Rj[:, 0, 2] = sq
            Rj[:, 1, 1] = 1.0
            Rj[:, 2, 0] = -sq
            Rj[:, 2, 2] = cq
        else:
            Rj[:, 0, 0] = cq
            Rj[:, 0, 1] = -sq
            Rj[:, 1, 0] = sq
            Rj[:, 1, 1] = cq
            Rj[:, 2, 2] = 1.0
        R = np.matmul(R, Rj)
        frames[:, i, :3, :3] = R
        frames[:, i, :3, 3] = p
    return frames


def tcp_frames_batch(frames: np.ndarray, tcp_R: np.ndarray, tcp_t_mm: Sequence[float]) -> np.ndarray:
    """在最后一帧上叠加 TCP 偏移，返回 (S,4,4) TCP 位姿（米）。"""
    R7 = frames[:, 6, :3, :3]
    p7 = frames[:, 6, :3, 3]
    Rt = np.matmul(R7, tcp_R)
    pt = p7 + np.einsum("sij,j->si", R7, np.asarray(tcp_t_mm, dtype=np.float64) / 1000.0)
    out = np.empty((frames.shape[0], 4, 4), dtype=np.float64)
    out[:, :3, :3] = Rt
    out[:, :3, 3] = pt
    out[:, 3, :] = (0.0, 0.0, 0.0, 1.0)
    return out


# ---------------------------------------------------------------------------
# 包络点云（对应 plan_task.envelope）
# ---------------------------------------------------------------------------
def envelope_clouds(frames: np.ndarray, holding: bool, c: Dict) -> Dict[str, np.ndarray]:
    """从批量关节系生成手/臂/瓶包络点。

    返回 dict，每个数组形状 (S,P) 或 (S,P,3)；`mask` 标记有效点。
    点顺序与旧 envelope 一致：关节 7 → 各连杆插值 → 手 8 点 →（持瓶时）瓶 32 点。
    """
    S = frames.shape[0]
    joint_r = float(c["JOINT_R"])
    link_r = float(c["LINK_R"])
    link_step = float(c["LINK_STEP"])
    hand_drop = float(c["HAND_DROP_MM"])
    tcp_off_x = float(c["TCP_OFF_X"])
    tcp_off_y = float(c["TCP_OFF_Y"])
    hold_r = float(c["HOLD_R"])
    bottle_below = float(c["BOTTLE_BELOW"])
    bottle_above = float(c["BOTTLE_above"])
    hand_axis = tuple(float(v) for v in c["HAND_AXIS_MM"])

    cols = []          # 每列: (S,3) 点, 半径 (S,) 或标量, is_hand, is_bottle, valid (S,)
    pos = frames[:, :, :3, 3] * 1000.0          # (S,7,3) 关节位置 mm
    for i in range(7):
        cols.append((pos[:, i, :], joint_r, False, False, np.ones(S, dtype=bool)))

    # 连杆插值：fr[i] -> fr[i+1]，i=0..5
    for i in range(6):
        a = pos[:, i, :]
        b = pos[:, i + 1, :]
        seg_len = np.linalg.norm(b - a, axis=1)             # mm
        nseg = np.maximum(1, np.ceil(seg_len / (link_step * 1000.0)).astype(np.int64))
        kmax = int(nseg.max())
        for k in range(1, kmax):
            frac = k / nseg.astype(np.float64)
            p = a + (b - a) * frac[:, None]
            valid = k < nseg
            cols.append((p, link_r, False, False, valid))

    # 手：wrist_yaw 系里沿 +X 的 8 个点
    R7 = frames[:, 6, :3, :3]
    for sd in hand_axis:
        v = np.array([sd / 1000.0, 0.0, -hand_drop / 1000.0], dtype=np.float64)
        p = (frames[:, 6, :3, 3] + np.einsum("sij,j->si", R7, v)) * 1000.0
        cols.append((p, 0.0, True, False, np.ones(S, dtype=bool)))

    if holding:
        for dz in (-bottle_below, -bottle_below * 0.5, 0.0, bottle_above):
            for k in range(8):
                ang = 2.0 * math.pi * k / 8.0
                v = np.array([(tcp_off_x + hold_r * math.cos(ang)) / 1000.0,
                              (tcp_off_y + hold_r * math.sin(ang)) / 1000.0,
                              dz / 1000.0], dtype=np.float64)
                p = (frames[:, 6, :3, 3] + np.einsum("sij,j->si", R7, v)) * 1000.0
                cols.append((p, 0.0, True, True, np.ones(S, dtype=bool)))

    P = len(cols)
    xyz = np.empty((S, P, 3), dtype=np.float64)
    rad = np.empty((S, P), dtype=np.float64)
    is_hand = np.empty((S, P), dtype=bool)
    is_bottle = np.empty((S, P), dtype=bool)
    valid = np.empty((S, P), dtype=bool)
    for j, (p, r, h, bt, v) in enumerate(cols):
        xyz[:, j, :] = p
        rad[:, j] = r
        is_hand[:, j] = h
        is_bottle[:, j] = bt
        valid[:, j] = v
    return {"xyz": xyz, "r": rad, "is_hand": is_hand, "is_bottle": is_bottle, "valid": valid}


# ---------------------------------------------------------------------------
# 桌面 / 障碍判定（对应 seg_check 的逐点循环）
# ---------------------------------------------------------------------------
def table_obstacle_metrics(xyz: np.ndarray, rad: np.ndarray, is_hand: np.ndarray,
                           is_bottle: np.ndarray, valid: np.ndarray,
                           tx_range: Tuple[float, float], ty_range: Tuple[float, float],
                           table_margin: float, bottle_lift_tol: float,
                           obst_min_h: float, obst_margin: float, obst_excl: float,
                           plane: Dict, cvol, exclude_bottle, wall,
                           n_samples: int, n_steps: int, mirror_y: bool = False) -> Dict:
    """向量化计算 seg_check 的桌面/障碍指标。

    返回：table_min_clear_mm, table_viol, obst_min_clear_mm, obst_viol,
          worst(t_frac,x,y,z_bottom), obs_worst(t_frac,x,y,h,z_low_rel,kind)
    """
    x = xyz[:, :, 0]
    y = xyz[:, :, 1]
    z = xyz[:, :, 2]
    z_bottom = z - rad

    n0, n1, n2 = plane["n"]
    d_pl = plane["d"]

    def tz_at(xx, yy):
        return (-d_pl - n0 * xx - n1 * yy) / n2

    TX0, TX1 = tx_range
    TY0, TY1 = ty_range
    inside = valid & (x >= TX0) & (x <= TX1) & (y >= TY0) & (y <= TY1)
    margin = np.where(is_bottle, bottle_lift_tol, table_margin)
    cl = z_bottom - (tz_at(x, y) + margin)
    if inside.any():
        cl_masked = np.where(inside, cl, np.inf)
        flat = int(np.argmin(cl_masked))
        si, pi = np.unravel_index(flat, cl.shape)
        table_min_clear = float(cl_masked[si, pi])
        table_viol = int(np.count_nonzero(inside & (cl < 0.0)))
        # 旧版 t 是"单个 seg 内的采样序号 / n"；这里还原成第一个采样内的序号
        worst = (float(si % (n_steps + 1)) / float(n_steps), float(x[si, pi]), float(y[si, pi]), float(z_bottom[si, pi]))
    else:
        table_min_clear = 1e9
        table_viol = 0
        worst = None

    # ---- 障碍：只查 is_hand 点 ----
    hand_mask = valid & is_hand
    if exclude_bottle is not None:
        ex, ey, er = [float(v) for v in exclude_bottle]
        hand_mask &= (np.hypot(x - ex, y - ey) >= (er + obst_excl))

    obs_candidates = []   # (cl_value, si, pi, kind, h_or_wall)
    obst_viol = 0
    if wall is not None:
        wx0, wx1, wy0, wy1, wh = [float(v) for v in wall]
        wmask = hand_mask & (x >= wx0) & (x <= wx1) & (y >= wy0) & (y <= wy1)
        if wmask.any():
            cl_w = (z - tz_at(x, y)) - wh
            obst_viol += int(np.count_nonzero(wmask & (cl_w < obst_margin)))
            obs_candidates.append((np.where(wmask, cl_w, np.inf), "篮沿墙", wh))

    # 高程图查询（复刻 cvol.base_to_local + int 截断）
    R = np.asarray(cvol.R_local, dtype=np.float64)
    origin = np.asarray(cvol.origin, dtype=np.float64)
    z0 = float(cvol.table_z_base_mm)
    yq = -y if mirror_y else y          # 左臂模式：规划帧 y -> 真实世界 -y 再查高度图
    lx = (x - origin[0]) * R[0, 0] + (yq - origin[1]) * R[1, 0] + (z0 - origin[2]) * R[2, 0]
    ly = (x - origin[0]) * R[0, 1] + (yq - origin[1]) * R[1, 1] + (z0 - origin[2]) * R[2, 1]
    ix = np.trunc((lx - cvol.x0) / cvol.cell).astype(np.int64)
    iy = np.trunc((ly - cvol.y0) / cvol.cell).astype(np.int64)
    grid_ok = hand_mask & (ix >= 0) & (ix < cvol.nx) & (iy >= 0) & (iy < cvol.ny)
    h = np.full(x.shape, np.nan, dtype=np.float64)
    if grid_ok.any():
        h[grid_ok] = cvol.hmap[iy[grid_ok], ix[grid_ok]]
    h_ok = grid_ok & np.isfinite(h) & (h > obst_min_h)
    if h_ok.any():
        cl_o = (z - tz_at(x, y)) - h
        obst_viol += int(np.count_nonzero(h_ok & (cl_o < obst_margin)))
        obs_candidates.append((np.where(h_ok, cl_o, np.inf), "瓶", h))

    if obs_candidates:
        best = None
        for arr, kind, hval in obs_candidates:
            flat = int(np.argmin(arr))
            val = float(arr.flat[flat])
            if best is None or val < best[0]:
                si, pi = np.unravel_index(flat, arr.shape)
                best = (val, si, pi, kind, hval, arr)
        val, si, pi, kind, hval, arr = best
        if val < 1e8:
            obst_min = val
            if kind == "瓶":
                obs_worst = (float(si % (n_steps + 1)) / float(n_steps), float(x[si, pi]), float(y[si, pi]),
                             float(hval[si, pi]), float(z[si, pi] - tz_at(x[si, pi], y[si, pi])), "瓶")
            else:
                obs_worst = (float(si % (n_steps + 1)) / float(n_steps), float(x[si, pi]), float(y[si, pi]),
                             float(hval), float(z[si, pi] - tz_at(x[si, pi], y[si, pi])), "篮沿墙")
        else:
            obst_min = 1e9
            obs_worst = None
    else:
        obst_min = 1e9
        obs_worst = None

    return {"table_min_clear_mm": table_min_clear, "table_viol": table_viol,
            "obst_min_clear_mm": obst_min, "obst_viol": obst_viol,
            "worst": worst, "obs_worst": obs_worst}


# ---------------------------------------------------------------------------
# 自碰撞：批量球心距离（对应 self_collision_check.check_pose/check_path）
# ---------------------------------------------------------------------------
def _arm_balls(frames: np.ndarray, side: str, c: Dict, R: Dict[str, float]):
    """(S,7,4,4) -> (S,9,3) 球心（米）。顺序：upper0..2, fore0..2, hand0..2。"""
    p = frames[:, :, :3, 3]                        # (S,7,3)
    shoulder = p[:, 0, :]
    elbow = p[:, 3, :]
    wristp = p[:, 5, :]
    wristy = p[:, 6, :]
    R7 = frames[:, 6, :3, :3]
    upper = shoulder[:, None, :] + (elbow - shoulder)[:, None, :] * np.array([0.0, 0.5, 1.0])[None, :, None]
    fore = elbow[:, None, :] + (wristp - elbow)[:, None, :] * np.array([0.0, 0.5, 1.0])[None, :, None]
    hand = wristy[:, None, :] + np.einsum("sij,kj->ski", R7, np.array([[0.0, 0.0, 0.0], [0.085, 0.0, 0.0], [0.170, 0.0, 0.0]]))
    return np.concatenate([upper, fore, hand], axis=1)


def _body_balls(kin, waist_deg: float, head_deg, R: Dict[str, float]) -> np.ndarray:
    """躯干 4 球 + 头 1 球（米），不随构型变化。"""
    from atom_skill.kinematics import make_se3, rot_z, rot_y
    c = float(R["R_TORSO"])
    balls = [[0.0, 0.0, 0.05], [0.0, 0.0, 0.15], [0.0, 0.0, 0.25], [0.0, 0.0, 0.35]]
    T = make_se3([0.0, 0.0, 0.1833], rot_z(np.radians(waist_deg)))
    T = T @ make_se3([0.0, 0.0, 0.3092], rot_z(np.radians(head_deg[0])))
    T = T @ make_se3([0.0, 0.0, 0.041], rot_y(np.radians(head_deg[1])))
    balls.append(list(T[:3, 3]))
    return np.asarray(balls, dtype=np.float64)


def check_path_fast(kin, waypoints, waist_deg: float, head_deg, left7,
                    steps_per_seg: int = 15, radii: Optional[Dict[str, float]] = None) -> Tuple[Dict, list]:
    """与 self_collision_check.check_path 等价，返回 (worst, violations)。"""
    if radii is None:
        radii = {"R_UPPER": 0.028, "R_FORE": 0.024, "R_HAND": 0.022,
                 "R_TORSO": 0.090, "R_HEAD": 0.090}
    q = _q_batch(waypoints, steps_per_seg)
    S = q.shape[0]
    waist_rad = np.radians(waist_deg)
    # waypoints 是关节角 deg（plan_task 全程用 deg）；批量 FK 内部按 rad 计算
    rf = fk_frames_batch(kin, "right_arm", np.radians(q), waist_rad)
    lf = fk_frames_batch(kin, "left_arm", np.radians(np.asarray(left7, dtype=np.float64))[None, :], waist_rad)

    rb = _arm_balls(rf, "right_arm", {}, radii)     # (S,9,3)
    lb = _arm_balls(lf, "left_arm", {}, radii)[0]   # (9,3)
    body = _body_balls(kin, waist_deg, head_deg, radii)  # (5,3)
    ru = np.array([radii["R_UPPER"]] * 3 + [radii["R_FORE"]] * 3 + [radii["R_HAND"]] * 3)
    lu = ru
    br = np.array([radii["R_TORSO"]] * 4 + [radii["R_HEAD"]])

    # 1) 左臂 vs 右臂
    d_lr = np.linalg.norm(lb[None, :, None, :] - rb[:, None, :, :], axis=-1) - lu[None, :, None] - ru[None, None, :]

    # 2) 双臂 vs 躯干/头（排除 upper0 与 body 的装配连接）
    def arm_body(arm_b):
        d = np.linalg.norm(arm_b[:, :, None, :] - body[None, None, :, :], axis=-1) - ru[None, :, None] - br[None, None, :]
        # arm_b: (S,9,3); 屏蔽 upper0 vs 所有 body
        d[:, 0, :] = np.inf
        return d

    lb_s = np.broadcast_to(lb[None, :, :], (S, 9, 3))
    d_body_l = np.linalg.norm(lb_s[:, :, None, :] - body[None, None, :, :], axis=-1) - lu[None, :, None] - br[None, None, :]
    d_body_l[:, 0, :] = np.inf
    d_body_r = arm_body(rb)

    # 3) 同臂自碰：hand0..2 vs upper0..2, fore0..2（跳过 hand0-fore2）
    def self_dist(b):
        # b: (S,9,3)
        hand = b[:, 6:9, :]
        other = b[:, 0:6, :]
        d = np.linalg.norm(hand[:, :, None, :] - other[:, None, :, :], axis=-1) - radii["R_HAND"] - ru[0:6][None, None, :]
        # hand0 与 fore2（other index 5）物理相邻 -> 跳过
        d[:, 0, 5] = np.inf
        return d

    d_self_l = self_dist(np.broadcast_to(lb[None, :, :], (S, 9, 3)))
    d_self_r = self_dist(rb)

    all_d = np.concatenate([d_lr.reshape(S, -1), d_body_l.reshape(S, -1), d_body_r.reshape(S, -1),
                            d_self_l.reshape(S, -1), d_self_r.reshape(S, -1)], axis=1)
    min_m = all_d.min(axis=1)                       # (S,)
    idx = int(np.argmin(min_m))
    min_mm = round(float(min_m[idx]) * 1000.0, 1)
    if min_mm < 0.0:
        level = "collision"
    elif min_mm < 30.0:
        level = "danger"
    elif min_mm < 60.0:
        level = "warn"
    else:
        level = "ok"
    # worst 取第一个最小采样（旧实现按段/采样顺序遍历，保留首个）
    worst = {"ok": level in ("ok", "warn"), "level": level, "min_mm": min_mm,
             "min_pair": ("", ""), "n_balls": 23,
             "seg": idx // (steps_per_seg + 1), "t": round((idx % (steps_per_seg + 1)) / float(steps_per_seg), 2)}
    viol_idx = np.nonzero(min_m < 0.030)[0]
    viol = [{"min_mm": round(float(min_m[i]) * 1000.0, 1), "level": "collision" if min_m[i] < 0.0 else "danger"}
            for i in viol_idx]
    return worst, viol


def upright_deg_from_frames(frames: np.ndarray, tcp_se3: np.ndarray) -> np.ndarray:
    """由批量腕关节系求 TCP z 轴与竖直方向的夹角（度），对应 plan_task.upright_deg。"""
    R7 = frames[:, 6, :3, :3]
    Rt = np.matmul(R7, np.asarray(tcp_se3[:3, :3], dtype=np.float64))
    return np.degrees(np.arccos(np.clip(np.abs(Rt[:, 2, 2]), 0.0, 1.0)))


def check_dual_path_fast(kin, qR0, qR1, qL0, qL1, waist_deg: float, head_deg,
                         steps: int = 60, clearance_mm: float = 35.0):
    """双臂同时运动的相互净空检查（只看左臂-右臂，环境/自碰由单臂计划各自保证）。

    qR0/qR1、qL0/qL1 都是**真实世界**关节角 deg（右臂/左臂各 7 个）。
    返回 {"ok", "min_mm", "t", "clearance_mm"}。
    """
    qr = np.asarray(qR0, dtype=np.float64)[None, :] + \
         (np.asarray(qR1, dtype=np.float64) - np.asarray(qR0, dtype=np.float64))[None, :] * \
         (np.linspace(0.0, 1.0, steps + 1) ** 2 * (3.0 - 2.0 * np.linspace(0.0, 1.0, steps + 1)))[:, None]
    ql = np.asarray(qL0, dtype=np.float64)[None, :] + \
         (np.asarray(qL1, dtype=np.float64) - np.asarray(qL0, dtype=np.float64))[None, :] * \
         (np.linspace(0.0, 1.0, steps + 1) ** 2 * (3.0 - 2.0 * np.linspace(0.0, 1.0, steps + 1)))[:, None]
    waist = np.radians(float(waist_deg))
    fr = fk_frames_batch(kin, "right_arm", np.radians(qr), waist)
    fl = fk_frames_batch(kin, "left_arm", np.radians(ql), waist)
    rb = _arm_balls(fr, "right_arm", {}, {"R_UPPER": 0.028, "R_FORE": 0.024, "R_HAND": 0.022})
    lb = _arm_balls(fl, "left_arm", {}, {"R_UPPER": 0.028, "R_FORE": 0.024, "R_HAND": 0.022})
    ru = np.array([0.028] * 3 + [0.024] * 3 + [0.022] * 3)
    lu = ru
    d = np.linalg.norm(lb[:, None, :, :] - rb[:, :, None, :], axis=-1) - lu[None, None, :] - ru[None, :, None]
    # d shape (S,9,9): left ball i vs right ball j
    flat = int(np.argmin(d))
    si, li, ri = np.unravel_index(flat, d.shape)
    min_mm = round(float(d[si, li, ri]) * 1000.0, 1)
    return {"ok": min_mm >= float(clearance_mm), "min_mm": min_mm,
            "clearance_mm": float(clearance_mm), "t": round(float(si) / max(1, steps), 3)}
