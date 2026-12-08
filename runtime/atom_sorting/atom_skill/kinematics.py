# -*- coding: utf-8 -*-
"""Dobot Atom-W 精确运动学模型与传统阻尼最小二乘 (DLS) 数值逆解。

特点：
- 严格对齐真机校验通过的 20 活动关节参数（与 PC1 rt/posctl/state 误差 <= 0.009 mm / 0.001 deg）；
- 零外部重型依赖（仅需 numpy），兼容 Python 3.8~3.13，参赛队可直接阅读与改写 IK 核心逻辑；
- 基坐标系统一为 waist_pitch_Link（+X 前、+Y 左、+Z 上），欧拉角为外旋 XYZ / 内旋 ZYX (R = Rz @ Ry @ Rx)；
- 支持可配置末端 TCP 偏移 (T_wrist_tcp)，换手不改运动学代码；
- 内置 7-DOF 冗余零空间姿态正则、关节限位投影、多初值重启、工作空间软限位盒检查。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


# ---------------------------------------------------------------------------
# 基础刚体变换工具 (SE3, 外旋 XYZ / 内旋 ZYX)
# ---------------------------------------------------------------------------

def rot_x(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def rot_y(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def rot_z(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def rot_axis(axis: str, rad: float) -> np.ndarray:
    if axis == "x":
        return rot_x(rad)
    if axis == "y":
        return rot_y(rad)
    if axis == "z":
        return rot_z(rad)
    raise ValueError(f"Unsupported axis: {axis}")


def rpy_deg_to_rot(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """外旋 XYZ / 内旋 ZYX: R = Rz(rz) @ Ry(ry) @ Rx(rx)。"""
    return rot_z(math.radians(rz_deg)) @ rot_y(math.radians(ry_deg)) @ rot_x(math.radians(rx_deg))


def rot_to_rpy_deg(R: np.ndarray) -> np.ndarray:
    """R = Rz(rz) @ Ry(ry) @ Rx(rx) -> [rx, ry, rz] (deg)。"""
    sy = -float(np.clip(R[2, 0], -1.0, 1.0))
    ry = math.asin(sy)
    cy = math.cos(ry)
    if abs(cy) > 1e-9:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        rz = 0.0
    return np.degrees(np.array([rx, ry, rz], dtype=np.float64))


def make_se3(xyz_m: Sequence[float], R: Optional[np.ndarray] = None) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = np.asarray(xyz_m, dtype=np.float64)
    return T


def pose6d_mm_deg_to_se3(pose6d: Sequence[float]) -> np.ndarray:
    """[x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg] -> 4x4 SE3 (m)。"""
    x, y, z, rx, ry, rz = [float(v) for v in pose6d]
    return make_se3([x * 1e-3, y * 1e-3, z * 1e-3], rpy_deg_to_rot(rx, ry, rz))


def se3_to_pose6d_mm_deg(T: np.ndarray) -> np.ndarray:
    """4x4 SE3 (m) -> [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]。"""
    xyz_mm = T[:3, 3] * 1000.0
    rpy_deg = rot_to_rpy_deg(T[:3, :3])
    return np.concatenate([xyz_mm, rpy_deg])


def inv_se3(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    p = T[:3, 3]
    Ti = np.eye(4, dtype=np.float64)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ p
    return Ti


def rot_error_vec(R_cur: np.ndarray, R_tgt: np.ndarray) -> np.ndarray:
    """基坐标系下旋转误差向量 e_rot = log(R_tgt @ R_cur^T) (rad)。"""
    R_err = R_tgt @ R_cur.T
    tr = float(np.trace(R_err))
    cos_a = float(np.clip((tr - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(cos_a)
    if angle < 1e-9:
        return 0.5 * np.array([
            R_err[2, 1] - R_err[1, 2],
            R_err[0, 2] - R_err[2, 0],
            R_err[1, 0] - R_err[0, 1],
        ], dtype=np.float64)
    if abs(math.pi - angle) < 1e-5:
        # 接近 180 deg 退化保护
        vals, vecs = np.linalg.eigh(R_err)
        axis = vecs[:, np.argmax(vals)]
        return axis * angle
    s = 2.0 * math.sin(angle)
    axis = np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ], dtype=np.float64) / s
    return axis * angle


# ---------------------------------------------------------------------------
# Atom-W 官方校验运动学参数（误差 <= 0.009 mm）
# ---------------------------------------------------------------------------

LIFT_L1_M = 0.3000  # calf_pitch -> thigh_pitch
LIFT_L2_M = 0.4000  # thigh_pitch -> waist_pitch
LIFT_BASE_Z_M = 0.3117  # chassis -> calf_pitch
TORSO_Z_M = 0.1833  # waist_pitch -> torso_yaw
HEAD_YAW_Z_M = 0.3092  # torso_yaw -> head_yaw
HEAD_PITCH_Z_M = 0.0410  # head_yaw -> head_pitch

# 7-DOF 臂连杆参数: (xyz_m, axis, q_min_rad, q_max_rad)
LEFT_ARM_CHAIN: Tuple[Tuple[Tuple[float, float, float], str, float, float], ...] = (
    ((0.0, +0.1285, 0.2395), "y", -2.97, +2.97),  # shoulder_pitch
    ((0.0, +0.0780, 0.0000), "x", -0.43, +3.14),  # shoulder_roll
    ((0.0,  0.0000, -0.1340), "z", -2.97, +2.97),  # shoulder_yaw
    ((0.0,  0.0000, -0.1310), "y", -0.87, +3.14),  # elbow_pitch
    ((+0.1453, 0.0, 0.0000), "x", -2.97, +2.97),  # elbow_roll
    ((+0.05345, 0.0, 0.0000), "y", -1.57, +1.57),  # wrist_pitch
    ((+0.0850, 0.0, 0.0000), "z", -1.57, +1.57),  # wrist_yaw
)

RIGHT_ARM_CHAIN: Tuple[Tuple[Tuple[float, float, float], str, float, float], ...] = (
    ((0.0, -0.1285, 0.2395), "y", -2.97, +2.97),  # shoulder_pitch
    ((0.0, -0.0780, 0.0000), "x", -3.14, +0.43),  # shoulder_roll
    ((0.0,  0.0000, -0.1340), "z", -2.97, +2.97),  # shoulder_yaw
    ((0.0,  0.0000, -0.1310), "y", -0.87, +3.14),  # elbow_pitch
    ((+0.1453, 0.0, 0.0000), "x", -2.97, +2.97),  # elbow_roll
    ((+0.05345, 0.0, 0.0000), "y", -1.57, +1.57),  # wrist_pitch
    ((+0.0850, 0.0, 0.0000), "z", -1.57, +1.57),  # wrist_yaw
)

LIFT_LIMITS_RAD = (
    (-0.9076, +1.0996),  # calf_pitch
    (-0.7156, +2.3213),  # thigh_pitch
    (-2.3038, +0.9075),  # waist_pitch
)
WAIST_LIMIT_RAD = (-2.966, +2.966)
HEAD_LIMITS_RAD = ((-1.57, +1.57), (-0.87, +0.61))

# 桌面抓瓶舒适参考姿态（用于 7-DOF 零空间正则，偏好自然屈肘不碰躯干）
PREF_Q_RAD = {
    "left_arm": np.deg2rad([15.0, 12.0, 0.0, -25.0, 0.0, 0.0, 0.0]),
    "right_arm": np.deg2rad([15.0, -12.0, 0.0, -25.0, 0.0, 0.0, 0.0]),
}


@dataclass
class IKResult:
    success: bool
    q_rad: np.ndarray
    q_deg: np.ndarray
    pos_err_mm: float
    rot_err_deg: float
    iterations: int
    message: str = ""


class AtomKinematics:
    """Dobot Atom-W 解析正运动学 + 传统 7-DOF 阻尼最小二乘逆解。"""

    def __init__(
        self,
        left_tcp_se3: Optional[np.ndarray] = None,
        right_tcp_se3: Optional[np.ndarray] = None,
        workspace_limits_mm: Optional[Dict[str, Dict[str, Sequence[float]]]] = None,
    ) -> None:
        self.tcp_se3: Dict[str, np.ndarray] = {
            "left_arm": np.eye(4, dtype=np.float64) if left_tcp_se3 is None else np.array(left_tcp_se3, dtype=np.float64),
            "right_arm": np.eye(4, dtype=np.float64) if right_tcp_se3 is None else np.array(right_tcp_se3, dtype=np.float64),
        }
        self.workspace_limits_mm = workspace_limits_mm or {
            "left_arm": {"x": [180.0, 620.0], "y": [-140.0, 520.0], "z": [-140.0, 550.0]},
            "right_arm": {"x": [180.0, 620.0], "y": [-520.0, 140.0], "z": [-140.0, 550.0]},
        }

    @classmethod
    def from_config(cls, cfg: dict) -> "AtomKinematics":
        ee_cfg = cfg.get("end_effector", {}).get("tcp_offset", {})
        tcp_map = {}
        for arm in ("left_arm", "right_arm"):
            item = ee_cfg.get(arm, {})
            xyz = item.get("xyz_m", [0.0, 0.0, 0.0])
            rpy = item.get("rpy_deg", [0.0, 0.0, 0.0])
            tcp_map[arm] = make_se3(xyz, rpy_deg_to_rot(*rpy))
        ws = cfg.get("robot", {}).get("safety", {}).get("workspace_limits_mm")
        return cls(left_tcp_se3=tcp_map["left_arm"], right_tcp_se3=tcp_map["right_arm"], workspace_limits_mm=ws)

    def set_tcp_offset(self, arm: str, xyz_m: Sequence[float], rpy_deg: Sequence[float] = (0.0, 0.0, 0.0)) -> None:
        arm = self._norm_arm(arm)
        self.tcp_se3[arm] = make_se3(xyz_m, rpy_deg_to_rot(*rpy_deg))

    @staticmethod
    def _norm_arm(arm: str) -> str:
        a = arm.lower().strip()
        if a in ("left", "left_arm", "l"):
            return "left_arm"
        if a in ("right", "right_arm", "r"):
            return "right_arm"
        raise ValueError(f"Unknown arm: {arm!r}")

    @staticmethod
    def _chain(arm: str):
        return LEFT_ARM_CHAIN if arm == "left_arm" else RIGHT_ARM_CHAIN

    # ------------------------------------------------------------------
    # 升降 / 头部 正逆运动学
    # ------------------------------------------------------------------

    @staticmethod
    def fk_hips_height_mm(hips_q_rad: Sequence[float]) -> float:
        """升降三轴 -> waist_pitch_Link 相对 calf_pitch 的垂直高度 (mm)。"""
        q0, q1 = float(hips_q_rad[0]), float(hips_q_rad[1])
        return (LIFT_L1_M * math.cos(q0) + LIFT_L2_M * math.cos(q0 + q1)) * 1000.0

    @staticmethod
    def ik_hips_height_rad(
        target_height_mm: float,
        q_cur_rad: Optional[Sequence[float]] = None,
        calf_ratio: float = 0.58,
    ) -> Tuple[bool, np.ndarray, str]:
        """由目标升降高度 (mm) 求解保持上身直立 (q0+q1+q2=0) 的升降三轴 (rad)。

        实机折叠比例标定：
          实机标准站姿 H=556.9mm 时 [q0, q1, q2] = [-25.14°, +69.64°, -44.26°]，
          令 theta = q0 + q1 >= 0，满足 q0 = -calf_ratio * theta (默认 0.58)，
          则 L1*cos(-calf_ratio*theta) + L2*cos(theta) = H 在 [0, 1.43 rad] 严格单调递减，
          可平滑覆盖官方安全升降行程 250~695 mm 且严格满足三轴限位。
        """
        H = float(target_height_mm) * 1e-3
        max_h = LIFT_L1_M + LIFT_L2_M - 0.002
        # 按限位计算安全最大 theta（同时满足 -q0 <= 52deg 且 q1=(1+k)*theta <= 133deg）
        theta_max = min(
            abs(LIFT_LIMITS_RAD[0][0]) / calf_ratio,
            LIFT_LIMITS_RAD[1][1] / (1.0 + calf_ratio),
            abs(LIFT_LIMITS_RAD[2][0]),
        ) - 0.01
        min_h = LIFT_L1_M * math.cos(calf_ratio * theta_max) + LIFT_L2_M * math.cos(theta_max)
        if not (min_h <= H <= max_h):
            return False, np.zeros(3), f"target_height_mm={target_height_mm:.1f} out of [{min_h*1000:.1f}, {max_h*1000:.1f}]"

        # 二分求解单调函数 f(theta) = L1*cos(k*theta) + L2*cos(theta) = H
        lo_t, hi_t = 0.0, theta_max
        for _ in range(50):
            mid = 0.5 * (lo_t + hi_t)
            h_mid = LIFT_L1_M * math.cos(calf_ratio * mid) + LIFT_L2_M * math.cos(mid)
            if h_mid > H:
                lo_t = mid
            else:
                hi_t = mid
        theta = 0.5 * (lo_t + hi_t)
        q0 = -calf_ratio * theta
        q1 = (1.0 + calf_ratio) * theta
        q2 = -theta
        q = np.array([q0, q1, q2], dtype=np.float64)
        for i, (lo, hi) in enumerate(LIFT_LIMITS_RAD):
            if not (lo <= q[i] <= hi):
                return False, q, f"lift joint[{i}]={math.degrees(q[i]):.1f}deg exceeds [{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]"
        return True, q, "ok"

    @staticmethod
    def fk_head_pitch_se3(
        waist_q_rad: float = 0.0,
        head_yaw_rad: float = 0.0,
        head_pitch_rad: float = 0.0,
    ) -> np.ndarray:
        """waist_pitch_Link -> head_pitch_link 的 4x4 变换矩阵 (m)。"""
        T = make_se3([0.0, 0.0, TORSO_Z_M], rot_z(waist_q_rad))
        T = T @ make_se3([0.0, 0.0, HEAD_YAW_Z_M], rot_z(head_yaw_rad))
        T = T @ make_se3([0.0, 0.0, HEAD_PITCH_Z_M], rot_y(head_pitch_rad))
        return T

    # ------------------------------------------------------------------
    # 双臂 7-DOF 正运动学 & 雅可比
    # ------------------------------------------------------------------

    def fk_arm_se3(
        self,
        arm: str,
        q7_rad: Sequence[float],
        waist_q_rad: float = 0.0,
        use_tcp: bool = True,
    ) -> np.ndarray:
        """waist_pitch_Link -> wrist_yaw_Link (或 TCP) 的 4x4 变换矩阵 (m)。"""
        arm = self._norm_arm(arm)
        q = np.asarray(q7_rad, dtype=np.float64).ravel()
        if q.size != 7:
            raise ValueError(f"Expected 7 joint angles, got {q.size}")

        T = make_se3([0.0, 0.0, TORSO_Z_M], rot_z(float(waist_q_rad)))
        for idx, (xyz, axis, _, _) in enumerate(self._chain(arm)):
            T = T @ make_se3(xyz, rot_axis(axis, float(q[idx])))
        if use_tcp:
            T = T @ self.tcp_se3[arm]
        return T

    def fk_arm_pose(
        self,
        arm: str,
        q7_deg: Sequence[float],
        waist_q_deg: float = 0.0,
        use_tcp: bool = True,
    ) -> np.ndarray:
        """关节角 (deg) -> [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]。"""
        T = self.fk_arm_se3(
            arm,
            np.deg2rad(q7_deg),
            waist_q_rad=math.radians(waist_q_deg),
            use_tcp=use_tcp,
        )
        return se3_to_pose6d_mm_deg(T)

    def tcp_to_wrist_se3(self, arm: str, T_base_tcp: np.ndarray) -> np.ndarray:
        """给定目标 TCP 位姿，扣除 T_wrist_tcp 得到腕部 wrist_yaw_Link 位姿。"""
        arm = self._norm_arm(arm)
        return T_base_tcp @ inv_se3(self.tcp_se3[arm])

    def tcp_to_wrist_pose(self, arm: str, tcp_pose6d_mm_deg: Sequence[float]) -> np.ndarray:
        T_wrist = self.tcp_to_wrist_se3(arm, pose6d_mm_deg_to_se3(tcp_pose6d_mm_deg))
        return se3_to_pose6d_mm_deg(T_wrist)

    def geometric_jacobian(
        self,
        arm: str,
        q7_rad: Sequence[float],
        waist_q_rad: float = 0.0,
        use_tcp: bool = True,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """解析计算 6x7 几何雅可比（基坐标系下 [v; w]）与当前末端 SE3。"""
        arm = self._norm_arm(arm)
        q = np.asarray(q7_rad, dtype=np.float64).ravel()
        chain = self._chain(arm)
        T = make_se3([0.0, 0.0, TORSO_Z_M], rot_z(float(waist_q_rad)))
        origins = []
        axes = []
        axis_idx = {"x": 0, "y": 1, "z": 2}
        for idx, (xyz, axis, _, _) in enumerate(chain):
            T = T @ make_se3(xyz, rot_axis(axis, float(q[idx])))
            origins.append(T[:3, 3].copy())
            axes.append(T[:3, axis_idx[axis]].copy())
        if use_tcp:
            T = T @ self.tcp_se3[arm]
        p_ee = T[:3, 3]
        J = np.zeros((6, 7), dtype=np.float64)
        for i in range(7):
            z_i = axes[i]
            J[:3, i] = np.cross(z_i, p_ee - origins[i])
            J[3:, i] = z_i
        return J, T

    # ------------------------------------------------------------------
    # 工作空间软限位检查
    # ------------------------------------------------------------------

    def check_workspace(
        self,
        arm: str,
        pose6d_mm_deg: Sequence[float],
        table_z_mm: Optional[float] = None,
        table_z_margin_mm: float = 25.0,
    ) -> Tuple[bool, str]:
        arm = self._norm_arm(arm)
        x, y, z = float(pose6d_mm_deg[0]), float(pose6d_mm_deg[1]), float(pose6d_mm_deg[2])
        lim = self.workspace_limits_mm[arm]
        if not (lim["x"][0] <= x <= lim["x"][1]):
            return False, f"{arm} X={x:.1f}mm out of [{lim['x'][0]}, {lim['x'][1]}]"
        if not (lim["y"][0] <= y <= lim["y"][1]):
            return False, f"{arm} Y={y:.1f}mm out of [{lim['y'][0]}, {lim['y'][1]}]"
        z_min = lim["z"][0]
        if table_z_mm is not None:
            z_min = max(z_min, float(table_z_mm) + float(table_z_margin_mm))
        if not (z_min <= z <= lim["z"][1]):
            return False, f"{arm} Z={z:.1f}mm out of [{z_min:.1f}, {lim['z'][1]}]"
        return True, "ok"

    # ------------------------------------------------------------------
    # 传统 7-DOF 阻尼最小二乘 (DLS) 数值逆解 + 零空间正则 + 多初值重启
    # ------------------------------------------------------------------

    def ik_arm(
        self,
        arm: str,
        target_pose6d_mm_deg: Sequence[float],
        q_seed_deg: Optional[Sequence[float]] = None,
        waist_q_deg: float = 0.0,
        use_tcp: bool = True,
        pos_tol_mm: float = 1.0,
        rot_tol_deg: float = 0.5,
        position_only: bool = False,
        max_iters: int = 120,
        damping: float = 0.03,
        nullspace_weight: float = 0.05,
        joint_margin_deg: float = 2.0,
    ) -> IKResult:
        """求解单臂 7-DOF 逆运动学。

        特点：
        - 优先从当前关节角 q_seed_deg 出发，保证解连续、无突变；
        - 若单次局部极小未收敛，自动尝试 3 组安全舒适初值重启并取误差最小解；
        - 利用 7-DOF 零空间 (I - J^+ J) 轻度拉向舒适参考姿态，避免肘部奇异与自碰撞趋势。
        """
        arm = self._norm_arm(arm)
        chain = self._chain(arm)
        margin = math.radians(joint_margin_deg)
        q_lo = np.array([c[2] + margin for c in chain], dtype=np.float64)
        q_hi = np.array([c[3] - margin for c in chain], dtype=np.float64)

        T_tgt = pose6d_mm_deg_to_se3(target_pose6d_mm_deg)
        p_tgt = T_tgt[:3, 3]
        R_tgt = T_tgt[:3, :3]
        waist_rad = math.radians(waist_q_deg)
        q_pref = PREF_Q_RAD[arm]

        seeds: List[np.ndarray] = []
        if q_seed_deg is not None:
            seeds.append(np.clip(np.deg2rad(q_seed_deg), q_lo, q_hi))
        seeds.append(np.clip(q_pref.copy(), q_lo, q_hi))
        # 额外舒适备选初值（微调肩/肘，帮助跳出奇异局部极小）
        s_sign = 1.0 if arm == "left_arm" else -1.0
        seeds.append(np.clip(np.deg2rad([-15.0, 20.0 * s_sign, 15.0 * s_sign, -45.0, 0.0, 0.0, 0.0]), q_lo, q_hi))
        seeds.append(np.clip(np.deg2rad([25.0, 5.0 * s_sign, -15.0 * s_sign, -20.0, 15.0 * s_sign, 0.0, 0.0]), q_lo, q_hi))

        best_res: Optional[IKResult] = None
        w_pos = 1.0
        w_rot = 0.0 if position_only else 0.5  # 1 rad ~ 0.5 m 权重平衡

        for seed_idx, q0 in enumerate(seeds):
            q = q0.copy()
            q_null_ref = q0 if seed_idx == 0 else q_pref
            iters_done = 0
            pos_err_mm = 1e9
            rot_err_deg = 1e9

            for it in range(1, max_iters + 1):
                iters_done = it
                J, T_cur = self.geometric_jacobian(arm, q, waist_q_rad=waist_rad, use_tcp=use_tcp)
                e_p = p_tgt - T_cur[:3, 3]
                e_r = rot_error_vec(T_cur[:3, :3], R_tgt)
                pos_err_mm = float(np.linalg.norm(e_p) * 1000.0)
                rot_err_deg = float(math.degrees(np.linalg.norm(e_r)))

                if pos_err_mm <= pos_tol_mm and (position_only or rot_err_deg <= rot_tol_deg):
                    return IKResult(
                        success=True,
                        q_rad=q.copy(),
                        q_deg=np.rad2deg(q),
                        pos_err_mm=pos_err_mm,
                        rot_err_deg=0.0 if position_only else rot_err_deg,
                        iterations=it,
                        message="converged",
                    )

                if position_only:
                    J_eff = J[:3, :]
                    e_eff = e_p
                    lam2 = damping ** 2
                    JJt = J_eff @ J_eff.T + lam2 * np.eye(3)
                    J_pinv = J_eff.T @ np.linalg.inv(JJt)
                else:
                    W = np.diag([w_pos, w_pos, w_pos, w_rot, w_rot, w_rot])
                    J_eff = W @ J
                    e_eff = W @ np.concatenate([e_p, e_r])
                    # 自适应阻尼：误差越小阻尼越小，加速精收敛
                    lam = max(0.005, min(damping, 0.01 + 0.1 * float(np.linalg.norm(e_eff))))
                    JJt = J_eff @ J_eff.T + (lam ** 2) * np.eye(6)
                    J_pinv = J_eff.T @ np.linalg.inv(JJt)

                dq_task = J_pinv @ e_eff
                # 7-DOF 零空间姿态保持项
                N = np.eye(7) - J_pinv @ J_eff
                dq_null = nullspace_weight * (q_null_ref - q)
                dq = dq_task + N @ dq_null

                # 单步限幅防发散
                max_dq = float(np.max(np.abs(dq)))
                if max_dq > 0.25:
                    dq *= 0.25 / max_dq

                q = np.clip(q + dq, q_lo, q_hi)

            cand = IKResult(
                success=False,
                q_rad=q.copy(),
                q_deg=np.rad2deg(q),
                pos_err_mm=pos_err_mm,
                rot_err_deg=0.0 if position_only else rot_err_deg,
                iterations=iters_done,
                message=f"not converged (pos={pos_err_mm:.2f}mm, rot={rot_err_deg:.2f}deg)",
            )
            if best_res is None or (cand.pos_err_mm + cand.rot_err_deg) < (best_res.pos_err_mm + best_res.rot_err_deg):
                best_res = cand

        assert best_res is not None
        return best_res
