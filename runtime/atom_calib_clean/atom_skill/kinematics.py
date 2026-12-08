"""Dobot Atom-W verified 20-DOF forward kinematics, 7-DOF traditional DLS-IK,
Linker Hand O6 TCP conversion, head/wrist camera TF chain, and workspace checks.

Verified against live Atom-W PC1 `rt/posctl/state` telemetry:
  - Arm position FK error <= 0.009 mm
  - Arm orientation FK error <= 0.001 deg
  - Lift `hips_height` error <= 0.003 mm

Reference frames:
  - PosCtl base frame: `waist_pitch_Link` (+X forward, +Y left, +Z up)
  - PosCtl wrist pose: `{side}_wrist_yaw_Link` origin (no flange / no hand TCP)
  - Euler convention: extrinsic XYZ / intrinsic ZYX: R = Rz(rz) @ Ry(ry) @ Rx(rx)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .config_loader import (
    CalibrationConfig,
    WorkspaceConfig,
    invert_transform,
    load_calibration,
    load_workspace,
    pose6_mm_deg_to_transform,
    rot_x,
    rot_y,
    rot_z,
    transform_to_pose6_mm_deg,
)

# ------------------------------------------------------------------------------
# Verified Atom-W kinematic chain constants (meters / radians)
# ------------------------------------------------------------------------------

# Lift chain: chassis -> calf_pitch -> thigh_pitch -> waist_pitch (all +Y)
LIFT_CHASSIS_TO_CALF_XYZ = np.array([-0.025, 0.0, 0.3117], dtype=np.float64)
LIFT_CALF_LEN_M = 0.3000
LIFT_THIGH_LEN_M = 0.4000
LIFT_LIMITS_RAD: Tuple[Tuple[float, float], ...] = (
    (-0.9076, 1.0996),   # calf_pitch_joint
    (-0.7156, 2.3213),   # thigh_pitch_joint
    (-2.3038, 0.9075),   # waist_pitch_joint
)

# Torso & head chain (from waist_pitch_Link)
WAIST_TO_TORSO_Z_M = 0.1833
TORSO_TO_HEAD_YAW_Z_M = 0.3092
HEAD_YAW_TO_PITCH_Z_M = 0.0410

WAIST_YAW_LIMIT_RAD = (-2.966, 2.966)
HEAD_LIMITS_RAD: Tuple[Tuple[float, float], ...] = (
    (-1.57, 1.57),   # head_yaw
    (-0.87, 0.61),   # head_pitch (+ = look down)
)

# Dual 7-DOF arms (symmetric PC1 PosCtl parameters verified <= 0.009 mm)
# Each joint tuple: (origin_xyz_m, axis_char)
LEFT_ARM_JOINTS: Tuple[Tuple[Tuple[float, float, float], str], ...] = (
    ((0.0, +0.1285, 0.2395), "y"),  # left_shoulder_pitch
    ((0.0, +0.0780, 0.0), "x"),     # left_shoulder_roll
    ((0.0, 0.0, -0.1340), "z"),     # left_shoulder_yaw
    ((0.0, 0.0, -0.1310), "y"),     # left_elbow_pitch
    ((+0.1453, 0.0, 0.0), "x"),     # left_elbow_roll
    ((+0.05345, 0.0, 0.0), "y"),    # left_wrist_pitch
    ((+0.0850, 0.0, 0.0), "z"),     # left_wrist_yaw
)

RIGHT_ARM_JOINTS: Tuple[Tuple[Tuple[float, float, float], str], ...] = (
    ((0.0, -0.1285, 0.2395), "y"),  # right_shoulder_pitch
    ((0.0, -0.0780, 0.0), "x"),     # right_shoulder_roll
    ((0.0, 0.0, -0.1340), "z"),     # right_shoulder_yaw
    ((0.0, 0.0, -0.1310), "y"),     # right_elbow_pitch
    ((+0.1453, 0.0, 0.0), "x"),     # right_elbow_roll
    ((+0.05345, 0.0, 0.0), "y"),    # right_wrist_pitch
    ((+0.0850, 0.0, 0.0), "z"),     # right_wrist_yaw
)

LEFT_ARM_LIMITS_RAD: Tuple[Tuple[float, float], ...] = (
    (-2.97, 2.97),
    (-0.43, 3.14),
    (-2.97, 2.97),
    (-0.87, 3.14),
    (-2.97, 2.97),
    (-1.57, 1.57),
    (-1.57, 1.57),
)

RIGHT_ARM_LIMITS_RAD: Tuple[Tuple[float, float], ...] = (
    (-2.97, 2.97),
    (-3.14, 0.43),
    (-2.97, 2.97),
    (-0.87, 3.14),
    (-2.97, 2.97),
    (-1.57, 1.57),
    (-1.57, 1.57),
)

# Ergonomic desktop-manipulation nominal posture (deg) for nullspace regularization
NOMINAL_ARM_Q_DEG = {
    "left": np.array([-20.0, 12.0, 8.0, 25.0, 0.0, 0.0, 0.0], dtype=np.float64),
    "right": np.array([-20.0, -12.0, -8.0, 25.0, 0.0, 0.0, 0.0], dtype=np.float64),
}

# Multi-seed bank (deg) for IK fallback when initial seed hits a local minimum
IK_EXTRA_SEEDS_DEG = {
    "left": [
        [0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [-30.0, 15.0, 10.0, 20.0, 0.0, 10.0, 0.0],
        [-45.0, 25.0, 15.0, -10.0, 0.0, 25.0, -10.0],
        [-15.0, 10.0, -15.0, 40.0, 0.0, -10.0, 10.0],
        [-60.0, 5.0, 0.0, 10.0, 0.0, 45.0, 0.0],
    ],
    "right": [
        [0.0, -5.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [-30.0, -15.0, -10.0, 20.0, 0.0, 10.0, 0.0],
        [-45.0, -25.0, -15.0, -10.0, 0.0, 25.0, 10.0],
        [-15.0, -10.0, 15.0, 40.0, 0.0, -10.0, -10.0],
        [-60.0, -5.0, 0.0, 10.0, 0.0, 45.0, 0.0],
    ],
}


def _axis_rot(axis: str, rad: float) -> np.ndarray:
    if axis == "x":
        return rot_x(rad)
    if axis == "y":
        return rot_y(rad)
    if axis == "z":
        return rot_z(rad)
    raise ValueError(f"Unknown axis: {axis}")


def _axis_vec(axis: str) -> np.ndarray:
    if axis == "x":
        return np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if axis == "y":
        return np.array([0.0, 1.0, 0.0], dtype=np.float64)
    if axis == "z":
        return np.array([0.0, 0.0, 1.0], dtype=np.float64)
    raise ValueError(f"Unknown axis: {axis}")


def _rotation_error_vec(R_target: np.ndarray, R_curr: np.ndarray) -> np.ndarray:
    """Compute exact 3D orientation error vector in base frame (radians).

    Maps R_err = R_target @ R_curr.T to axis-angle vector w such that exp([w]_x) = R_err.
    """
    R_err = R_target @ R_curr.T
    trace_val = float(np.trace(R_err))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace_val - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-7:
        return 0.5 * np.array(
            [
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1],
            ],
            dtype=np.float64,
        )
    if math.pi - theta < 1e-4:
        # Near 180 deg: extract axis from symmetric part (R_err + I) / 2
        S = 0.5 * (R_err + np.eye(3))
        diag = np.clip(np.diag(S), 0.0, 1.0)
        k = int(np.argmax(diag))
        axis = S[:, k] / max(math.sqrt(diag[k]), 1e-9)
        axis = axis / max(float(np.linalg.norm(axis)), 1e-9)
        return theta * axis
    scale = theta / (2.0 * math.sin(theta))
    return scale * np.array(
        [
            R_err[2, 1] - R_err[1, 2],
            R_err[0, 2] - R_err[2, 0],
            R_err[1, 0] - R_err[0, 1],
        ],
        dtype=np.float64,
    )


@dataclass
class IKResult:
    success: bool
    q_deg: List[float]
    pos_err_mm: float
    rot_err_deg: float
    iterations: int
    max_step_deg: float
    reason: str = ""


@dataclass
class WorkspaceCheckResult:
    ok: bool
    reason: str = ""


class AtomKinematics:
    """Exact Atom-W kinematics, traditional DLS-IK, TCP & camera TF helper."""

    def __init__(
        self,
        calibration: Optional[CalibrationConfig] = None,
        workspace: Optional[WorkspaceConfig] = None,
    ) -> None:
        self.calibration = calibration or load_calibration()
        self.workspace = workspace or load_workspace()

    # ------------------------------------------------------------------
    # 1. Lift (hips) kinematics
    # ------------------------------------------------------------------
    @staticmethod
    def hips_height_mm(hips_q_deg: Sequence[float]) -> float:
        """Exact PosCtl hips_height (mm) from hips_q[0..2] in deg (verified <= 0.003 mm)."""
        if len(hips_q_deg) < 2:
            raise ValueError("hips_q_deg requires at least 2 angles [q0, q1]")
        q0 = math.radians(float(hips_q_deg[0]))
        q1 = math.radians(float(hips_q_deg[1]))
        return (LIFT_CALF_LEN_M * math.cos(q0) + LIFT_THIGH_LEN_M * math.cos(q0 + q1)) * 1000.0

    @staticmethod
    def lift_fk_chassis_to_waist(hips_q_deg: Sequence[float]) -> np.ndarray:
        """4x4 SE(3) from chassis to waist_pitch_Link (meters)."""
        if len(hips_q_deg) != 3:
            raise ValueError(f"Expected 3 hips_q angles, got {len(hips_q_deg)}")
        q0, q1, q2 = [math.radians(float(v)) for v in hips_q_deg]
        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = LIFT_CHASSIS_TO_CALF_XYZ
        T_r0 = np.eye(4, dtype=np.float64)
        T_r0[:3, :3] = rot_y(q0)
        T = T @ T_r0

        T1 = np.eye(4, dtype=np.float64)
        T1[:3, 3] = [0.0, 0.0015, LIFT_CALF_LEN_M]
        T1[:3, :3] = rot_y(q1)
        T = T @ T1

        T2 = np.eye(4, dtype=np.float64)
        T2[:3, 3] = [0.0, 0.0, LIFT_THIGH_LEN_M]
        T2[:3, :3] = rot_y(q2)
        return T @ T2

    # ------------------------------------------------------------------
    # 2. Torso, head & camera TF chain (all in waist_pitch_Link frame)
    # ------------------------------------------------------------------
    @staticmethod
    def T_waist_torso(waist_yaw_deg: float = 0.0) -> np.ndarray:
        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = [0.0, 0.0, WAIST_TO_TORSO_Z_M]
        T[:3, :3] = rot_z(math.radians(float(waist_yaw_deg)))
        return T

    @classmethod
    def T_waist_head_pitch(
        cls,
        waist_yaw_deg: float = 0.0,
        head_q_deg: Sequence[float] = (0.0, 34.0),
    ) -> np.ndarray:
        if len(head_q_deg) != 2:
            raise ValueError(f"Expected 2 head_q angles [yaw, pitch], got {len(head_q_deg)}")
        hy = math.radians(float(head_q_deg[0]))
        hp = math.radians(float(head_q_deg[1]))

        T = cls.T_waist_torso(waist_yaw_deg)
        T_hy = np.eye(4, dtype=np.float64)
        T_hy[:3, 3] = [0.0, 0.0, TORSO_TO_HEAD_YAW_Z_M]
        T_hy[:3, :3] = rot_z(hy)

        T_hp = np.eye(4, dtype=np.float64)
        T_hp[:3, 3] = [0.0, 0.0, HEAD_YAW_TO_PITCH_Z_M]
        T_hp[:3, :3] = rot_y(hp)
        return T @ T_hy @ T_hp

    def T_waist_head_d455_optical(
        self,
        waist_yaw_deg: float = 0.0,
        head_q_deg: Sequence[float] = (0.0, 34.0),
    ) -> np.ndarray:
        """4x4 SE(3) from waist_pitch_Link to head D455 optical frame (meters).

        Note: Because both the head camera and arms are rigidly mounted above
        `waist_pitch_Link`, this transform is invariant to `hips_height`!
        """
        T_w_hp = self.T_waist_head_pitch(waist_yaw_deg, head_q_deg)
        T_hp_opt = self.calibration.head_d455.T_parent_optical()
        T_offset = self.calibration.T_base_runtime_offset()
        return T_offset @ T_w_hp @ T_hp_opt

    def T_wrist_grasp(self, arm: str, object_name: str = "bottle_65mm") -> np.ndarray:
        """Hand TCP composed with the calibrated per-object grasp offset (wrist_yaw_Link frame, m).

        The hand TCP itself stays a geometric constant; the offset encodes where the (always
        identical) object sits relative to it. Raises if that offset was never calibrated.
        """
        off_mm = self.calibration.grasp_offset_mm(arm, object_name)
        if off_mm is None:
            raise ValueError(f"No calibrated grasp offset for {object_name!r}/{arm!r}")
        T_off = np.eye(4, dtype=np.float64)
        T_off[:3, 3] = off_mm / 1000.0
        return self.calibration.T_wrist_tcp(arm) @ T_off

    def T_waist_wrist_d405_optical(
        self,
        arm: str,
        q_arm_deg: Sequence[float],
        waist_yaw_deg: float = 0.0,
    ) -> np.ndarray:
        """4x4 SE(3) from waist_pitch_Link to left/right wrist D405 optical frame (meters)."""
        T_w_wrist = self.fk_matrix(arm, q_arm_deg, waist_yaw_deg=waist_yaw_deg, use_tcp=False)
        cam_cfg = self.calibration.left_d405 if arm == "left" else self.calibration.right_d405
        return T_w_wrist @ cam_cfg.T_parent_optical()

    def cam_point_to_base_mm(
        self,
        point_cam_m: Sequence[float],
        *,
        camera: str = "head_d455",
        waist_yaw_deg: float = 0.0,
        head_q_deg: Sequence[float] = (0.0, 34.0),
        q_arm_deg: Optional[Sequence[float]] = None,
    ) -> np.ndarray:
        """Transform a 3D point (meters) in camera optical frame to waist_pitch_Link (mm)."""
        p_h = np.array([float(point_cam_m[0]), float(point_cam_m[1]), float(point_cam_m[2]), 1.0])
        if camera == "head_d455":
            T = self.T_waist_head_d455_optical(waist_yaw_deg=waist_yaw_deg, head_q_deg=head_q_deg)
        elif camera in ("left_d405", "right_d405"):
            if q_arm_deg is None:
                raise ValueError(f"q_arm_deg is required when camera={camera!r}")
            arm = "left" if camera == "left_d405" else "right"
            T = self.T_waist_wrist_d405_optical(arm, q_arm_deg, waist_yaw_deg=waist_yaw_deg)
        else:
            raise ValueError(f"Unsupported camera: {camera!r}")
        p_base_m = (T @ p_h)[:3]
        return p_base_m * 1000.0

    # ------------------------------------------------------------------
    # 3. Dual 7-DOF arm forward kinematics & analytical geometric Jacobian
    # ------------------------------------------------------------------
    @staticmethod
    def _arm_spec(arm: str):
        if arm == "left":
            return LEFT_ARM_JOINTS, LEFT_ARM_LIMITS_RAD
        if arm == "right":
            return RIGHT_ARM_JOINTS, RIGHT_ARM_LIMITS_RAD
        raise ValueError(f"arm must be 'left' or 'right', got {arm!r}")

    def fk_matrix(
        self,
        arm: str,
        q_arm_deg: Sequence[float],
        *,
        waist_yaw_deg: float = 0.0,
        use_tcp: bool = True,
        link_index: int = 7,
    ) -> np.ndarray:
        """Compute 4x4 SE(3) of wrist_yaw_Link (use_tcp=False) or hand palm TCP (use_tcp=True)
        expressed in `waist_pitch_Link` (meters).

        link_index selects which link frame along the arm chain is returned (1..7):
          4 = forearm tube (elbow_pitch_Link), 5 = segment carrying the wrist (elbow_roll_Link),
          7 = wrist_yaw_Link (default, i.e. the PosCtl end-effector frame).
        `use_tcp` is only applied for link_index == 7.
        """
        if len(q_arm_deg) != 7:
            raise ValueError(f"Expected 7 arm joint angles, got {len(q_arm_deg)}")
        if not (1 <= int(link_index) <= 7):
            raise ValueError(f"link_index must be in 1..7, got {link_index}")
        joints, _ = self._arm_spec(arm)
        T = self.T_waist_torso(waist_yaw_deg)
        for (xyz, axis), deg in zip(joints[: int(link_index)], q_arm_deg):
            Tj = np.eye(4, dtype=np.float64)
            Tj[:3, 3] = xyz
            Tj[:3, :3] = _axis_rot(axis, math.radians(float(deg)))
            T = T @ Tj
        if use_tcp and int(link_index) == 7:
            T = T @ self.calibration.T_wrist_tcp(arm)
        return T

    def fk_pose(
        self,
        arm: str,
        q_arm_deg: Sequence[float],
        *,
        waist_yaw_deg: float = 0.0,
        use_tcp: bool = True,
    ) -> List[float]:
        """Return [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg] in `waist_pitch_Link`."""
        T = self.fk_matrix(arm, q_arm_deg, waist_yaw_deg=waist_yaw_deg, use_tcp=use_tcp)
        return transform_to_pose6_mm_deg(T)

    def tcp_to_wrist_pose(self, arm: str, tcp_pose6_mm_deg: Sequence[float]) -> List[float]:
        """Convert target palm TCP pose [x,y,z,rx,ry,rz] to PC1 wrist_yaw_Link pose."""
        T_base_tcp = pose6_mm_deg_to_transform(tcp_pose6_mm_deg)
        T_wrist_tcp = self.calibration.T_wrist_tcp(arm)
        T_base_wrist = T_base_tcp @ invert_transform(T_wrist_tcp)
        return transform_to_pose6_mm_deg(T_base_wrist)

    def wrist_to_tcp_pose(self, arm: str, wrist_pose6_mm_deg: Sequence[float]) -> List[float]:
        """Convert PC1 wrist_yaw_Link pose [x,y,z,rx,ry,rz] to palm TCP pose."""
        T_base_wrist = pose6_mm_deg_to_transform(wrist_pose6_mm_deg)
        T_wrist_tcp = self.calibration.T_wrist_tcp(arm)
        return transform_to_pose6_mm_deg(T_base_wrist @ T_wrist_tcp)

    def _fk_and_jacobian(
        self,
        arm: str,
        q_arm_rad: np.ndarray,
        *,
        waist_yaw_rad: float = 0.0,
        use_tcp: bool = True,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Fast analytical FK + 6x7 geometric Jacobian in `waist_pitch_Link` (m, rad)."""
        joints, _ = self._arm_spec(arm)
        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = [0.0, 0.0, WAIST_TO_TORSO_Z_M]
        T[:3, :3] = rot_z(waist_yaw_rad)

        joint_origins = np.zeros((7, 3), dtype=np.float64)
        joint_axes = np.zeros((7, 3), dtype=np.float64)

        for idx, ((xyz, axis), q_i) in enumerate(zip(joints, q_arm_rad)):
            T_trans = np.eye(4, dtype=np.float64)
            T_trans[:3, 3] = xyz
            T = T @ T_trans
            joint_origins[idx] = T[:3, 3]
            joint_axes[idx] = T[:3, :3] @ _axis_vec(axis)
            T_rot = np.eye(4, dtype=np.float64)
            T_rot[:3, :3] = _axis_rot(axis, float(q_i))
            T = T @ T_rot

        if use_tcp:
            T = T @ self.calibration.T_wrist_tcp(arm)

        p_ee = T[:3, 3]
        J = np.zeros((6, 7), dtype=np.float64)
        for idx in range(7):
            z_i = joint_axes[idx]
            J[:3, idx] = np.cross(z_i, p_ee - joint_origins[idx])
            J[3:, idx] = z_i
        return T, J

    # ------------------------------------------------------------------
    # 4. Traditional 7-DOF Damped Least Squares (DLS) Numerical IK
    # ------------------------------------------------------------------
    def _solve_dls_single_seed(
        self,
        arm: str,
        T_target: np.ndarray,
        q_init_rad: np.ndarray,
        *,
        waist_yaw_rad: float,
        use_tcp: bool,
        q_nom_rad: np.ndarray,
        pos_tol_m: float,
        rot_tol_rad: float,
        max_iter: int,
        damping: float,
        nullspace_gain: float,
    ) -> Tuple[bool, np.ndarray, float, float, int]:
        _, limits = self._arm_spec(arm)
        q_min = np.array([lo for lo, _ in limits], dtype=np.float64)
        q_max = np.array([hi for _, hi in limits], dtype=np.float64)
        q_mid = 0.5 * (q_min + q_max)
        q_span = np.maximum(q_max - q_min, 1e-6)

        q = np.clip(q_init_rad.copy(), q_min + 1e-4, q_max - 1e-4)
        p_target = T_target[:3, 3]
        R_target = T_target[:3, :3]
        I6 = np.eye(6, dtype=np.float64)
        I7 = np.eye(7, dtype=np.float64)

        pos_err = float("inf")
        rot_err = float("inf")

        for it in range(1, max_iter + 1):
            T_curr, J = self._fk_and_jacobian(
                arm, q, waist_yaw_rad=waist_yaw_rad, use_tcp=use_tcp
            )
            dp = p_target - T_curr[:3, 3]
            dr = _rotation_error_vec(R_target, T_curr[:3, :3])
            pos_err = float(np.linalg.norm(dp))
            rot_err = float(np.linalg.norm(dr))
            if pos_err <= pos_tol_m and rot_err <= rot_tol_rad:
                return True, q, pos_err, rot_err, it

            # Clip per-step task error to preserve linear region stability
            dp_step = dp * min(1.0, 0.08 / max(pos_err, 1e-9))
            dr_step = dr * min(1.0, 0.35 / max(rot_err, 1e-9))
            err_vec = np.concatenate([dp_step, dr_step])

            # Adaptive Levenberg-Marquardt damping
            lam = damping + 0.05 * min(pos_err + 0.2 * rot_err, 0.5)
            JJt = J @ J.T + (lam * lam) * I6
            J_pinv = J.T @ np.linalg.solve(JJt, I6)

            dq_task = J_pinv @ err_vec

            # Nullspace secondary objective: stay near ergonomic posture & away from limits
            grad_posture = q_nom_rad - q
            grad_limit = -0.15 * (q - q_mid) / (q_span * q_span)
            dq_null = (I7 - J_pinv @ J) @ (nullspace_gain * (grad_posture + grad_limit))

            dq = dq_task + dq_null
            max_dq = float(np.max(np.abs(dq)))
            if max_dq > 0.35:
                dq *= 0.35 / max_dq

            q = np.clip(q + dq, q_min + 1e-4, q_max - 1e-4)

        T_curr, _ = self._fk_and_jacobian(
            arm, q, waist_yaw_rad=waist_yaw_rad, use_tcp=use_tcp
        )
        pos_err = float(np.linalg.norm(p_target - T_curr[:3, 3]))
        rot_err = float(np.linalg.norm(_rotation_error_vec(R_target, T_curr[:3, :3])))
        return (pos_err <= pos_tol_m and rot_err <= rot_tol_rad), q, pos_err, rot_err, max_iter

    def ik_arm(
        self,
        arm: str,
        target_pose6_mm_deg: Sequence[float],
        *,
        q_seed_deg: Optional[Sequence[float]] = None,
        waist_yaw_deg: float = 0.0,
        use_tcp: bool = True,
        pos_tol_mm: float = 1.0,
        rot_tol_deg: float = 0.5,
        max_iter: int = 120,
        damping: float = 0.03,
        nullspace_gain: float = 0.08,
        multi_seed: bool = True,
    ) -> IKResult:
        """Solve 7-DOF arm IK in `waist_pitch_Link` using damped least squares (DLS).

        Args:
            arm: 'left' or 'right'
            target_pose6_mm_deg: [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]
            q_seed_deg: optional current 7-DOF joint angles (deg); preferred for continuity
            waist_yaw_deg: current torso yaw angle (deg)
            use_tcp: if True, target_pose6 refers to Linker Hand O6 palm TCP;
                     if False, refers directly to wrist_yaw_Link origin.
        """
        T_target = pose6_mm_deg_to_transform(target_pose6_mm_deg)
        waist_yaw_rad = math.radians(float(waist_yaw_deg))
        pos_tol_m = float(pos_tol_mm) / 1000.0
        rot_tol_rad = math.radians(float(rot_tol_deg))

        q_nom_deg = NOMINAL_ARM_Q_DEG[arm]
        q_nom_rad = np.radians(q_nom_deg)

        seeds_deg: List[np.ndarray] = []
        if q_seed_deg is not None:
            if len(q_seed_deg) != 7:
                raise ValueError(f"Expected 7 seed joint angles, got {len(q_seed_deg)}")
            seed0 = np.array([float(v) for v in q_seed_deg], dtype=np.float64)
            seeds_deg.append(seed0)
            q_ref_for_step = seed0
        else:
            seeds_deg.append(q_nom_deg.copy())
            q_ref_for_step = q_nom_deg

        if multi_seed:
            seeds_deg.append(q_nom_deg.copy())
            for s in IK_EXTRA_SEEDS_DEG[arm]:
                seeds_deg.append(np.array(s, dtype=np.float64))

        best: Optional[IKResult] = None
        for idx, seed_deg in enumerate(seeds_deg):
            # Prefer staying close to q_seed when using primary seed
            nom = np.radians(seed_deg) if (idx == 0 and q_seed_deg is not None) else q_nom_rad
            ok, q_sol_rad, pos_err_m, rot_err_rad, iters = self._solve_dls_single_seed(
                arm,
                T_target,
                np.radians(seed_deg),
                waist_yaw_rad=waist_yaw_rad,
                use_tcp=use_tcp,
                q_nom_rad=nom,
                pos_tol_m=pos_tol_m,
                rot_tol_rad=rot_tol_rad,
                max_iter=max_iter,
                damping=damping,
                nullspace_gain=nullspace_gain,
            )
            q_sol_deg = np.degrees(q_sol_rad)
            max_step = float(np.max(np.abs(q_sol_deg - q_ref_for_step)))
            cand = IKResult(
                success=ok,
                q_deg=[float(v) for v in q_sol_deg],
                pos_err_mm=pos_err_m * 1000.0,
                rot_err_deg=math.degrees(rot_err_rad),
                iterations=iters,
                max_step_deg=max_step,
                reason="" if ok else f"未收敛(pos={pos_err_m*1000:.2f}mm, rot={math.degrees(rot_err_rad):.2f}deg)",
            )
            if ok:
                # Immediately return primary seed if step is smooth
                if idx == 0 and max_step <= self.workspace.ik_max_step_deg:
                    return cand
                if best is None or (not best.success) or (cand.max_step_deg < best.max_step_deg):
                    best = cand
                    if cand.max_step_deg <= self.workspace.ik_max_step_deg * 0.7:
                        return cand
            else:
                if best is None or (
                    not best.success
                    and (cand.pos_err_mm + 2.0 * cand.rot_err_deg)
                    < (best.pos_err_mm + 2.0 * best.rot_err_deg)
                ):
                    best = cand

        assert best is not None
        return best

    # ------------------------------------------------------------------
    # 5. Workspace & body-limit safety guards
    # ------------------------------------------------------------------
    def check_tcp_workspace(
        self,
        arm: str,
        tcp_pose6_mm_deg: Sequence[float],
        *,
        table_z_mm: Optional[float] = None,
    ) -> WorkspaceCheckResult:
        """Check whether target palm TCP pose lies inside the competition safety envelope."""
        x, y, z = float(tcp_pose6_mm_deg[0]), float(tcp_pose6_mm_deg[1]), float(tcp_pose6_mm_deg[2])
        box = self.workspace.arm_box(arm)
        if not (box.x_mm[0] <= x <= box.x_mm[1]):
            return WorkspaceCheckResult(False, f"{arm} TCP X={x:.1f}mm 超出安全区 {box.x_mm}")
        if not (box.y_mm[0] <= y <= box.y_mm[1]):
            return WorkspaceCheckResult(False, f"{arm} TCP Y={y:.1f}mm 超出安全区 {box.y_mm}")
        if not (box.z_mm[0] <= z <= box.z_mm[1]):
            return WorkspaceCheckResult(False, f"{arm} TCP Z={z:.1f}mm 超出安全区 {box.z_mm}")

        if table_z_mm is not None:
            z_floor = float(table_z_mm) + self.workspace.table_z_clearance_mm
            if z < z_floor:
                return WorkspaceCheckResult(
                    False,
                    f"{arm} TCP Z={z:.1f}mm 低于桌面安全底线 {z_floor:.1f}mm "
                    f"(table={table_z_mm:.1f} + clearance={self.workspace.table_z_clearance_mm:.1f})",
                )

        # Torso keepout cylinder check in XY plane
        r_xy = math.hypot(x, y)
        if r_xy < self.workspace.torso_keepout_radius_mm:
            return WorkspaceCheckResult(
                False,
                f"{arm} TCP 距躯干中心过近 (r={r_xy:.1f}mm < {self.workspace.torso_keepout_radius_mm:.1f}mm)",
            )
        return WorkspaceCheckResult(True, "")

    def check_body_target(
        self,
        *,
        hips_height_mm: Optional[float] = None,
        waist_yaw_deg: Optional[float] = None,
        head_q_deg: Optional[Sequence[float]] = None,
    ) -> WorkspaceCheckResult:
        if hips_height_mm is not None:
            lo, hi = self.workspace.hips_height_mm
            if not (lo <= float(hips_height_mm) <= hi):
                return WorkspaceCheckResult(False, f"hips_height={hips_height_mm:.1f}mm 超出安全区 [{lo}, {hi}]")
        if waist_yaw_deg is not None:
            lo, hi = self.workspace.waist_yaw_deg
            if not (lo <= float(waist_yaw_deg) <= hi):
                return WorkspaceCheckResult(False, f"waist_yaw={waist_yaw_deg:.1f}° 超出安全区 [{lo}, {hi}]")
        if head_q_deg is not None:
            if len(head_q_deg) != 2:
                return WorkspaceCheckResult(False, f"head_q 长度须为 2，当前 {len(head_q_deg)}")
            ylo, yhi = self.workspace.head_yaw_deg
            plo, phi = self.workspace.head_pitch_deg
            if not (ylo <= float(head_q_deg[0]) <= yhi):
                return WorkspaceCheckResult(False, f"head_yaw={head_q_deg[0]:.1f}° 超出安全区 [{ylo}, {yhi}]")
            if not (plo <= float(head_q_deg[1]) <= phi):
                return WorkspaceCheckResult(False, f"head_pitch={head_q_deg[1]:.1f}° 超出安全区 [{plo}, {phi}]")
        return WorkspaceCheckResult(True, "")
