"""Configuration loaders and SE(3) / Euler-angle utilities for atom_skill.

All pose vectors in Dobot Atom-W PosCtl use:
  - position: [x, y, z] in mm (or meters inside homogeneous matrices)
  - orientation: [rx, ry, rz] in deg, extrinsic XYZ / intrinsic ZYX:
        R = Rz(rz) @ Ry(ry) @ Rx(rx)
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

PACKAGE_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIBRATION_PATH = os.path.join(PACKAGE_DIR, "config", "robot_calibration.yaml")
DEFAULT_WORKSPACE_PATH = os.path.join(PACKAGE_DIR, "config", "workspace_limits.yaml")

# Fixed rotation from camera body frame (+X forward, +Y left, +Z up)
# to RealSense optical frame (+X right, +Y down, +Z forward):
#   p_body = R_BODY_OPT @ p_opt
#   x_body = +z_opt, y_body = -x_opt, z_body = -y_opt
R_BODY_FROM_OPTICAL = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)


def rot_x(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def rot_y(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def rot_z(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def rpy_deg_to_rot(rpy_deg: Sequence[float]) -> np.ndarray:
    """Convert [rx, ry, rz] in deg (extrinsic XYZ / intrinsic ZYX) to 3x3 R."""
    rx, ry, rz = [math.radians(float(v)) for v in rpy_deg]
    return rot_z(rz) @ rot_y(ry) @ rot_x(rx)


def rot_to_rpy_deg(R: np.ndarray) -> np.ndarray:
    """Convert 3x3 rotation matrix to [rx, ry, rz] in deg (extrinsic XYZ)."""
    sy = -float(R[2, 0])
    sy = max(-1.0, min(1.0, sy))
    ry = math.asin(sy)
    cy = math.cos(ry)
    if abs(cy) > 1e-7:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        rz = 0.0
    return np.degrees(np.array([rx, ry, rz], dtype=np.float64))


def make_transform(xyz_m: Sequence[float], rpy_deg: Sequence[float]) -> np.ndarray:
    """Build 4x4 SE(3) matrix from translation (m) and extrinsic XYZ rpy (deg)."""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rpy_deg_to_rot(rpy_deg)
    T[:3, 3] = [float(v) for v in xyz_m]
    return T


def pose6_mm_deg_to_transform(pose6: Sequence[float]) -> np.ndarray:
    """Convert PosCtl 6D pose [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg] to 4x4 SE(3) in meters."""
    if len(pose6) != 6:
        raise ValueError(f"Expected 6D pose [x,y,z,rx,ry,rz], got len={len(pose6)}")
    xyz_m = [float(pose6[0]) / 1000.0, float(pose6[1]) / 1000.0, float(pose6[2]) / 1000.0]
    return make_transform(xyz_m, pose6[3:6])


def transform_to_pose6_mm_deg(T: np.ndarray) -> List[float]:
    """Convert 4x4 SE(3) matrix (meters) to PosCtl [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]."""
    xyz_mm = T[:3, 3] * 1000.0
    rpy_deg = rot_to_rpy_deg(T[:3, :3])
    return [
        float(xyz_mm[0]),
        float(xyz_mm[1]),
        float(xyz_mm[2]),
        float(rpy_deg[0]),
        float(rpy_deg[1]),
        float(rpy_deg[2]),
    ]


def invert_transform(T: np.ndarray) -> np.ndarray:
    """Fast exact inverse of a 4x4 rigid SE(3) transform."""
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


@dataclass
class CameraMountConfig:
    serial: str = ""
    resolution: Tuple[int, int] = (1280, 720)
    fps: int = 30
    depth_scale_m: float = 0.001
    mount_xyz_m: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    mount_rpy_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    def T_parent_body(self) -> np.ndarray:
        return make_transform(self.mount_xyz_m, self.mount_rpy_deg)

    def T_parent_optical(self) -> np.ndarray:
        T = self.T_parent_body()
        T_opt = np.eye(4, dtype=np.float64)
        T_opt[:3, :3] = R_BODY_FROM_OPTICAL
        return T @ T_opt


@dataclass
class HandPresetsConfig:
    open_q: List[float] = field(default_factory=lambda: [3.05, 3.05, 3.05, 3.05, 0.92, 2.85])
    pregrasp_bottle_q: List[float] = field(
        default_factory=lambda: [3.05, 3.05, 3.05, 3.05, 0.88, 1.65]
    )
    grasp_bottle_q: List[float] = field(
        default_factory=lambda: [1.35, 1.35, 1.35, 1.35, 0.25, 1.65]
    )
    smooth_hz: float = 20.0
    motion_steps: int = 24
    thumb_stagger_steps: int = 8


@dataclass
class CalibrationConfig:
    robot_model: str
    hand_model: str
    head_d455: CameraMountConfig
    head_d455_calibrated: bool
    head_d455_rmse_mm: Optional[float]
    head_d455_runtime_offset_xyz_mm: Tuple[float, float, float]
    head_d455_runtime_offset_rpy_deg: Tuple[float, float, float]
    head_stereo_index: int
    head_stereo_resolution: Tuple[int, int]
    head_stereo_fps: int
    left_d405: CameraMountConfig
    right_d405: CameraMountConfig
    tcp_left_mm_deg: Tuple[float, float, float, float, float, float]
    tcp_right_mm_deg: Tuple[float, float, float, float, float, float]
    tcp_calibrated: bool
    tcp_rmse_mm: Optional[float]
    hand_presets: HandPresetsConfig
    source_path: str = ""
    head_d455_reproj_rmse_px: Optional[float] = None
    head_d455_obs_waist_q_deg: float = 0.0
    head_d455_obs_head_q_deg: Tuple[float, float] = (0.0, 34.0)
    tcp_left_calibrated: bool = False
    tcp_left_rmse_mm: Optional[float] = None
    tcp_right_calibrated: bool = False
    tcp_right_rmse_mm: Optional[float] = None
    # per-object grasp offsets relative to the (fixed) hand TCP: {object: {arm: {...mm}}}
    grasp_offsets: Dict[str, Dict[str, Any]] = field(default_factory=dict)

    def grasp_offset_mm(self, arm: str, object_name: str = "bottle_65mm") -> Optional[np.ndarray]:
        """Grasp offset (mm, wrist frame) of `object_name` for `arm`, or None if not calibrated."""
        entry = (self.grasp_offsets or {}).get(object_name, {}).get(arm)
        if not entry or not entry.get("calibrated", False):
            return None
        return np.array([float(v) for v in entry["offset_xyz_mm"]], dtype=np.float64)

    def T_wrist_tcp(self, arm: str) -> np.ndarray:
        if arm == "left":
            return pose6_mm_deg_to_transform(self.tcp_left_mm_deg)
        if arm == "right":
            return pose6_mm_deg_to_transform(self.tcp_right_mm_deg)
        raise ValueError(f"arm must be 'left' or 'right', got {arm!r}")

    def T_base_runtime_offset(self) -> np.ndarray:
        xyz_m = [v / 1000.0 for v in self.head_d455_runtime_offset_xyz_mm]
        return make_transform(xyz_m, self.head_d455_runtime_offset_rpy_deg)


@dataclass
class ArmWorkspaceBox:
    x_mm: Tuple[float, float]
    y_mm: Tuple[float, float]
    z_mm: Tuple[float, float]


@dataclass
class WorkspaceConfig:
    default_speed_ratio: List[float]
    default_accel_ratio: List[float]
    max_speed_ratio: List[float]
    max_accel_ratio: List[float]
    approach_speed_ratio: float
    ik_max_step_deg: float
    hips_height_mm: Tuple[float, float]
    waist_yaw_deg: Tuple[float, float]
    head_yaw_deg: Tuple[float, float]
    head_pitch_deg: Tuple[float, float]
    left_box: ArmWorkspaceBox
    right_box: ArmWorkspaceBox
    torso_keepout_radius_mm: float
    table_z_clearance_mm: float
    default_hips_height_mm: float
    default_waist_yaw_deg: float
    default_head_q_deg: Tuple[float, float]
    home_left_q_deg: List[float]
    home_right_q_deg: List[float]
    side_grasp_rpy_left_deg: Tuple[float, float, float]
    side_grasp_rpy_right_deg: Tuple[float, float, float]
    bottle_grasp_height_above_table_mm: float
    bottle_approach_offset_x_mm: float
    bottle_lift_delta_z_mm: float
    basket_drop_above_table_mm: float
    basket_release_above_table_mm: float
    relay_point_xy_mm: Tuple[float, float]
    cross_side_strategy: str
    default_rules: Dict[str, str]
    source_path: str = ""

    def arm_box(self, arm: str) -> ArmWorkspaceBox:
        if arm == "left":
            return self.left_box
        if arm == "right":
            return self.right_box
        raise ValueError(f"arm must be 'left' or 'right', got {arm!r}")


def _parse_cam_mount(data: Dict[str, Any], mount_key: str) -> CameraMountConfig:
    mount = data.get(mount_key, {})
    xyz = mount.get("xyz_m", [0.0, 0.0, 0.0])
    rpy = mount.get("rpy_deg", [0.0, 0.0, 0.0])
    res = data.get("resolution", [640, 480])
    return CameraMountConfig(
        serial=str(data.get("serial", "")),
        resolution=(int(res[0]), int(res[1])),
        fps=int(data.get("fps", 30)),
        depth_scale_m=float(data.get("depth_scale_m", 0.001)),
        mount_xyz_m=(float(xyz[0]), float(xyz[1]), float(xyz[2])),
        mount_rpy_deg=(float(rpy[0]), float(rpy[1]), float(rpy[2])),
    )


def load_calibration(path: str = DEFAULT_CALIBRATION_PATH) -> CalibrationConfig:
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    d455_raw = raw["head_d455"]
    rt_off = d455_raw.get("runtime_offset_base", {})
    rt_xyz = rt_off.get("xyz_mm", [0.0, 0.0, 0.0])
    rt_rpy = rt_off.get("rpy_deg", [0.0, 0.0, 0.0])

    stereo_raw = raw.get("head_stereo", {})
    wrist_raw = raw.get("wrist_cameras", {})
    tcp_raw = raw["tcp"]
    hp_raw = raw.get("hand_presets", {})

    def _tcp_tuple(side_dict: Dict[str, Any]) -> Tuple[float, float, float, float, float, float]:
        xyz = side_dict["xyz_mm"]
        rpy = side_dict.get("rpy_deg", [0.0, 0.0, 0.0])
        return (
            float(xyz[0]),
            float(xyz[1]),
            float(xyz[2]),
            float(rpy[0]),
            float(rpy[1]),
            float(rpy[2]),
        )

    s_res = stereo_raw.get("resolution", [2560, 720])
    obs_hq = d455_raw.get("calib_obs_head_q_deg", [0.0, 34.0])
    return CalibrationConfig(
        robot_model=str(raw.get("robot_model", "ATOM-W")),
        hand_model=str(raw.get("hand_model", "LinkerHand-O6")),
        head_d455=_parse_cam_mount(d455_raw, "mount_in_head_pitch"),
        head_d455_calibrated=bool(d455_raw.get("calibrated", False)),
        head_d455_rmse_mm=d455_raw.get("calibration_rmse_mm"),
        head_d455_reproj_rmse_px=d455_raw.get("calib_reproj_rmse_px"),
        head_d455_obs_waist_q_deg=float(d455_raw.get("calib_obs_waist_q_deg", 0.0)),
        head_d455_obs_head_q_deg=(float(obs_hq[0]), float(obs_hq[1])),
        head_d455_runtime_offset_xyz_mm=(float(rt_xyz[0]), float(rt_xyz[1]), float(rt_xyz[2])),
        head_d455_runtime_offset_rpy_deg=(float(rt_rpy[0]), float(rt_rpy[1]), float(rt_rpy[2])),
        head_stereo_index=int(stereo_raw.get("v4l2_index", 12)),
        head_stereo_resolution=(int(s_res[0]), int(s_res[1])),
        head_stereo_fps=int(stereo_raw.get("fps", 30)),
        left_d405=_parse_cam_mount(wrist_raw.get("left_d405", {}), "mount_in_wrist_yaw"),
        right_d405=_parse_cam_mount(wrist_raw.get("right_d405", {}), "mount_in_wrist_yaw"),
        tcp_left_mm_deg=_tcp_tuple(tcp_raw["left"]),
        tcp_right_mm_deg=_tcp_tuple(tcp_raw["right"]),
        tcp_calibrated=bool(tcp_raw.get("calibrated", False)),
        tcp_rmse_mm=tcp_raw.get("calibration_rmse_mm"),
        tcp_left_calibrated=bool(tcp_raw.get("left_calibrated", tcp_raw.get("calibrated", False))),
        tcp_left_rmse_mm=tcp_raw.get("left_rmse_mm"),
        tcp_right_calibrated=bool(tcp_raw.get("right_calibrated", tcp_raw.get("calibrated", False))),
        tcp_right_rmse_mm=tcp_raw.get("right_rmse_mm"),
        grasp_offsets=raw.get("grasp_offsets", {}) or {},
        hand_presets=HandPresetsConfig(
            open_q=[float(x) for x in hp_raw.get("open", [3.05, 3.05, 3.05, 3.05, 0.92, 2.85])],
            pregrasp_bottle_q=[
                float(x)
                for x in hp_raw.get("pregrasp_bottle", [3.05, 3.05, 3.05, 3.05, 0.88, 1.65])
            ],
            grasp_bottle_q=[
                float(x)
                for x in hp_raw.get("grasp_bottle", [1.35, 1.35, 1.35, 1.35, 0.25, 1.65])
            ],
            smooth_hz=float(hp_raw.get("smooth_hz", 20.0)),
            motion_steps=int(hp_raw.get("motion_steps", 24)),
            thumb_stagger_steps=int(hp_raw.get("thumb_stagger_steps", 8)),
        ),
        source_path=os.path.abspath(path),
    )


def load_workspace(path: str = DEFAULT_WORKSPACE_PATH) -> WorkspaceConfig:
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    ml = raw["motion_limits"]
    bl = raw["body_limits"]
    ws = raw["workspace_tcp"]
    ps = raw["poses"]
    so = raw["sorting"]

    def _pair(seq: Sequence[float]) -> Tuple[float, float]:
        return (float(seq[0]), float(seq[1]))

    def _box(d: Dict[str, Any]) -> ArmWorkspaceBox:
        return ArmWorkspaceBox(x_mm=_pair(d["x_mm"]), y_mm=_pair(d["y_mm"]), z_mm=_pair(d["z_mm"]))

    l_rpy = ps["side_grasp_rpy_deg"]["left"]
    r_rpy = ps["side_grasp_rpy_deg"]["right"]
    return WorkspaceConfig(
        default_speed_ratio=[float(x) for x in ml["default_speed_ratio"]],
        default_accel_ratio=[float(x) for x in ml["default_accel_ratio"]],
        max_speed_ratio=[float(x) for x in ml["max_speed_ratio"]],
        max_accel_ratio=[float(x) for x in ml["max_accel_ratio"]],
        approach_speed_ratio=float(ml["approach_speed_ratio"]),
        ik_max_step_deg=float(ml["ik_max_step_deg"]),
        hips_height_mm=_pair(bl["hips_height_mm"]),
        waist_yaw_deg=_pair(bl["waist_yaw_deg"]),
        head_yaw_deg=_pair(bl["head_yaw_deg"]),
        head_pitch_deg=_pair(bl["head_pitch_deg"]),
        left_box=_box(ws["left"]),
        right_box=_box(ws["right"]),
        torso_keepout_radius_mm=float(ws["torso_keepout_radius_mm"]),
        table_z_clearance_mm=float(ws["table_z_clearance_mm"]),
        default_hips_height_mm=float(ps["default_hips_height_mm"]),
        default_waist_yaw_deg=float(ps["default_waist_yaw_deg"]),
        default_head_q_deg=_pair(ps["default_head_q_deg"]),
        home_left_q_deg=[float(x) for x in ps["home_left_q_deg"]],
        home_right_q_deg=[float(x) for x in ps["home_right_q_deg"]],
        side_grasp_rpy_left_deg=(float(l_rpy[0]), float(l_rpy[1]), float(l_rpy[2])),
        side_grasp_rpy_right_deg=(float(r_rpy[0]), float(r_rpy[1]), float(r_rpy[2])),
        bottle_grasp_height_above_table_mm=float(so["bottle_grasp_height_above_table_mm"]),
        bottle_approach_offset_x_mm=float(so["bottle_approach_offset_x_mm"]),
        bottle_lift_delta_z_mm=float(so["bottle_lift_delta_z_mm"]),
        basket_drop_above_table_mm=float(so["basket_drop_above_table_mm"]),
        basket_release_above_table_mm=float(so["basket_release_above_table_mm"]),
        relay_point_xy_mm=_pair(so["relay_point_xy_mm"]),
        cross_side_strategy=str(so.get("cross_side_strategy", "waist_then_relay")),
        default_rules={str(k): str(v) for k, v in so.get("default_rules", {}).items()},
        source_path=os.path.abspath(path),
    )
