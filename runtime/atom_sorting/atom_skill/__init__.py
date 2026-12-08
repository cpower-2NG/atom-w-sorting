# -*- coding: utf-8 -*-
"""Dobot Atom-W 桌面饮料瓶分拣赛事统一接口包 (atom_skill)。"""

from .calibration import CalibrationReport, calibrate_fixed_head_camera, solve_rigid_transform_kabsch
from .end_effector import DHGripperEffector, DexterousHandEffector, EndEffectorBase
from .kinematics import (
    AtomKinematics,
    IKResult,
    pose6d_mm_deg_to_se3,
    rot_to_rpy_deg,
    rpy_deg_to_rot,
    se3_to_pose6d_mm_deg,
)
from .motion_backend import (
    DryRunBackend,
    Mit1120Backend,
    MotionBackendBase,
    PosCtl1200Backend,
    RobotState,
    detect_live_firmware_backend,
)
from .perception import (
    CameraExtrinsics,
    CameraIntrinsics,
    DetectedObject,
    PerceptionPipeline,
    SceneSnapshot,
    TablePlane,
    fit_table_plane_ransac,
    ray_intersect_plane,
    robust_bbox_3d_cam,
    tag_bottles_in_baskets,
)
from .skill import ActionResult, AtomSkill

__all__ = [
    "ActionResult",
    "AtomKinematics",
    "AtomSkill",
    "CalibrationReport",
    "CameraExtrinsics",
    "CameraIntrinsics",
    "DHGripperEffector",
    "DetectedObject",
    "DexterousHandEffector",
    "DryRunBackend",
    "EndEffectorBase",
    "IKResult",
    "Mit1120Backend",
    "MotionBackendBase",
    "PerceptionPipeline",
    "PosCtl1200Backend",
    "RobotState",
    "SceneSnapshot",
    "TablePlane",
    "calibrate_fixed_head_camera",
    "detect_live_firmware_backend",
    "fit_table_plane_ransac",
    "pose6d_mm_deg_to_se3",
    "ray_intersect_plane",
    "robust_bbox_3d_cam",
    "rot_to_rpy_deg",
    "rpy_deg_to_rot",
    "se3_to_pose6d_mm_deg",
    "solve_rigid_transform_kabsch",
    "tag_bottles_in_baskets",
]
