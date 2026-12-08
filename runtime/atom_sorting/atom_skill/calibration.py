# -*- coding: utf-8 -*-
"""固定头姿 3D-3D 手眼标定核心算法（Kabsch / SVD 刚体配准，与手型解耦）。

原理：
1. 标定时机器人固定观察姿态（waist_q, head_yaw, head_pitch 锁定）；
2. 在腕部固定特征点（或手持 ArUco 标定块），采集 N >= 4 组非共面 3D 点对：
   - p_base_i (m): 由精确正运动学 FK 算出的腕部/特征点在 waist_pitch_Link 下的坐标；
   - p_cam_i  (m): 由头部 D455 对齐深度反投影算出的同一特征点在 D455 optical 下的坐标；
3. Kabsch (SVD) 求解最优刚体变换 T_base_cam，使 sum || R @ p_cam_i + t - p_base_i ||^2 最小；
4. 自动利用标定时的头/腰 FK 同步反解出 T_head_pitch_cam = inv(T_base_head_pitch) @ T_base_cam，
   实现「固定头姿零外参误差」与「后续动头/转腰动态补偿」双兼容；
5. 因为 D455 与双臂均刚性安装在 waist_pitch_Link 之上，升降 hips_height 变化时
   T_base_cam 严格不变！
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .kinematics import AtomKinematics, inv_se3


@dataclass
class CalibrationReport:
    T_base_cam: np.ndarray
    T_head_pitch_cam: np.ndarray
    per_point_err_mm: List[float]
    rmse_mm: float
    max_err_mm: float
    num_points: int


def solve_rigid_transform_kabsch(
    pts_cam_m: np.ndarray,
    pts_base_m: np.ndarray,
) -> Tuple[np.ndarray, List[float], float]:
    """Kabsch / SVD 求解 3D-3D 刚体变换 T_base_cam (4x4, m)。"""
    P = np.asarray(pts_cam_m, dtype=np.float64)
    Q = np.asarray(pts_base_m, dtype=np.float64)
    if P.shape != Q.shape or P.ndim != 2 or P.shape[1] != 3:
        raise ValueError(f"Expected (N, 3) point pairs, got {P.shape} and {Q.shape}")
    if P.shape[0] < 4:
        raise ValueError(f"Need at least 4 non-coplanar point pairs, got {P.shape[0]}")

    c_p = P.mean(axis=0)
    c_q = Q.mean(axis=0)
    P0 = P - c_p
    Q0 = Q - c_q

    H = P0.T @ Q0
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0.0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    t = c_q - R @ c_p

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t

    pred = (R @ P.T).T + t
    errs_mm = (np.linalg.norm(pred - Q, axis=1) * 1000.0).tolist()
    rmse_mm = float(math.sqrt(float(np.mean(np.square(errs_mm)))))
    return T, [round(e, 3) for e in errs_mm], round(rmse_mm, 3)


def calibrate_fixed_head_camera(
    pts_cam_m: Sequence[Sequence[float]],
    pts_base_m: Sequence[Sequence[float]],
    waist_deg: float = 0.0,
    head_yaw_deg: float = 0.0,
    head_pitch_deg: float = 34.0,
) -> CalibrationReport:
    """求解固定头姿 T_base_cam，并同步反解出头部连杆外参 T_head_pitch_cam。"""
    T_bc, errs_mm, rmse_mm = solve_rigid_transform_kabsch(
        np.asarray(pts_cam_m, dtype=np.float64),
        np.asarray(pts_base_m, dtype=np.float64),
    )
    T_bh = AtomKinematics.fk_head_pitch_se3(
        waist_q_rad=math.radians(waist_deg),
        head_yaw_rad=math.radians(head_yaw_deg),
        head_pitch_rad=math.radians(head_pitch_deg),
    )
    T_hc = inv_se3(T_bh) @ T_bc
    return CalibrationReport(
        T_base_cam=T_bc,
        T_head_pitch_cam=T_hc,
        per_point_err_mm=errs_mm,
        rmse_mm=rmse_mm,
        max_err_mm=round(max(errs_mm), 3),
        num_points=len(errs_mm),
    )


def format_calibration_yaml_dict(
    report: CalibrationReport,
    waist_deg: float,
    head_yaw_deg: float,
    head_pitch_deg: float,
    hips_height_mm: float,
    camera_serial: str = "",
    camera_resolution: Sequence[int] = (1280, 720),
) -> dict:
    def _mat(M: np.ndarray) -> List[List[float]]:
        return [[round(float(v), 7) for v in row] for row in M]

    return {
        "calibrated": True,
        "calibration_note": f"Calibrated with {report.num_points} 3D-3D pairs, RMSE={report.rmse_mm:.2f}mm",
        "observation_pose": {
            "waist_deg": float(waist_deg),
            "head_yaw_deg": float(head_yaw_deg),
            "head_pitch_deg": float(head_pitch_deg),
            "hips_height_mm": float(hips_height_mm),
        },
        "camera_serial": str(camera_serial),
        "camera_resolution": [int(camera_resolution[0]), int(camera_resolution[1])],
        "T_base_cam": _mat(report.T_base_cam),
        "T_head_pitch_cam": _mat(report.T_head_pitch_cam),
        "fine_offset": {"xyz_m": [0.0, 0.0, 0.0], "rpy_deg": [0.0, 0.0, 0.0]},
        "rmse_mm": float(report.rmse_mm),
        "max_err_mm": float(report.max_err_mm),
        "per_point_err_mm": list(report.per_point_err_mm),
    }
