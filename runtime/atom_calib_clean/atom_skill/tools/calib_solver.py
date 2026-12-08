"""Core computer-vision and SE(3) solvers for Route A2 (and optional A1) calibration.

Zero hardware/DDS dependency — runs identically on Windows dev machines and PC2.

Pipeline (Route A2):
  Step 1 (Eye-to-Hand):
    2x2 ArUco board rigidly attached to hand back / wrist ->
    Capture 12-16 poses with fixed head_q/waist_q and rich multi-axis wrist rotations ->
    Multi-init closed-form (Shah 2013 AX=ZB + OpenCV Park/Daniilidis) ->
    Joint 12-DOF 2D corner reprojection Huber Bundle Adjustment ->
    Decouple into `mount_in_head_pitch` (lift-invariant & head-motion compatible).

  Step 2 (Palm Grasp TCP):
    Place real bottle at 3-5 desk positions ->
    Read front-surface 3D point from calibrated D455 RGB-D + exact horizontal cylinder
    radius offset -> bottle axis 3D point P_base_axis ->
    Manually move dexterous hand into stable grasp around bottle, record T_base_wrist ->
    Back-solve palm TCP p_wrist_palm = mean(inv(T_base_wrist_k) @ P_base_axis_k).
"""

from __future__ import annotations

import copy
import datetime as dt
import math
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares

from ..config_loader import (
    R_BODY_FROM_OPTICAL,
    invert_transform,
    make_transform,
    rot_to_rpy_deg,
)
from ..kinematics import AtomKinematics


# ------------------------------------------------------------------------------
# SE(3) / SO(3) utilities
# ------------------------------------------------------------------------------

def make_T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
    return T


def project_to_so3(M: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(np.asarray(M, dtype=np.float64))
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1.0
        R = U @ Vt
    return R


def rot_err_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    dR = R_a @ R_b.T
    c = max(-1.0, min(1.0, 0.5 * (float(np.trace(dR)) - 1.0)))
    return math.degrees(math.acos(c))


def se3_to_vec6(T: np.ndarray) -> np.ndarray:
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return np.concatenate([rvec.reshape(3), T[:3, 3].reshape(3)])


def vec6_to_se3(v: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(v[:3], dtype=np.float64).reshape(3, 1))
    return make_T(R, v[3:6])


# ------------------------------------------------------------------------------
# Board geometry & ArUco detection (OpenCV 4.1 -> 5.x compatible)
# ------------------------------------------------------------------------------

@dataclass(frozen=True)
class BoardSpec:
    """2x2 ArUco GridBoard (or single ArUco if len(marker_ids) == 1).

    Board coordinate frame:
      - Origin at geometric center of the board outer square
      - +X right, +Y up, +Z out of board toward camera
      - IDs order for 2x2: [top-left, top-right, bottom-left, bottom-right]
    """

    dict_name: str = "DICT_4X4_50"
    marker_ids: Tuple[int, ...] = (0, 1, 2, 3)
    marker_size_mm: float = 40.0
    separation_mm: float = 10.0

    def marker_corners_3d_m(self, marker_id: int) -> np.ndarray:
        """Return (4, 3) 3D corner coordinates in meters [TL, TR, BR, BL]."""
        if marker_id not in self.marker_ids:
            raise KeyError(f"marker_id {marker_id} not in board {self.marker_ids}")
        idx = self.marker_ids.index(marker_id)
        h = 0.5 * self.marker_size_mm / 1000.0
        if len(self.marker_ids) == 1:
            cx, cy = 0.0, 0.0
        elif len(self.marker_ids) == 4:
            hp = 0.5 * (self.marker_size_mm + self.separation_mm) / 1000.0
            centers = [(-hp, +hp), (+hp, +hp), (-hp, -hp), (+hp, -hp)]
            cx, cy = centers[idx]
        else:
            raise ValueError(f"Unsupported marker count: {len(self.marker_ids)}")
        return np.array(
            [
                [cx - h, cy + h, 0.0],  # TL
                [cx + h, cy + h, 0.0],  # TR
                [cx + h, cy - h, 0.0],  # BR
                [cx - h, cy - h, 0.0],  # BL
            ],
            dtype=np.float64,
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "dict_name": self.dict_name,
            "marker_ids": list(self.marker_ids),
            "marker_size_mm": float(self.marker_size_mm),
            "separation_mm": float(self.separation_mm),
        }

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "BoardSpec":
        return cls(
            dict_name=str(d.get("dict_name", "DICT_4X4_50")),
            marker_ids=tuple(int(x) for x in d.get("marker_ids", [0, 1, 2, 3])),
            marker_size_mm=float(d.get("marker_size_mm", 40.0)),
            separation_mm=float(d.get("separation_mm", 10.0)),
        )


@dataclass
class BoardDetection:
    detected_ids: List[int]
    obj_pts_m: np.ndarray   # (4*k, 3) float64
    img_pts_px: np.ndarray  # (4*k, 2) float64
    corners_by_id: Dict[int, np.ndarray] = field(default_factory=dict)

    @property
    def num_markers(self) -> int:
        return len(self.detected_ids)

    @property
    def num_corners(self) -> int:
        return int(len(self.img_pts_px))


def _get_aruco_dict(dict_name: str):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV aruco module missing (install opencv-contrib-python[-headless]).")
    dict_id = getattr(cv2.aruco, dict_name, None)
    if dict_id is None:
        raise ValueError(f"Unknown ArUco dictionary: {dict_name}")
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(dict_id)
    return cv2.aruco.Dictionary_get(dict_id)


def detect_board_corners(
    image: np.ndarray,
    board: BoardSpec,
    *,
    refine_subpix: bool = True,
) -> BoardDetection:
    """Detect all visible markers belonging to `board` with optional sub-pixel refinement."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    aruco_dict = _get_aruco_dict(board.dict_name)

    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        corners_list, ids, _ = detector.detectMarkers(gray)
    else:
        params = cv2.aruco.DetectorParameters_create()
        if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        corners_list, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=params)

    if ids is None or len(ids) == 0:
        return BoardDetection([], np.zeros((0, 3), dtype=np.float64), np.zeros((0, 2), dtype=np.float64), {})

    valid_set = set(board.marker_ids)
    best_by_id: Dict[int, np.ndarray] = {}
    for c_arr, mid_val in zip(corners_list, np.asarray(ids).reshape(-1)):
        mid = int(mid_val)
        if mid not in valid_set:
            continue
        pts = np.asarray(c_arr, dtype=np.float32).reshape(4, 2)
        if refine_subpix:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
            pts = cv2.cornerSubPix(gray, pts.reshape(-1, 1, 2), (5, 5), (-1, -1), criteria).reshape(4, 2)
        # If duplicate detection appears, keep larger area
        if mid not in best_by_id or cv2.contourArea(pts) > cv2.contourArea(best_by_id[mid].astype(np.float32)):
            best_by_id[mid] = pts.astype(np.float64)

    ordered_ids = [mid for mid in board.marker_ids if mid in best_by_id]
    if not ordered_ids:
        return BoardDetection([], np.zeros((0, 3), dtype=np.float64), np.zeros((0, 2), dtype=np.float64), {})

    obj_pts = np.vstack([board.marker_corners_3d_m(mid) for mid in ordered_ids])
    img_pts = np.vstack([best_by_id[mid] for mid in ordered_ids])
    return BoardDetection(ordered_ids, obj_pts, img_pts, best_by_id)


def estimate_board_pose_pnp(
    det: BoardDetection,
    K: np.ndarray,
    dist: Optional[np.ndarray] = None,
) -> Tuple[bool, np.ndarray, float]:
    """Estimate `T_cam_marker` from detected board corners using PnP.

    Returns (ok, T_cam_marker_4x4, reproj_rmse_px).
    """
    if det.num_corners < 4:
        return False, np.eye(4, dtype=np.float64), float("inf")
    K64 = np.asarray(K, dtype=np.float64).reshape(3, 3)
    d64 = np.zeros(5, dtype=np.float64) if dist is None else np.asarray(dist, dtype=np.float64).reshape(-1)

    obj = det.obj_pts_m.astype(np.float64)
    img = det.img_pts_px.astype(np.float64)

    if det.num_markers == 1 and hasattr(cv2, "SOLVEPNP_IPPE_SQUARE"):
        ok, rvec, tvec = cv2.solvePnP(obj, img, K64, d64, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    else:
        flag = cv2.SOLVEPNP_SQPNP if hasattr(cv2, "SOLVEPNP_SQPNP") else cv2.SOLVEPNP_EPNP
        ok, rvec, tvec = cv2.solvePnP(obj, img, K64, d64, flags=flag)
        if ok:
            ok, rvec, tvec = cv2.solvePnP(
                obj, img, K64, d64, rvec, tvec, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE
            )
    if not ok or float(tvec.reshape(3)[2]) <= 0.05:
        return False, np.eye(4, dtype=np.float64), float("inf")

    R, _ = cv2.Rodrigues(rvec)
    T = make_T(R, tvec.reshape(3))
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K64, d64)
    diff = proj.reshape(-1, 2) - img
    rmse = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))
    return True, T, rmse


# ------------------------------------------------------------------------------
# Pose excitation checker (guides operator during manual capture)
# ------------------------------------------------------------------------------

@dataclass
class ExcitationReport:
    num_poses: int
    max_rot_deg: float
    axis_spread_deg: Tuple[float, float, float]  # singular values of relative rotation matrix (deg)
    min_2nd_axis_deg: float
    pos_span_mm: Tuple[float, float, float]
    sufficient: bool
    hint: str


def evaluate_pose_excitation(T_base_wrist_list: Sequence[np.ndarray], *, rot_target: str = "手腕") -> ExcitationReport:
    """Assess whether captured poses have enough multi-axis rotation & position spread."""
    n = len(T_base_wrist_list)
    if n < 2:
        return ExcitationReport(
            num_poses=n,
            max_rot_deg=0.0,
            axis_spread_deg=(0.0, 0.0, 0.0),
            min_2nd_axis_deg=0.0,
            pos_span_mm=(0.0, 0.0, 0.0),
            sufficient=False,
            hint="继续采集：需要 12~16 组大转角姿态",
        )

    ts = np.array([T[:3, 3] for T in T_base_wrist_list], dtype=np.float64) * 1000.0
    span = tuple(float(v) for v in (np.max(ts, axis=0) - np.min(ts, axis=0)))

    # Relative rotation vectors w.r.t. mean rotation (base frame)
    R_mean = project_to_so3(np.sum([T[:3, :3] for T in T_base_wrist_list], axis=0))
    rvecs_deg = []
    for T in T_base_wrist_list:
        dR = T[:3, :3] @ R_mean.T
        rv, _ = cv2.Rodrigues(dR)
        rvecs_deg.append(np.degrees(rv.reshape(3)))
    rv_mat = np.array(rvecs_deg, dtype=np.float64)  # (N, 3)
    # RMS angular spread along the 3 principal rotation axes
    _, svals, _ = np.linalg.svd(rv_mat / math.sqrt(max(n, 1)), full_matrices=False)
    s3 = (float(svals[0]), float(svals[1]) if len(svals) > 1 else 0.0, float(svals[2]) if len(svals) > 2 else 0.0)

    max_rot = 0.0
    for i in range(n):
        for j in range(i + 1, n):
            max_rot = max(max_rot, rot_err_deg(T_base_wrist_list[i][:3, :3], T_base_wrist_list[j][:3, :3]))

    hints: List[str] = []
    if n < 12:
        hints.append(f"样本数 {n}/12 偏少")
    if s3[1] < 15.0:
        hints.append(f"双轴旋转激励不足！请大幅转动{rot_target}俯仰(pitch)与滚转(roll) ±30°~45°")
    elif s3[2] < 8.0:
        hints.append("第 3 旋转轴偏弱，建议补 2~3 组斜向扭腕姿态")
    if max(span) < 120.0:
        hints.append("平移范围偏窄，请在视野左/中/右/高/低分散摆位")

    sufficient = (n >= 12 and s3[1] >= 15.0 and max_rot >= 35.0)
    hint = "激励充足，可以开始求解！" if sufficient and not hints else "；".join(hints)
    return ExcitationReport(
        num_poses=n,
        max_rot_deg=max_rot,
        axis_spread_deg=s3,
        min_2nd_axis_deg=s3[1],
        pos_span_mm=span,
        sufficient=sufficient,
        hint=hint,
    )


# ------------------------------------------------------------------------------
# Step 1 Solver: Shah (2013) AX=ZB + OpenCV cross-check + 2D Reproj Huber BA
# ------------------------------------------------------------------------------

def solve_axzb_shah(
    T_A_list: Sequence[np.ndarray],
    T_B_list: Sequence[np.ndarray],
) -> Tuple[np.ndarray, np.ndarray]:
    """Pure-NumPy Shah (2013) Kronecker-product closed-form solver for A_i X = Z B_i.

    For Eye-to-Hand:
      A_i = T_base_wrist_i, B_i = T_cam_marker_i
      Returns (X = T_wrist_marker, Z = T_base_cam).
    """
    n = len(T_A_list)
    if n < 3:
        raise ValueError(f"Shah AX=ZB requires at least 3 poses, got {n}")
    K = np.zeros((9, 9), dtype=np.float64)
    for A, B in zip(T_A_list, T_B_list):
        K += np.kron(B[:3, :3], A[:3, :3])
    U, _, Vt = np.linalg.svd(K)
    Vz = U[:, 0].reshape((3, 3), order="F")
    Vx = Vt[0, :].reshape((3, 3), order="F")
    if np.linalg.det(Vx) < 0:
        Vx = -Vx
        Vz = -Vz
    Rx = project_to_so3(Vx)
    Rz = project_to_so3(Vz)

    M = np.zeros((3 * n, 6), dtype=np.float64)
    rhs = np.zeros(3 * n, dtype=np.float64)
    for i, (A, B) in enumerate(zip(T_A_list, T_B_list)):
        M[3 * i : 3 * i + 3, 0:3] = A[:3, :3]
        M[3 * i : 3 * i + 3, 3:6] = -np.eye(3)
        rhs[3 * i : 3 * i + 3] = Rz @ B[:3, 3] - A[:3, 3]
    sol, _, _, _ = np.linalg.lstsq(M, rhs, rcond=None)
    return make_T(Rx, sol[0:3]), make_T(Rz, sol[3:6])


def _mean_wrist_marker(
    T_base_wrist_list: Sequence[np.ndarray],
    T_cam_marker_list: Sequence[np.ndarray],
    T_base_cam: np.ndarray,
) -> np.ndarray:
    Ts = [invert_transform(T_bw) @ T_base_cam @ T_cm for T_bw, T_cm in zip(T_base_wrist_list, T_cam_marker_list)]
    t_mean = np.mean([T[:3, 3] for T in Ts], axis=0)
    R_mean = project_to_so3(np.sum([T[:3, :3] for T in Ts], axis=0))
    return make_T(R_mean, t_mean)


def _eval_reproj_rmse(
    T_base_wrist_list: Sequence[np.ndarray],
    detections: Sequence[BoardDetection],
    K: np.ndarray,
    dist: np.ndarray,
    T_base_cam: np.ndarray,
    T_wrist_marker: np.ndarray,
) -> Tuple[float, List[float]]:
    T_cam_base = invert_transform(T_base_cam)
    per_frame: List[float] = []
    sq_all: List[np.ndarray] = []
    for T_bw, det in zip(T_base_wrist_list, detections):
        T_cm = T_cam_base @ T_bw @ T_wrist_marker
        if T_cm[2, 3] <= 0.05:
            return float("inf"), [float("inf")] * len(detections)
        rvec, _ = cv2.Rodrigues(T_cm[:3, :3])
        tvec = T_cm[:3, 3].reshape(3, 1)
        proj, _ = cv2.projectPoints(det.obj_pts_m, rvec, tvec, K, dist)
        diff = proj.reshape(-1, 2) - det.img_pts_px
        sq = np.sum(diff * diff, axis=1)
        per_frame.append(float(np.sqrt(np.mean(sq))))
        sq_all.append(sq)
    total = float(np.sqrt(np.mean(np.concatenate(sq_all))))
    return total, per_frame


@dataclass
class HandEyeResult:
    T_base_cam: np.ndarray
    T_wrist_marker: np.ndarray
    mount_in_head_pitch_xyz_m: Tuple[float, float, float]
    mount_in_head_pitch_rpy_deg: Tuple[float, float, float]
    obs_waist_yaw_deg: float
    obs_head_q_deg: Tuple[float, float]
    reproj_rmse_px: float
    per_frame_reproj_px: List[float]
    consistency_trans_std_mm: float
    consistency_trans_max_mm: float
    consistency_rot_std_deg: float
    consistency_rot_max_deg: float
    used_indices: List[int]
    dropped_indices: List[int]
    init_method: str
    init_reproj_px: float
    excitation: ExcitationReport
    verdict: str  # "PASS" | "WARN" | "FAIL"
    verdict_reasons: List[str]


def solve_eye_to_hand_a2(
    kin: AtomKinematics,
    T_base_wrist_list: Sequence[np.ndarray],
    detections: Sequence[BoardDetection],
    K: np.ndarray,
    dist: Optional[np.ndarray],
    *,
    obs_waist_yaw_deg: float = 0.0,
    obs_head_q_deg: Sequence[float] = (0.0, 34.0),
    trim_outliers: bool = True,
    rot_target: str = "手腕",
    T_base_hp_list: Optional[Sequence[np.ndarray]] = None,
) -> HandEyeResult:
    """Solve Eye-to-Hand (T_base_cam, T_head_pitch_cam, T_wrist_marker) via
    multi-candidate closed-form init + 12-DOF 2D corner reprojection Huber BA.

    `rot_target` only affects the operator-facing excitation hint text.

    `T_base_hp_list` (optional): per-frame base->head_pitch_link transforms built from the *measured*
    waist/head angles of each frame (`kin.T_waist_head_pitch(waist_i, head_i)`). When given, the
    equation is expressed in the head_pitch frame (A_i = T_base_hp_i^-1 · T_base_wrist_i), so the
    waist and head may move between frames (e.g. a damped waist dragged along while posing the arm
    by hand). `T_base_cam` is then reported at the reference `(obs_waist_yaw_deg, obs_head_q_deg)`.
    """
    n_total = len(T_base_wrist_list)
    if n_total != len(detections):
        raise ValueError("T_base_wrist_list and detections length mismatch")
    if n_total < 4:
        raise ValueError(f"Need at least 4 valid frames for Eye-to-Hand calibration, got {n_total}")

    K64 = np.asarray(K, dtype=np.float64).reshape(3, 3)
    d64 = np.zeros(5, dtype=np.float64) if dist is None else np.asarray(dist, dtype=np.float64).reshape(-1)

    in_hp_frame = T_base_hp_list is not None
    if in_hp_frame:
        if len(T_base_hp_list) != n_total:
            raise ValueError("T_base_hp_list and T_base_wrist_list length mismatch")
        A_list = [
            invert_transform(np.asarray(W, dtype=np.float64)) @ np.asarray(T_bw, dtype=np.float64)
            for W, T_bw in zip(T_base_hp_list, T_base_wrist_list)
        ]
    else:
        A_list = [np.asarray(T_bw, dtype=np.float64) for T_bw in T_base_wrist_list]

    # Estimate per-frame PnP for closed-form initializers & consistency check
    pnp_indices: List[int] = []
    T_bw_valid: List[np.ndarray] = []
    T_cm_valid: List[np.ndarray] = []
    det_valid: List[BoardDetection] = []
    dropped: List[int] = []
    for idx, (T_bw, det) in enumerate(zip(A_list, detections)):
        ok, T_cm, pnp_err = estimate_board_pose_pnp(det, K64, d64)
        if not ok or pnp_err > 15.0:
            dropped.append(idx)
            continue
        pnp_indices.append(idx)
        T_bw_valid.append(np.asarray(T_bw, dtype=np.float64))
        T_cm_valid.append(T_cm)
        det_valid.append(det)

    if len(pnp_indices) < 4:
        raise RuntimeError(f"Too few frames passed PnP sanity check ({len(pnp_indices)}/{n_total}).")

    def _pick_best_init(
        T_bws: Sequence[np.ndarray], T_cms: Sequence[np.ndarray], dets: Sequence[BoardDetection]
    ) -> Tuple[str, np.ndarray, np.ndarray, float]:
        candidates: List[Tuple[str, np.ndarray, np.ndarray]] = []
        # 1. Pure-NumPy Shah (2013) AX=ZB
        try:
            T_wm_s, T_bc_s = solve_axzb_shah(T_bws, T_cms)
            candidates.append(("SHAH", T_bc_s, T_wm_s))
        except Exception:
            pass
        # 2. OpenCV calibrateHandEye (Eye-to-Hand: invert ONLY T_base_wrist!)
        R_wb = [invert_transform(T)[:3, :3] for T in T_bws]
        t_wb = [invert_transform(T)[:3, 3].reshape(3, 1) for T in T_bws]
        R_cm = [T[:3, :3] for T in T_cms]
        t_cm = [T[:3, 3].reshape(3, 1) for T in T_cms]
        for name, method in (
            ("PARK", cv2.CALIB_HAND_EYE_PARK),
            ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
            ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
        ):
            try:
                R_bc, t_bc = cv2.calibrateHandEye(R_wb, t_wb, R_cm, t_cm, method=method)
                T_bc = make_T(R_bc, t_bc)
                T_wm = _mean_wrist_marker(T_bws, T_cms, T_bc)
                candidates.append((name, T_bc, T_wm))
            except Exception:
                pass

        best = None
        for name, T_bc, T_wm in candidates:
            rmse, _ = _eval_reproj_rmse(T_bws, dets, K64, d64, T_bc, T_wm)
            if best is None or rmse < best[3]:
                best = (name, T_bc, T_wm, rmse)
        if best is None or not math.isfinite(best[3]):
            # Fallback to nominal head_d455 prior from config + averaged T_wrist_marker
            T_bc0 = kin.T_waist_head_d455_optical(obs_waist_yaw_deg, obs_head_q_deg)
            if in_hp_frame:
                T_bc0 = invert_transform(kin.T_waist_head_pitch(obs_waist_yaw_deg, obs_head_q_deg)) @ T_bc0
            T_wm0 = _mean_wrist_marker(T_bws, T_cms, T_bc0)
            rmse0, _ = _eval_reproj_rmse(T_bws, dets, K64, d64, T_bc0, T_wm0)
            return ("PRIOR", T_bc0, T_wm0, rmse0)
        return best

    def _run_ba(
        T_bws: Sequence[np.ndarray],
        dets: Sequence[BoardDetection],
        T_bc_init: np.ndarray,
        T_wm_init: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, float, List[float]]:
        x0 = np.concatenate([se3_to_vec6(invert_transform(T_bc_init)), se3_to_vec6(T_wm_init)])

        def residuals(x: np.ndarray) -> np.ndarray:
            T_cb = vec6_to_se3(x[0:6])
            T_wm = vec6_to_se3(x[6:12])
            chunks = []
            for T_bw, det in zip(T_bws, dets):
                T_cm = T_cb @ T_bw @ T_wm
                rvec, _ = cv2.Rodrigues(T_cm[:3, :3])
                tvec = T_cm[:3, 3].reshape(3, 1)
                proj, _ = cv2.projectPoints(det.obj_pts_m, rvec, tvec, K64, d64)
                chunks.append((proj.reshape(-1, 2) - det.img_pts_px).reshape(-1))
            return np.concatenate(chunks)

        res = least_squares(residuals, x0, method="trf", loss="huber", f_scale=1.5, max_nfev=250)
        T_bc_opt = invert_transform(vec6_to_se3(res.x[0:6]))
        T_wm_opt = vec6_to_se3(res.x[6:12])
        rmse, per_f = _eval_reproj_rmse(T_bws, dets, K64, d64, T_bc_opt, T_wm_opt)
        return T_bc_opt, T_wm_opt, rmse, per_f

    init_name, T_bc0, T_wm0, init_rmse = _pick_best_init(T_bw_valid, T_cm_valid, det_valid)
    T_bc, T_wm, rmse_px, per_frame_px = _run_ba(T_bw_valid, det_valid, T_bc0, T_wm0)

    used_indices = list(pnp_indices)
    # 1-pass outlier trim if any single frame is a clear bad capture
    if trim_outliers and len(used_indices) >= 10:
        med = float(np.median(per_frame_px))
        thresh = max(3.5, 2.5 * med)
        keep_mask = [e <= thresh for e in per_frame_px]
        if not all(keep_mask) and sum(keep_mask) >= 8:
            for k, keep in enumerate(keep_mask):
                if not keep:
                    dropped.append(used_indices[k])
            used_indices = [used_indices[k] for k, keep in enumerate(keep_mask) if keep]
            T_bw_valid = [T_bw_valid[k] for k, keep in enumerate(keep_mask) if keep]
            T_cm_valid = [T_cm_valid[k] for k, keep in enumerate(keep_mask) if keep]
            det_valid = [det_valid[k] for k, keep in enumerate(keep_mask) if keep]
            T_bc, T_wm, rmse_px, per_frame_px = _run_ba(T_bw_valid, det_valid, T_bc, T_wm)

    # Frame-to-frame consistency of implied T_wrist_marker_i against BA T_wm
    t_diffs_mm = []
    r_diffs_deg = []
    for T_bw, T_cm in zip(T_bw_valid, T_cm_valid):
        T_wm_i = invert_transform(T_bw) @ T_bc @ T_cm
        t_diffs_mm.append(float(np.linalg.norm(T_wm_i[:3, 3] - T_wm[:3, 3]) * 1000.0))
        r_diffs_deg.append(rot_err_deg(T_wm_i[:3, :3], T_wm[:3, :3]))
    cons_t_std = float(np.sqrt(np.mean(np.square(t_diffs_mm))))
    cons_t_max = float(np.max(t_diffs_mm))
    cons_r_std = float(np.sqrt(np.mean(np.square(r_diffs_deg))))
    cons_r_max = float(np.max(r_diffs_deg))

    # Decouple into head_pitch_link camera mount (lift-invariant & head-motion compatible)
    if in_hp_frame:
        mount_xyz_m, mount_rpy_deg = _optical_in_hp_to_mount(T_bc)
        T_bc_report = kin.T_waist_head_pitch(obs_waist_yaw_deg, obs_head_q_deg) @ T_bc
    else:
        mount_xyz_m, mount_rpy_deg = decouple_head_pitch_cam(kin, T_bc, obs_waist_yaw_deg, obs_head_q_deg)
        T_bc_report = T_bc
    excitation = evaluate_pose_excitation(T_bw_valid, rot_target=rot_target)

    # Acceptance verdict
    reasons: List[str] = []
    verdict = "PASS"
    if rmse_px > 2.5:
        verdict = "FAIL"
        reasons.append(f"重投影误差过高 ({rmse_px:.2f} px > 2.5 px)")
    elif rmse_px > 1.5:
        verdict = "WARN"
        reasons.append(f"重投影误差偏高 ({rmse_px:.2f} px，若 D455 画面偏糊可接受，建议核验)")
    if not excitation.sufficient:
        if verdict == "PASS":
            verdict = "WARN"
        reasons.append(f"姿态激励不足: {excitation.hint}")
    # Sanity check physical distance of camera from head_pitch_link (should be ~0.03-0.30 m)
    mount_dist_m = float(np.linalg.norm(mount_xyz_m))
    if not (0.01 <= mount_dist_m <= 0.35):
        verdict = "FAIL"
        reasons.append(f"反解的相机相对 head_pitch_link 距离异常 ({mount_dist_m*1000:.1f} mm，正常约 50~200 mm)")
    if not reasons:
        reasons.append("重投影误差、旋转激励与物理安装范围均正常")

    return HandEyeResult(
        T_base_cam=T_bc_report,
        T_wrist_marker=T_wm,
        mount_in_head_pitch_xyz_m=mount_xyz_m,
        mount_in_head_pitch_rpy_deg=mount_rpy_deg,
        obs_waist_yaw_deg=float(obs_waist_yaw_deg),
        obs_head_q_deg=(float(obs_head_q_deg[0]), float(obs_head_q_deg[1])),
        reproj_rmse_px=rmse_px,
        per_frame_reproj_px=per_frame_px,
        consistency_trans_std_mm=cons_t_std,
        consistency_trans_max_mm=cons_t_max,
        consistency_rot_std_deg=cons_r_std,
        consistency_rot_max_deg=cons_r_max,
        used_indices=used_indices,
        dropped_indices=sorted(dropped),
        init_method=init_name,
        init_reproj_px=init_rmse,
        excitation=excitation,
        verdict=verdict,
        verdict_reasons=reasons,
    )


def decouple_head_pitch_cam(
    kin: AtomKinematics,
    T_base_cam_optical: np.ndarray,
    obs_waist_yaw_deg: float,
    obs_head_q_deg: Sequence[float],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Convert `T_base_cam_optical` at fixed `(obs_waist_yaw_deg, obs_head_q_deg)` into
    `(mount_xyz_m, mount_rpy_deg)` of the camera body frame in `head_pitch_link`.

    Exact inverse of `CameraMountConfig.T_parent_optical()`.
    """
    T_base_hp = kin.T_waist_head_pitch(obs_waist_yaw_deg, obs_head_q_deg)
    return _optical_in_hp_to_mount(invert_transform(T_base_hp) @ T_base_cam_optical)


def _optical_in_hp_to_mount(
    T_hp_opt: np.ndarray,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Convert a camera-optical pose expressed in head_pitch_link into body-frame `(mount_xyz_m, mount_rpy_deg)`."""
    T_opt_to_body = np.eye(4, dtype=np.float64)
    T_opt_to_body[:3, :3] = R_BODY_FROM_OPTICAL.T
    T_hp_body = T_hp_opt @ T_opt_to_body
    xyz = tuple(float(v) for v in T_hp_body[:3, 3])
    rpy = tuple(float(v) for v in rot_to_rpy_deg(T_hp_body[:3, :3]))
    return xyz, rpy


# ------------------------------------------------------------------------------
# Step 2 Solver (Route A2): Real-bottle visual center -> Palm Grasp TCP
# ------------------------------------------------------------------------------

def pixel_depth_to_cam_point_m(
    u: float,
    v: float,
    depth_m: float,
    K: np.ndarray,
    dist: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Back-project pixel (u, v) + metric depth (m) to camera optical 3D point (m)."""
    K64 = np.asarray(K, dtype=np.float64).reshape(3, 3)
    if dist is not None and np.any(np.abs(dist) > 1e-9):
        pt = np.array([[[float(u), float(v)]]], dtype=np.float64)
        undist = cv2.undistortPoints(pt, K64, np.asarray(dist, dtype=np.float64).reshape(-1)).reshape(2)
        xn, yn = float(undist[0]), float(undist[1])
    else:
        xn = (float(u) - float(K64[0, 2])) / float(K64[0, 0])
        yn = (float(v) - float(K64[1, 2])) / float(K64[1, 1])
    return np.array([xn * float(depth_m), yn * float(depth_m), float(depth_m)], dtype=np.float64)


def robust_patch_depth_m(
    depth_m_img: np.ndarray,
    u: int,
    v: int,
    half_win: int = 5,
    min_m: float = 0.20,
    max_m: float = 2.00,
) -> Optional[float]:
    """Compute robust lower-quartile/median depth (m) in a patch around (u, v)."""
    h, w = depth_m_img.shape[:2]
    x0, x1 = max(0, int(u) - half_win), min(w, int(u) + half_win + 1)
    y0, y1 = max(0, int(v) - half_win), min(h, int(v) + half_win + 1)
    patch = depth_m_img[y0:y1, x0:x1].reshape(-1)
    valid = patch[np.isfinite(patch) & (patch >= min_m) & (patch <= max_m)]
    if valid.size < 5:
        return None
    # Use 35th percentile to reject background leakage behind cylindrical bottle edges
    return float(np.percentile(valid, 35))


def surface_point_to_bottle_axis_base_m(
    p_cam_surface_m: Sequence[float],
    T_base_cam: np.ndarray,
    bottle_radius_mm: float = 32.5,
) -> np.ndarray:
    """Transform front-surface 3D point on an upright cylinder into its base-frame
    centerline point by offsetting horizontally (+R) along the XY camera viewing ray.

    Avoids the common downward-Z bias caused by adding R along the tilted optical +Z ray.
    """
    p_h = np.array([float(p_cam_surface_m[0]), float(p_cam_surface_m[1]), float(p_cam_surface_m[2]), 1.0])
    p_surf = (T_base_cam @ p_h)[:3]
    cam_pos = T_base_cam[:3, 3]
    ray_xy = p_surf[:2] - cam_pos[:2]
    norm_xy = float(np.linalg.norm(ray_xy))
    if norm_xy < 1e-6:
        return p_surf.copy()
    u_xy = ray_xy / norm_xy
    r_m = float(bottle_radius_mm) / 1000.0
    return np.array([p_surf[0] + r_m * u_xy[0], p_surf[1] + r_m * u_xy[1], p_surf[2]], dtype=np.float64)


def backproject_depth_roi_m(
    depth_m_img: np.ndarray,
    K: np.ndarray,
    dist: Optional[np.ndarray],
    u0: int,
    u1: int,
    v0: int,
    v1: int,
) -> np.ndarray:
    """Back-project a depth-image ROI (aligned to color) to camera-optical 3D points (m), valid pixels only."""
    K64 = np.asarray(K, dtype=np.float64).reshape(3, 3)
    d64 = None
    if dist is not None and np.any(np.abs(np.asarray(dist, dtype=np.float64)) > 1e-9):
        d64 = np.asarray(dist, dtype=np.float64).reshape(-1)
    dep = np.asarray(depth_m_img, dtype=np.float64)[max(0, v0):v1, max(0, u0):u1]
    if dep.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    ys, xs = np.mgrid[max(0, v0):v1, max(0, u0):u1]
    z = dep.reshape(-1)
    valid = np.isfinite(z) & (z > 0.20) & (z < 2.00)
    if not np.any(valid):
        return np.zeros((0, 3), dtype=np.float64)
    pix = np.stack([xs.reshape(-1)[valid], ys.reshape(-1)[valid]], axis=1).astype(np.float64).reshape(-1, 1, 2)
    und = cv2.undistortPoints(pix, K64, d64, P=K64).reshape(-1, 2) if d64 is not None else pix.reshape(-1, 2)
    zv = z[valid]
    xn = (und[:, 0] - K64[0, 2]) / K64[0, 0]
    yn = (und[:, 1] - K64[1, 2]) / K64[1, 1]
    return np.stack([xn * zv, yn * zv, zv], axis=1)


def bottle_axis_from_depth(
    depth_m_img: np.ndarray,
    K: np.ndarray,
    dist: Optional[np.ndarray],
    T_base_cam: np.ndarray,
    u: int,
    v: int,
    *,
    bottle_radius_mm: float = 32.5,
    grasp_height_mm: Optional[float] = 80.0,
    click_depth_m: Optional[float] = None,
) -> Tuple[Optional[np.ndarray], Dict[str, Any]]:
    """Locate the centreline of an upright bottle from the aligned depth image around a click on it.

    The click only seeds the region of interest; the estimate itself comes from the depth cloud, so
    it does not matter whether the operator clicked a little high/low or left/right of the centre:
      * lateral centre = midpoint of the bottle silhouette in a height band around the grasp height,
      * depth         = nearest visible surface point + bottle radius along the horizontal viewing ray,
      * height        = table plane next to the bottle + `grasp_height_mm` (None = use the click height).
    Falls back to the plain "click + radius offset" estimate if the silhouette or the table cannot be
    measured, and reports what it did in `info`.
    """
    K64 = np.asarray(K, dtype=np.float64).reshape(3, 3)
    T = np.asarray(T_base_cam, dtype=np.float64)
    R = float(bottle_radius_mm) / 1000.0
    info: Dict[str, Any] = {"method": "click", "table_found": False}

    if click_depth_m is None:
        click_depth_m = robust_patch_depth_m(depth_m_img, u, v, half_win=5)
    if click_depth_m is None:
        info["error"] = "no depth at click"
        return None, info
    p_c = (T @ np.append(pixel_depth_to_cam_point_m(u, v, float(click_depth_m), K64, dist), 1.0))[:3]

    cam_b = T[:3, 3]
    d_h = p_c[:2] - cam_b[:2]
    n_h = float(np.linalg.norm(d_h))
    if n_h < 1e-6:
        info["error"] = "bottle below camera"
        return None, info
    d_h = d_h / n_h
    lat = np.array([-d_h[1], d_h[0]])

    def _axis(s_depth: float, t_lat: float, z_rel: float) -> np.ndarray:
        return np.array(
            [p_c[0] + d_h[0] * s_depth + lat[0] * t_lat, p_c[1] + d_h[1] * s_depth + lat[1] * t_lat, p_c[2] + z_rel]
        )

    # --- table plane beside the bottle (same depth, outside the bottle silhouette): lowest visible surface there
    h_img, w_img = np.asarray(depth_m_img).shape[:2]
    pts_cam = backproject_depth_roi_m(depth_m_img, K64, dist, u - 140, u + 140, v - 70, v + 120)
    if len(pts_cam) == 0:
        info["error"] = "no depth in region"
        return None, info
    P = pts_cam @ T[:3, :3].T + T[:3, 3]
    rel = P - p_c
    s = rel[:, :2] @ d_h
    t = rel[:, :2] @ lat
    z = rel[:, 2]
    z_table_rel: Optional[float] = None
    side = (np.abs(t) > R + 0.022) & (np.abs(t) < R + 0.100) & (s > -0.045) & (s < 0.075)
    if int(side.sum()) >= 40:
        z_side = z[side]
        z_low = float(np.percentile(z_side, 25))
        near_low = z_side[z_side < z_low + 0.010]
        if len(near_low) >= 20:
            z_table_rel = float(np.median(near_low))
            info["table_found"] = True

    if grasp_height_mm is not None and z_table_rel is not None:
        z_g = z_table_rel + float(grasp_height_mm) / 1000.0
        info["grasp_height_above_table_mm"] = float(grasp_height_mm)
    else:
        z_g = 0.0  # click height
        info["grasp_height_above_table_mm"] = None
    info["click_above_table_mm"] = None if z_table_rel is None else round(-z_table_rel * 1000.0, 1)

    # --- bottle silhouette in a height band around the grasp height
    band = (np.abs(t) < R + 0.018) & (s > -0.050) & (s < 0.045) & (np.abs(z - z_g) < 0.022)
    if z_table_rel is not None:
        band &= z > z_table_rel + 0.010
    s_axis, t_center = R, 0.0
    if int(band.sum()) >= 30:
        t_lo, t_hi = float(np.percentile(t[band], 1.5)), float(np.percentile(t[band], 98.5))
        s_min = float(np.percentile(s[band], 1.5))
        width = t_hi - t_lo
        info["silhouette_width_mm"] = round(width * 1000.0, 1)
        info["silhouette_points"] = int(band.sum())
        # A believable silhouette spans about the bottle diameter; otherwise trust the click + radius only.
        if 1.75 * R <= width <= 2.35 * R:  # ~65 mm for the Ø65 bottle; a truncated silhouette would bias the centre
            t_center = 0.5 * (t_lo + t_hi)
            s_axis = s_min + R
            info["method"] = "silhouette"
            info["lateral_shift_mm"] = round(t_center * 1000.0, 1)
            info["depth_shift_mm"] = round(s_min * 1000.0, 1)
    p_axis = _axis(s_axis, t_center, z_g)
    info["axis_base_mm"] = [round(float(x) * 1000.0, 1) for x in p_axis]
    return p_axis, info


def table_height_around_click_m(
    depth_m_img: np.ndarray,
    K: np.ndarray,
    dist: Optional[np.ndarray],
    T_base_cam: np.ndarray,
    u: int,
    v: int,
) -> Tuple[Optional[float], int]:
    """Height (base z) of the dominant horizontal surface around a click: the mode of the point-cloud
    heights, so the table wins even if part of the region is a (possibly see-through) object or floor."""
    T = np.asarray(T_base_cam, dtype=np.float64)
    pts_cam = backproject_depth_roi_m(depth_m_img, K, dist, u - 110, u + 110, v - 45, v + 70)
    if len(pts_cam) < 50:
        return None, len(pts_cam)
    P = pts_cam @ T[:3, :3].T + T[:3, 3]
    z = P[:, 2]
    lo, hi = float(z.min()), float(z.max())
    edges = np.arange(lo, hi + 0.005, 0.005)
    hist, edges = np.histogram(z, edges)
    k = int(np.argmax(hist))
    sel = z[(z >= edges[k] - 0.003) & (z <= edges[k + 1] + 0.003)]
    return float(np.median(sel)), int(len(sel))


def bottle_axis_from_base_click(
    depth_m_img: np.ndarray,
    K: np.ndarray,
    dist: Optional[np.ndarray],
    T_base_cam: np.ndarray,
    u: int,
    v: int,
    *,
    bottle_radius_mm: float = 32.5,
    grasp_height_mm: float = 80.0,
    click_depth_m: Optional[float] = None,
    bgr: Optional[np.ndarray] = None,
    lateral_snap: bool = False,
) -> Tuple[Optional[np.ndarray], Dict[str, Any]]:
    """Bottle axis from a click on (or just above) the FRONT EDGE of the bottle base.

    Needs no depth on the bottle itself (translucent PET bottles give none): the table height comes
    from the dominant surface around the click. The click is then snapped down its column to the first
    row that lies on the table plane (depth) and is table-coloured (when `bgr` is given) - the true
    base edge, however high on the bottle was clicked. The click ray through that edge pixel is
    intersected with the plane and the axis is put one bottle radius behind the edge along the
    horizontal viewing direction. Lateral accuracy is the click's (about 1 mm per pixel); the optional
    `lateral_snap` is off because a body-centre taken higher up is biased by the axis' image lean.
    The TCP point is reported `grasp_height_mm` above the table.
    """
    K64 = np.asarray(K, dtype=np.float64).reshape(3, 3)
    T = np.asarray(T_base_cam, dtype=np.float64)
    dep = np.asarray(depth_m_img, dtype=np.float64)
    h_img, w_img = dep.shape[:2]
    R = float(bottle_radius_mm) / 1000.0
    info: Dict[str, Any] = {"method": "base_click", "click_px": [int(u), int(v)]}
    cam_b = T[:3, 3]

    def _ray(pu: float, pv: float) -> np.ndarray:
        d = pixel_depth_to_cam_point_m(pu, pv, 1.0, K64, dist)
        return d / float(np.linalg.norm(d))

    z_table, n_tab = table_height_around_click_m(dep, K64, dist, T, u, v)
    info["table_points"] = n_tab
    if z_table is None or n_tab < 40:
        info["error"] = "瓶子周围没找到足够的桌面深度点"
        return None, info

    def _plane_depth(pu: float, pv: float) -> Optional[float]:
        dc = _ray(pu, pv)
        if (T[:3, :3] @ dc)[2] >= -0.15:
            return None
        t = (z_table - cam_b[2]) / float((T[:3, :3] @ dc)[2])
        return float(t * dc[2])

    def _hsv_med(pu: int, pv: int) -> Tuple[float, float]:
        p0, p1 = max(0, pv - 1), min(h_img, pv + 2)
        q0, q1 = max(0, pu - 1), min(w_img, pu + 2)
        hsv = cv2.cvtColor(np.asarray(bgr)[p0:p1, q0:q1], cv2.COLOR_BGR2HSV)
        return float(np.median(hsv[..., 1])), float(np.median(hsv[..., 2]))

    def _is_table(pv: int) -> bool:
        if pv >= h_img:
            return False
        zm = robust_patch_depth_m(dep, u, pv, half_win=1)
        zp = _plane_depth(u, pv)
        if zp is None:
            return False
        if bgr is None:
            return zm is not None and abs(zm - zp) <= 0.006
        s, vv = _hsv_med(u, pv)  # white table, also in its own shadow; not a coloured/dark object
        if not (s < 64.0 and vv > 90.0):
            return False
        # table-coloured: depth may be on the plane or missing (stereo shadow next to an object), but
        # must not be a real echo in front of the table
        return zm is None or abs(zm - zp) <= 0.006

    # --- snap the click onto the object -> table transition (the true base edge), from either side
    u_edge = int(u)
    v_edge = int(v)
    if _is_table(int(v)):
        # clicked on the table below the edge: walk up to the first row that starts >=3 non-table rows
        for pv in range(int(v) - 1, max(2, int(v) - 70), -1):
            if all(not _is_table(pv - k) for k in range(3)):
                v_edge = pv
                break
    else:
        for pv in range(int(v), min(h_img, int(v) + 70)):
            if _is_table(pv):
                v_edge = max(int(v), pv - 1)
                break
    info["snap_rows"] = int(v_edge - v)
    info["edge_px"] = [int(u_edge), int(v_edge)]
    if v_edge == int(v) and not _is_table(int(v)) and not _is_table(min(h_img - 1, int(v) + 1)):
        info["warning"] = "点击处上下 70 像素内没找到物体->桌面的跳变，直接使用点击行（请点在瓶底附近）"
    if lateral_snap and bgr is not None and v_edge >= 16 and 1 <= u < w_img - 1:
        # optional lateral centring (off by default: the bottle axis leans in the image, so a body
        # centre taken higher up is biased by several px) on the coloured object run a little above the
        # base edge (the silhouette narrows right at the contact line, so sample a few rows higher up)
        rows = slice(int(v_edge) - 14, int(v_edge) - 8)
        hsv = cv2.cvtColor(np.asarray(bgr)[rows], cv2.COLOR_BGR2HSV)
        obj = (np.median(hsv[..., 1], axis=0) >= 64.0) | (np.median(hsv[..., 2], axis=0) <= 90.0)
        zp0 = _plane_depth(u, int(v_edge) - 11)
        if obj[u] and zp0 is not None:
            max_half = int(round(1.6 * R / zp0 * K64[0, 0])) + 2
            lo = u
            while lo - 1 >= max(0, u - max_half) and obj[lo - 1]:
                lo -= 1
            hi = u
            while hi + 1 <= min(w_img - 1, u + max_half) and obj[hi + 1]:
                hi += 1
            width = hi - lo + 1
            expect = 2.0 * R / zp0 * K64[0, 0]
            if 0.70 * expect <= width <= 1.5 * expect and abs(0.5 * (lo + hi) - u) <= 0.30 * expect:
                u_edge = int(round(0.5 * (lo + hi)))
                info["lateral_snap_px"] = int(u_edge - u)
                info["object_width_px"] = int(width)

    dir_cam = _ray(u_edge, v_edge)
    dir_b = T[:3, :3] @ dir_cam
    t_ray = (z_table - cam_b[2]) / dir_b[2]
    p_tab = cam_b + t_ray * dir_b
    d_h = p_tab[:2] - cam_b[:2]
    n_h = float(np.linalg.norm(d_h))
    if n_h < 1e-6:
        info["error"] = "bottle below camera"
        return None, info
    d_h = d_h / n_h
    p_axis = np.array(
        [p_tab[0] + d_h[0] * R, p_tab[1] + d_h[1] * R, z_table + float(grasp_height_mm) / 1000.0], dtype=np.float64
    )
    info["table_z_base_mm"] = round(z_table * 1000.0, 1)
    info["click_ray_range_mm"] = round(float(t_ray) * 1000.0, 1)
    info["axis_base_mm"] = [round(float(x) * 1000.0, 1) for x in p_axis]
    if click_depth_m is None:
        click_depth_m = robust_patch_depth_m(dep, u, v, half_win=3)
    if click_depth_m is not None:
        # How far in front of the table the original click measured: tells how high on the bottle it was.
        gap = (float(_plane_depth(u, v) or 0.0) - float(click_depth_m)) * 1000.0
        info["click_depth_vs_table_mm"] = round(gap, 1)
    return p_axis, info


@dataclass
class BottleTcpSample:
    p_base_axis_m: np.ndarray   # (3,) bottle centerline in waist_pitch_Link (m)
    T_base_wrist: np.ndarray    # (4, 4) wrist_yaw_Link pose in waist_pitch_Link (m)


@dataclass
class PalmTcpResult:
    arm: str
    xyz_mm: Tuple[float, float, float]
    rpy_deg: Tuple[float, float, float]
    per_sample_xyz_mm: List[Tuple[float, float, float]]
    per_sample_err_mm: List[float]
    rmse_mm: float
    max_err_mm: float
    verdict: str
    verdict_reason: str
    # Parameterisation "fixed hand TCP + per-object grasp offset": the hand TCP stays a geometric
    # constant; what is calibrated is where the (always identical) object sits relative to that TCP.
    object_name: str = "bottle_65mm"
    fixed_tcp_mm: Optional[Tuple[float, float, float]] = None
    grasp_offset_mm: Optional[Tuple[float, float, float]] = None


def solve_palm_tcp_a2(
    arm: str,
    samples: Sequence[BottleTcpSample],
    *,
    default_rpy_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    fixed_tcp_mm: Optional[Sequence[float]] = None,
    object_name: str = "bottle_65mm",
) -> PalmTcpResult:
    """Route A2 Step 2: back-solve the palm grasp point `p_wrist_palm` from K bottle grasps.

    With `fixed_tcp_mm` the result is reported as a grasp offset relative to that (unchanged) hand TCP
    instead of an effective TCP: `p_wrist_palm = fixed_tcp + grasp_offset`.
    """
    if arm not in ("left", "right"):
        raise ValueError(f"arm must be 'left' or 'right', got {arm!r}")
    if len(samples) < 1:
        raise ValueError("Need at least 1 bottle grasp sample (recommended 3-5).")

    p_wrists_mm: List[np.ndarray] = []
    for s in samples:
        T_wb = invert_transform(s.T_base_wrist)
        p_h = np.array([float(s.p_base_axis_m[0]), float(s.p_base_axis_m[1]), float(s.p_base_axis_m[2]), 1.0])
        p_w_m = (T_wb @ p_h)[:3]
        p_wrists_mm.append(p_w_m * 1000.0)

    arr = np.array(p_wrists_mm, dtype=np.float64)
    mean_mm = np.mean(arr, axis=0)
    errs = [float(np.linalg.norm(p - mean_mm)) for p in arr]
    rmse = float(np.sqrt(np.mean(np.square(errs))))
    max_e = float(np.max(errs))

    if len(samples) < 3:
        verdict = "WARN"
        reason = f"样本仅 {len(samples)} 组，建议补齐至 3~5 组不同桌位以核验一致性"
    elif max_e <= 8.0 and rmse <= 5.0:
        verdict = "PASS"
        reason = f"{len(samples)} 组真瓶一致性良好 (RMSE={rmse:.2f} mm, max={max_e:.2f} mm)"
    elif max_e <= 14.0:
        verdict = "WARN"
        reason = f"一致性一般 (RMSE={rmse:.2f} mm, max={max_e:.2f} mm)，建议检查点击位置与握姿是否统一"
    else:
        verdict = "FAIL"
        reason = f"一致性过差 (max={max_e:.2f} mm > 14 mm)，请检查外参或重采"

    fixed = None if fixed_tcp_mm is None else (float(fixed_tcp_mm[0]), float(fixed_tcp_mm[1]), float(fixed_tcp_mm[2]))
    offset = None if fixed is None else (float(mean_mm[0]) - fixed[0], float(mean_mm[1]) - fixed[1], float(mean_mm[2]) - fixed[2])
    return PalmTcpResult(
        arm=arm,
        xyz_mm=(float(mean_mm[0]), float(mean_mm[1]), float(mean_mm[2])),
        rpy_deg=(float(default_rpy_deg[0]), float(default_rpy_deg[1]), float(default_rpy_deg[2])),
        per_sample_xyz_mm=[(float(p[0]), float(p[1]), float(p[2])) for p in arr],
        per_sample_err_mm=errs,
        rmse_mm=rmse,
        max_err_mm=max_e,
        verdict=verdict,
        verdict_reason=reason,
        object_name=object_name,
        fixed_tcp_mm=fixed,
        grasp_offset_mm=offset,
    )


def solve_palm_tcp_a1(
    T_wrist_marker: np.ndarray,
    cap_to_waist_mm: float,
    *,
    default_rpy_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Optional Route A1 helper: derive palm center by shifting along marker -Z axis by cap_to_waist_mm."""
    offset_marker_m = np.array([0.0, 0.0, -float(cap_to_waist_mm) / 1000.0, 1.0], dtype=np.float64)
    p_wrist_mm = (T_wrist_marker @ offset_marker_m)[:3] * 1000.0
    return (float(p_wrist_mm[0]), float(p_wrist_mm[1]), float(p_wrist_mm[2])), default_rpy_deg


# ------------------------------------------------------------------------------
# YAML persistence (safe backup + schema-compatible update)
# ------------------------------------------------------------------------------

def update_calibration_yaml(
    yaml_path: str | Path,
    *,
    handeye: Optional[HandEyeResult] = None,
    d455_serial: Optional[str] = None,
    palm_tcp: Optional[PalmTcpResult] = None,
    backup: bool = True,
) -> Path:
    """Safely update `robot_calibration.yaml` while preserving all unrelated sections."""
    path = Path(yaml_path)
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    data = copy.deepcopy(raw)
    now_iso = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")

    if handeye is not None:
        d455 = data.setdefault("head_d455", {})
        if d455_serial:
            d455["serial"] = str(d455_serial)
        d455["calibrated"] = handeye.verdict != "FAIL"
        d455["calibration_rmse_mm"] = round(float(handeye.consistency_trans_std_mm), 3)
        d455["calib_reproj_rmse_px"] = round(float(handeye.reproj_rmse_px), 3)
        d455["calib_obs_waist_q_deg"] = round(float(handeye.obs_waist_yaw_deg), 3)
        d455["calib_obs_head_q_deg"] = [round(float(v), 3) for v in handeye.obs_head_q_deg]
        d455["calib_timestamp"] = now_iso
        d455["mount_in_head_pitch"] = {
            "xyz_m": [round(float(v), 6) for v in handeye.mount_in_head_pitch_xyz_m],
            "rpy_deg": [round(float(v), 4) for v in handeye.mount_in_head_pitch_rpy_deg],
        }
        # Reset runtime offset so newly calibrated extrinsic is clean
        d455["runtime_offset_base"] = {
            "xyz_mm": [0.0, 0.0, 0.0],
            "rpy_deg": [0.0, 0.0, 0.0],
        }

    if palm_tcp is not None:
        tcp = data.setdefault("tcp", {})
        side = palm_tcp.arm
        side_ok = palm_tcp.verdict != "FAIL"
        if palm_tcp.fixed_tcp_mm is not None:
            # "TCP stays, grasp gets an offset": leave the hand TCP untouched, store the object offset.
            offs = data.setdefault("grasp_offsets", {})
            offs[palm_tcp.object_name] = {
                side: {
                    "ref_tcp_xyz_mm": [round(float(v), 2) for v in palm_tcp.fixed_tcp_mm],
                    "offset_xyz_mm": [round(float(v), 2) for v in palm_tcp.grasp_offset_mm],
                    "effective_xyz_mm": [round(float(v), 2) for v in palm_tcp.xyz_mm],
                    "rpy_deg": [round(float(v), 3) for v in palm_tcp.rpy_deg],
                    "rmse_mm": round(float(palm_tcp.rmse_mm), 3),
                    "max_err_mm": round(float(palm_tcp.max_err_mm), 3),
                    "sample_count": len(palm_tcp.per_sample_xyz_mm),
                    "calibrated": side_ok,
                    "timestamp": now_iso,
                }
            }
        else:
            tcp[side] = {
                "xyz_mm": [round(float(v), 2) for v in palm_tcp.xyz_mm],
                "rpy_deg": [round(float(v), 3) for v in palm_tcp.rpy_deg],
            }
        tcp[f"{side}_calibrated"] = side_ok
        tcp[f"{side}_rmse_mm"] = round(float(palm_tcp.rmse_mm), 3)
        other = "right" if side == "left" else "left"
        other_ok = bool(tcp.get(f"{other}_calibrated", False))
        tcp["calibrated"] = bool(side_ok or other_ok)
        rmses = [
            float(v)
            for v in (tcp.get("left_rmse_mm"), tcp.get("right_rmse_mm"))
            if v is not None
        ]
        tcp["calibration_rmse_mm"] = round(float(np.mean(rmses)), 3) if rmses else None

    if backup and path.exists():
        bak = path.with_suffix(path.suffix + ".bak")
        shutil.copy2(path, bak)

    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    return path
