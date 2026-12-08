"""One-shot READ-ONLY vision check of the mounted ArUco board through the head D455.

Grabs a few color frames, detects ArUco markers across several dictionaries (to tell what
was actually printed), then estimates the board pose with the configured BoardSpec and
reports IDs, image positions, pixel side lengths, implied distance and reprojection error.
Never creates a DDS DataWriter and never sends any command.

Usage:
  python -m atom_skill.tools.check_board --ids 0 1 2 3 --marker-mm 40 --sep-mm 10 --out /tmp/board_check.jpg
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import cv2
import numpy as np

from .calib_solver import (
    BoardDetection,
    BoardSpec,
    _get_aruco_dict,
    detect_board_corners,
    estimate_board_pose_pnp,
    make_T,
    robust_patch_depth_m,
)
from .calibrate_a2 import D455Camera, ReadOnlyAtomDDS, draw_board_overlay, fsm_label, fsm_label_ascii

_PROBE_DICTS = (
    "DICT_4X4_50",
    "DICT_4X4_100",
    "DICT_4X4_250",
    "DICT_5X5_50",
    "DICT_5X5_100",
    "DICT_6X6_250",
    "DICT_7X7_1000",
    "DICT_ARUCO_ORIGINAL",
)


def _detect_all(gray: np.ndarray, dict_name: str):
    aruco_dict = _get_aruco_dict(dict_name)
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())
        corners, ids, _ = det.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict)
    out = []
    for c, mid in zip(corners, np.asarray(ids).reshape(-1) if ids is not None else []):
        pts = np.asarray(c, dtype=np.float64).reshape(4, 2)  # TL, TR, BR, BL
        sides = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
        out.append({"id": int(mid), "center_px": [round(float(v), 1) for v in pts.mean(axis=0)], "side_px": round(float(np.mean(sides)), 1)})
    return out


def _rebuild_det(det, board_alt: BoardSpec):
    """Re-derive the PnP point lists for an alternative board geometry from the same image corners."""
    obj, img, ids = [], [], []
    for mid in board_alt.marker_ids:
        if mid not in det.corners_by_id:
            continue
        obj.append(board_alt.marker_corners_3d_m(mid))
        img.append(np.asarray(det.corners_by_id[mid], dtype=np.float64).reshape(4, 2))
        ids.append(int(mid))
    if not obj:
        return None
    return BoardDetection(ids, np.vstack(obj), np.vstack(img))


def separation_scan(det, K, dist, base: BoardSpec, sep_values=np.arange(0.0, 16.01, 1.0)):
    """Re-project the detected corners assuming different marker gaps.

    The marker size itself is scale-ambiguous from one view, but the gap/size ratio is not:
    the separation with the lowest reprojection RMSE is the gap that was actually printed.
    """
    rows = []
    for sep_mm in sep_values:
        alt = BoardSpec(base.dict_name, base.marker_ids, base.marker_size_mm, float(sep_mm))
        d2 = _rebuild_det(det, alt)
        if d2 is None or d2.num_markers < 2:
            continue
        ok, _, rmse = estimate_board_pose_pnp(d2, K, dist)
        rows.append({"sep_mm": round(float(sep_mm), 1), "reproj_rmse_px": round(rmse, 3) if ok else None})
    return rows


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Read-only vision check of the mounted ArUco board.")
    p.add_argument("--ids", type=int, nargs="+", default=[0, 1, 2, 3])
    p.add_argument("--marker-mm", type=float, default=40.0)
    p.add_argument("--sep-mm", type=float, default=10.0)
    p.add_argument("--dict", dest="dict_name", default="DICT_4X4_50")
    p.add_argument("--serial", default=None)
    p.add_argument("--frames", type=int, default=20, help="Number of frames to grab (sharpest is analyzed)")
    p.add_argument(
        "--wait-s",
        type=float,
        default=6.0,
        help="Seconds to keep watching for the first DICT_4X4_50 marker to appear (then that frame is analyzed)",
    )
    p.add_argument("--out", default="/tmp/board_check.jpg")
    p.add_argument("--no-dds", action="store_true", help="Skip the passive DDS robot-state readout")
    p.add_argument("--depth", action="store_true", help="Use aligned depth to measure the physical marker size")
    args = p.parse_args(argv)

    board = BoardSpec(
        dict_name=args.dict_name,
        marker_ids=tuple(args.ids),
        marker_size_mm=args.marker_mm,
        separation_mm=args.sep_mm if len(args.ids) == 4 else 0.0,
    )
    report: Dict[str, Any] = {"timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}

    robot_txt: List[str] = []
    dds = None
    if not args.no_dds:
        try:
            dds = ReadOnlyAtomDDS()
            time.sleep(1.2)
            st = dds.snapshot()
            report["robot"] = {
                "connected": st.connected,
                "robot_type": st.robot_type,
                "fsm": fsm_label(st.fsm_id),
                "powered": st.powered,
                "power_reason": st.power_reason,
                "stationary": st.stationary,
                "waist_q_deg": round(st.waist_q_deg, 2),
                "head_q_deg": [round(v, 2) for v in st.head_q_deg],
                "hips_height_mm": round(st.hips_height_mm, 1),
                "left_q_deg": [round(v, 1) for v in st.left_q_deg],
                "right_q_deg": [round(v, 1) for v in st.right_q_deg],
            }
            robot_txt = [
                fsm_label_ascii(st.fsm_id),
                f"head_q={[round(v, 2) for v in st.head_q_deg]} deg  waist_q={st.waist_q_deg:.2f} deg  hips_height={st.hips_height_mm:.1f} mm  stationary={st.stationary}",
            ]
        except Exception as e:  # vision check still works without DDS
            report["robot"] = {"error": str(e)}
            robot_txt = [f"robot state unavailable: {e}"]

    cam = D455Camera(serial=args.serial, width=1280, height=720, fps=30, enable_depth=args.depth)
    try:
        time.sleep(1.5)
        grabbed = []
        deadline = time.time() + max(6.0, float(args.wait_s))
        while len(grabbed) < args.frames and time.time() < deadline:
            bgr, dep, ts = cam.get_latest()
            if bgr is None:
                time.sleep(0.05)
                continue
            if grabbed and ts == grabbed[-1][2]:
                time.sleep(0.05)
                continue
            grabbed.append((bgr, dep, ts))
            if float(args.wait_s) > 6.0 and _detect_all(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), "DICT_4X4_50"):
                report["waited_s"] = round(time.time() - (deadline - max(6.0, float(args.wait_s))), 1)
                break
            time.sleep(0.15)
        if not grabbed:
            print(json.dumps({"error": "no frame from D455"}, ensure_ascii=False))
            return 2
        # Prefer the frame showing the most markers; break ties by sharpness.
        best, best_dep, best_score = None, None, -1.0
        for bgr, dep, _ in grabbed:
            n_m = detect_board_corners(bgr, board, refine_subpix=False).num_markers
            score = n_m * 1e4 + float(cv2.Laplacian(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())
            if score > best_score:
                best, best_dep, best_score = bgr, dep, score
        gray = cv2.cvtColor(best, cv2.COLOR_BGR2GRAY)
        fx = float(cam.K[0, 0])

        # 1. What was actually printed? Probe several dictionaries.
        probe: Dict[str, Any] = {}
        for dn in _PROBE_DICTS:
            found = _detect_all(gray, dn)
            if found:
                probe[dn] = found
        report["camera"] = {"serial": cam.serial, "fx": round(fx, 2), "frames": len(grabbed), "sharpness": round(best_score, 1)}
        report["probe_all_dictionaries"] = probe

        # 2. Board-specific detection with the configured spec
        det = detect_board_corners(best, board, refine_subpix=True)
        report["board_spec"] = board.to_dict()
        report["board_detected_ids"] = det.detected_ids
        per_marker = []
        for mid, pts in det.corners_by_id.items():
            sides = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
            side_px = float(np.mean(sides))
            size_m = board.marker_size_mm / 1000.0
            per_marker.append(
                {
                    "id": int(mid),
                    "center_px": [round(float(v), 1) for v in pts.mean(axis=0)],
                    "corner_px": [[round(float(x), 1), round(float(y), 1)] for x, y in pts],
                    "side_px": round(side_px, 1),
                    "implied_dist_mm": round(fx * size_m / side_px * 1000.0 if side_px > 1 else 0.0, 0),
                }
            )
        if args.depth and best_dep is not None:
            # Marker size is scale-ambiguous in one RGB view, but the aligned depth is metric:
            # PnP depth scales with the assumed size, so true_size = assumed * depth / z_pnp.
            ok_d, T_cm_d, _ = estimate_board_pose_pnp(det, cam.K, cam.dist)
            for m in per_marker:
                u, v = int(round(m["center_px"][0])), int(round(m["center_px"][1]))
                d_m = robust_patch_depth_m(best_dep, u, v, half_win=5)
                m["depth_m"] = None if d_m is None else round(d_m, 4)
                if d_m is not None:
                    m["implied_marker_mm_by_depth"] = round(m["side_px"] * d_m / fx * 1000.0, 1)
                    if ok_d and T_cm_d[2, 3] > 0.05:
                        m["implied_marker_mm_pnp_scaled"] = round(board.marker_size_mm * d_m / float(T_cm_d[2, 3]), 1)
            report["depth_enabled"] = True
        report["markers"] = per_marker

        ok, T_cm, rmse = estimate_board_pose_pnp(det, cam.K, cam.dist)
        if ok:
            t = T_cm[:3, 3]
            dist_mm = float(np.linalg.norm(t)) * 1000.0
            normal_cam = T_cm[:3, 2]
            view = -t / float(np.linalg.norm(t))
            tilt_deg = math.degrees(math.acos(float(np.clip(float(np.dot(normal_cam, view)), -1.0, 1.0))))
            rvec, _ = cv2.Rodrigues(T_cm[:3, :3])
            # tag-style yaw/pitch/roll of board normal in camera frame
            report["board_pose"] = {
                "reproj_rmse_px": round(rmse, 3),
                "t_cam_mm": [round(float(v) * 1000.0, 1) for v in t],
                "distance_mm": round(dist_mm, 1),
                "normal_vs_view_tilt_deg": round(tilt_deg, 1),
                "rot_vec_deg": [round(float(v), 2) for v in np.degrees(rvec.reshape(3))],
            }
            if det.num_markers >= 2:
                # Which marker gap was actually printed? (marker size is scale-ambiguous, the gap is not)
                scan = [r for r in separation_scan(det, cam.K, cam.dist, board) if r["reproj_rmse_px"] is not None]
                best = min(scan, key=lambda r: r["reproj_rmse_px"]) if scan else None
                report["board_pose"]["separation_scan"] = scan
                if best is not None:
                    report["board_pose"]["best_fit_separation_mm"] = best["sep_mm"]
                    report["board_pose"]["separation_matches_config"] = abs(best["sep_mm"] - board.separation_mm) <= 1.0
        vis = draw_board_overlay(
            best,
            det,
            cam.K,
            cam.dist,
            n_total=len(board.marker_ids),
            status_lines=[f"detected {det.num_markers}/{len(board.marker_ids)}"] + robot_txt,
        )
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), vis, [cv2.IMWRITE_JPEG_QUALITY, 92])
        report["annotated_image"] = str(out)
    finally:
        cam.close()
        if dds is not None:
            dds.close()

    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
