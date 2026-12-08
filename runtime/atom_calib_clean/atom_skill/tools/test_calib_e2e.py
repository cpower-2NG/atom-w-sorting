"""End-to-end pixel-to-YAML self-test for Route A2 calibration toolkit.

Renders the REAL 2x2 ArUco board card, warps it via exact pinhole camera
homographies into 1280x720 D455 frames with realistic blur + sensor noise +
1 corrupted outlier frame, runs the full `calibrate_a2` Step 1 + Step 2 solvers,
and verifies YAML persistence & AtomKinematics round-trip accuracy.
"""

from __future__ import annotations

import json
import math
import shutil
import tempfile
from pathlib import Path

import cv2
import numpy as np

from ..config_loader import (
    DEFAULT_CALIBRATION_PATH,
    R_BODY_FROM_OPTICAL,
    invert_transform,
    load_calibration,
    make_transform,
    rot_y,
    rot_z,
    rpy_deg_to_rot,
)
from ..kinematics import AtomKinematics
from .calib_solver import (
    BoardSpec,
    BottleTcpSample,
    pixel_depth_to_cam_point_m,
    rot_err_deg,
    solve_eye_to_hand_a2,
    solve_palm_tcp_a2,
    surface_point_to_bottle_axis_base_m,
    update_calibration_yaml,
)
from .calibrate_a2 import (
    _load_handeye_session,
    build_parser,
    fk_marker_link,
    fsm_label,
    is_novel_pose,
)
from .generate_aruco_board import render_board_card


def _render_warped_board_frame(
    card_bgr: np.ndarray,
    px_per_mm: float,
    T_cam_marker: np.ndarray,
    K: np.ndarray,
    img_wh: tuple[int, int],
    *,
    blur_sigma: float = 1.1,
    pixel_shift_outlier: tuple[float, float] = (0.0, 0.0),
    rng: np.random.Generator,
) -> np.ndarray:
    """Warp the real printed board card into a 1280x720 camera view via exact homography."""
    ch, cw = card_bgr.shape[:2]
    cx_card = 0.5 * (cw - 1)
    cy_card = 0.5 * (ch - 1)
    # Board coordinates (m): x_m = (u_card - cx_card) / (px_per_mm * 1000)
    #                        y_m = -(v_card - cy_card) / (px_per_mm * 1000)
    s = 1.0 / (px_per_mm * 1000.0)
    M_card_to_board = np.array(
        [
            [s, 0.0, -cx_card * s],
            [0.0, -s, cy_card * s],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    R = T_cam_marker[:3, :3]
    t = T_cam_marker[:3, 3:4]
    H_board_to_cam = K @ np.hstack([R[:, 0:2], t])
    H_shift = np.array(
        [[1.0, 0.0, pixel_shift_outlier[0]], [0.0, 1.0, pixel_shift_outlier[1]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    H = H_shift @ H_board_to_cam @ M_card_to_board

    w, h = img_wh
    bg = np.full((h, w, 3), 135, dtype=np.uint8)
    warped = cv2.warpPerspective(card_bgr, H, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(135, 135, 135))
    mask = cv2.warpPerspective(np.full((ch, cw), 255, dtype=np.uint8), H, (w, h), flags=cv2.INTER_NEAREST)
    out = bg.copy()
    out[mask > 128] = warped[mask > 128]
    if blur_sigma > 0:
        out = cv2.GaussianBlur(out, (5, 5), blur_sigma)
    noise = rng.normal(0.0, 3.0, size=out.shape)
    out = np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    return out


def _render_single_marker_card(dict_name: str, marker_id: int, marker_mm: float, quiet_mm: float, dpi: int = 300):
    """Plain white card with ONE ArUco marker centered (used for single-marker simulation)."""
    px_per_mm = dpi / 25.4
    m_px = int(round(marker_mm * px_per_mm))
    q_px = int(round(quiet_mm * px_per_mm))
    card = np.full((m_px + 2 * q_px, m_px + 2 * q_px, 3), 255, dtype=np.uint8)
    m_img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)), int(marker_id), m_px)
    card[q_px : q_px + m_px, q_px : q_px + m_px] = cv2.cvtColor(m_img, cv2.COLOR_GRAY2BGR)
    return card, px_per_mm


def check_dict_rotation_aliasing(dict_name: str = "DICT_4X4_50") -> int:
    """Count marker pairs where one equals the 180-degree rotation of another (flip ambiguity risk)."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    n = int(aruco_dict.bytesList.shape[0])
    bits = int(round(aruco_dict.markerSize)) + 2
    pats = [cv2.aruco.generateImageMarker(aruco_dict, i, bits) > 127 for i in range(n)]
    pairs = 0
    for i in range(n):
        rot = np.rot90(pats[i], 2)
        for j in range(n):
            if np.array_equal(rot, pats[j]):
                pairs += 1
    return pairs


def run_e2e_test(single: bool = False) -> None:
    rng = np.random.default_rng(20261202)
    kin = AtomKinematics()
    if single:
        board = BoardSpec(dict_name="DICT_4X4_50", marker_ids=(0,), marker_size_mm=60.0, separation_mm=0.0)
        card_bgr, px_per_mm = _render_single_marker_card(board.dict_name, 0, 60.0, 10.0)
    else:
        board = BoardSpec(dict_name="DICT_4X4_50", marker_ids=(0, 1, 2, 3), marker_size_mm=40.0, separation_mm=10.0)
        card_bgr, px_per_mm = render_board_card(
            dict_name=board.dict_name,
            marker_ids=board.marker_ids,
            marker_mm=board.marker_size_mm,
            sep_mm=board.separation_mm,
            quiet_mm=10.0,
            dpi=300,
            draw_annotations=False,
        )
    n_total = len(board.marker_ids)
    tag = "[SINGLE 60mm]" if single else "[2x2 90mm]"

    obs_waist = 0.0
    obs_head = (0.0, 34.0)
    T_base_hp = kin.T_waist_head_pitch(obs_waist, obs_head)
    mount_xyz_gt = (0.0915, -0.0065, 0.0820)
    mount_rpy_gt = (1.3, 26.2, -1.7)
    T_hp_body_gt = make_transform(mount_xyz_gt, mount_rpy_gt)
    T_body_opt = np.eye(4)
    T_body_opt[:3, :3] = R_BODY_FROM_OPTICAL
    T_base_cam_gt = T_base_hp @ T_hp_body_gt @ T_body_opt
    T_cam_base_gt = invert_transform(T_base_cam_gt)

    T_wrist_marker_gt = make_transform([0.140, 0.018, 0.045], [10.0, -46.0, 6.0])
    K = np.array([[670.0, 0.0, 640.0], [0.0, 670.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    dist = np.zeros(5, dtype=np.float64)

    # Generate 15 feasible poses (14 clean + 1 injected outlier at index 7)
    poses_q: list[np.ndarray] = []
    poses_T_bw: list[np.ndarray] = []
    attempts = 0
    while len(poses_q) < 15 and attempts < 5000:
        attempts += 1
        pose6 = [
            rng.uniform(260.0, 470.0),
            rng.uniform(-30.0, 230.0),
            rng.uniform(50.0, 250.0),
            rng.uniform(-50.0, 50.0),
            rng.uniform(-42.0, 42.0),
            rng.uniform(-50.0, 50.0),
        ]
        ik = kin.ik_arm("left", pose6, use_tcp=False, multi_seed=True)
        if not ik.success:
            continue
        T_bw = kin.fk_matrix("left", ik.q_deg, waist_yaw_deg=obs_waist, use_tcp=False)
        T_cm = T_cam_base_gt @ T_bw @ T_wrist_marker_gt
        p_c = T_cm[:3, 3]
        if not (0.48 <= p_c[2] <= 0.95):
            continue
        u = K[0, 0] * p_c[0] / p_c[2] + K[0, 2]
        v = K[1, 1] * p_c[1] / p_c[2] + K[1, 2]
        if not (180 <= u <= 1100 and 140 <= v <= 580):
            continue
        view_dir = -p_c / np.linalg.norm(p_c)
        if float(np.dot(T_cm[:3, 2], view_dir)) < math.cos(math.radians(48.0)):
            continue
        poses_q.append(np.array(ik.q_deg, dtype=np.float64))
        poses_T_bw.append(T_bw)
    assert len(poses_q) == 15

    with tempfile.TemporaryDirectory(prefix="atom_a2_e2e_") as tmp:
        tmp_dir = Path(tmp)
        frames_dir = tmp_dir / "handeye_frames"
        frames_dir.mkdir(parents=True)
        meta = {
            "arm": "left",
            "link": "wrist",
            "obs_waist_q_deg": obs_waist,
            "obs_head_q_deg": list(obs_head),
            "board": board.to_dict(),
            "camera": {
                "model": "D455",
                "serial": "254122304597",
                "width": 1280,
                "height": 720,
                "K": K.tolist(),
                "dist": dist.tolist(),
            },
        }
        (tmp_dir / "handeye_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

        outlier_idx = 7
        for i, (q_gt, T_bw_gt) in enumerate(zip(poses_q, poses_T_bw)):
            T_cm_gt = T_cam_base_gt @ T_bw_gt @ T_wrist_marker_gt
            shift = (14.0, -9.0) if i == outlier_idx else (0.0, 0.0)
            bgr = _render_warped_board_frame(
                card_bgr, px_per_mm, T_cm_gt, K, (1280, 720), blur_sigma=1.1, pixel_shift_outlier=shift, rng=rng
            )
            img_name = f"frame_{i+1:03d}.png"
            cv2.imwrite(str(frames_dir / img_name), bgr)
            q_meas = (q_gt + rng.normal(0.0, 0.05, size=7)).tolist()
            rec = {
                "index": i + 1,
                "image_file": img_name,
                "waist_q_deg": obs_waist,
                "head_q_deg": list(obs_head),
                "left_q_deg": q_meas,
                "right_q_deg": [0.0] * 7,
            }
            (frames_dir / f"frame_{i+1:03d}.json").write_text(json.dumps(rec, indent=2), encoding="utf-8")

        # --- Step 1: Load rendered PNGs -> ArUco detect -> Shah + 2D Reproj BA ---
        meta_l, _, K_l, dist_l, T_bws, dets, names, T_hps = _load_handeye_session(tmp_dir)
        assert all(d.num_markers == n_total for d in dets), f"Marker counts: {[d.num_markers for d in dets]}"

        he = solve_eye_to_hand_a2(
            kin,
            T_bws,
            dets,
            K_l,
            dist_l,
            obs_waist_yaw_deg=obs_waist,
            obs_head_q_deg=obs_head,
            trim_outliers=True,
            T_base_hp_list=T_hps,
        )
        cam_rot_err = rot_err_deg(he.T_base_cam[:3, :3], T_base_cam_gt[:3, :3])
        cam_t_err = float(np.linalg.norm(he.T_base_cam[:3, 3] - T_base_cam_gt[:3, 3]) * 1000.0)
        mk_rot_err = rot_err_deg(he.T_wrist_marker[:3, :3], T_wrist_marker_gt[:3, :3])
        mk_t_err = float(np.linalg.norm(he.T_wrist_marker[:3, 3] - T_wrist_marker_gt[:3, 3]) * 1000.0)
        print(
            f"{tag}[Step 1 E2E] verdict={he.verdict} | dropped={he.dropped_indices} (expected [{outlier_idx}])\n"
            f"  reproj_rmse={he.reproj_rmse_px:.3f} px | init={he.init_method} ({he.init_reproj_px:.2f} px)\n"
            f"  cam err    = {cam_rot_err:.3f} deg / {cam_t_err:.2f} mm\n"
            f"  marker err = {mk_rot_err:.3f} deg / {mk_t_err:.2f} mm"
        )
        assert outlier_idx in he.dropped_indices, f"Expected outlier {outlier_idx} to be trimmed, dropped={he.dropped_indices}"
        assert he.verdict == "PASS", f"Expected PASS, got {he.verdict}: {he.verdict_reasons}"
        if single:
            assert cam_rot_err < 0.8 and cam_t_err < 8.0
            assert mk_rot_err < 1.5 and mk_t_err < 5.0
        else:
            assert cam_rot_err < 0.5 and cam_t_err < 5.0
            assert mk_rot_err < 0.8 and mk_t_err < 3.0

        # --- Step 1b: a damped waist/head dragged along while hand-posing must not corrupt the solve.
        # Re-place every frame with a different waist/head angle but the identical camera view of the
        # marker (the arm compensates), i.e. exactly what the operator does between captures.
        rng_d = np.random.default_rng(99)
        T_hp0 = kin.T_waist_head_pitch(obs_waist, obs_head)
        T_bws_drift: list[np.ndarray] = []
        T_hps_drift: list[np.ndarray] = []
        for T_bw_gt in poses_T_bw:
            w_i = float(rng_d.uniform(-15.0, 15.0))
            h_i = (obs_head[0] + float(rng_d.uniform(-6.0, 6.0)), obs_head[1] + float(rng_d.uniform(-6.0, 6.0)))
            T_hp_i = kin.T_waist_head_pitch(w_i, h_i)
            T_bws_drift.append(T_hp_i @ invert_transform(T_hp0) @ T_bw_gt)
            T_hps_drift.append(T_hp_i)
        he_d = solve_eye_to_hand_a2(
            kin,
            T_bws_drift,
            dets,
            K_l,
            dist_l,
            obs_waist_yaw_deg=obs_waist,
            obs_head_q_deg=obs_head,
            trim_outliers=False,
            T_base_hp_list=T_hps_drift,
        )
        he_bad = solve_eye_to_hand_a2(
            kin, T_bws_drift, dets, K_l, dist_l, obs_waist_yaw_deg=obs_waist, obs_head_q_deg=obs_head, trim_outliers=False
        )

        def _cam_err_mm_deg(res) -> tuple[float, float]:
            return (
                rot_err_deg(res.T_base_cam[:3, :3], T_base_cam_gt[:3, :3]),
                float(np.linalg.norm(res.T_base_cam[:3, 3] - T_base_cam_gt[:3, 3]) * 1000.0),
            )

        d_rot, d_t = _cam_err_mm_deg(he_d)
        b_rot, b_t = _cam_err_mm_deg(he_bad)
        mount_err_d_mm = float(np.linalg.norm(np.array(he_d.mount_in_head_pitch_xyz_m) - np.array(mount_xyz_gt)) * 1000.0)
        mount_err_mm = float(np.linalg.norm(np.array(he.mount_in_head_pitch_xyz_m) - np.array(mount_xyz_gt)) * 1000.0)
        print(
            f"{tag}[Step 1b E2E] waist/head drift +-15/6 deg, per-frame angles -> cam err = {d_rot:.3f} deg / {d_t:.2f} mm | "
            f"head-pitch mount err = {mount_err_d_mm:.2f} mm (fixed-pose solve: {mount_err_mm:.2f} mm)\n"
            f"  (same data pretending waist/head never moved: cam err = {b_rot:.2f} deg / {b_t:.1f} mm)"
        )
        assert d_rot < (0.8 if single else 0.5) and d_t < (8.0 if single else 5.0), f"per-frame drift solve degraded: {d_rot} deg {d_t} mm"
        assert mount_err_d_mm < (8.0 if single else 5.0), f"head-pitch mount wrong under waist drift: {mount_err_d_mm} mm"
        assert b_t > 20.0, f"negative control too weak to prove the fix matters (legacy error only {b_t:.1f} mm)"

        # --- Step 2: Route A2 Real-Bottle Palm TCP Back-Solve ---
        p_palm_gt_m = np.array([0.162, -0.036, -0.004], dtype=np.float64)
        bottle_r_mm = 32.5
        bottle_r_m = bottle_r_mm / 1000.0
        tcp_samples: list[BottleTcpSample] = []
        cam_pos_gt = T_base_cam_gt[:3, 3]
        for b_pos in [
            np.array([0.36, 0.05, -0.02]),
            np.array([0.46, 0.18, -0.02]),
            np.array([0.42, -0.03, 0.01]),
            np.array([0.50, 0.10, -0.03]),
        ]:
            # Front cylindrical surface facing camera horizontally
            v_xy = b_pos[:2] - cam_pos_gt[:2]
            u_xy = v_xy / np.linalg.norm(v_xy)
            p_surf_base = np.array([b_pos[0] - bottle_r_m * u_xy[0], b_pos[1] - bottle_r_m * u_xy[1], b_pos[2]])
            p_surf_cam_gt = (T_cam_base_gt @ np.append(p_surf_base, 1.0))[:3]
            # Project to pixel + realistic 2.5 mm D455 depth noise
            u_px = K[0, 0] * p_surf_cam_gt[0] / p_surf_cam_gt[2] + K[0, 2] + rng.normal(0.0, 0.8)
            v_px = K[1, 1] * p_surf_cam_gt[1] / p_surf_cam_gt[2] + K[1, 2] + rng.normal(0.0, 0.8)
            z_meas = float(p_surf_cam_gt[2] + rng.normal(0.0, 0.0025))
            p_cam_meas = pixel_depth_to_cam_point_m(u_px, v_px, z_meas, K, dist)
            p_axis_est = surface_point_to_bottle_axis_base_m(p_cam_meas, he.T_base_cam, bottle_radius_mm=bottle_r_mm)

            # Human grasps bottle with varied wrist yaw
            R_bw = rpy_deg_to_rot([rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-22, 22)])
            t_bw = b_pos + rng.normal(0.0, 0.0015, size=3) - R_bw @ p_palm_gt_m
            T_bw = np.eye(4)
            T_bw[:3, :3] = R_bw
            T_bw[:3, 3] = t_bw
            tcp_samples.append(BottleTcpSample(p_base_axis_m=p_axis_est, T_base_wrist=T_bw))

        tcp_res = solve_palm_tcp_a2("left", tcp_samples)
        palm_err_mm = float(np.linalg.norm(np.array(tcp_res.xyz_mm) - p_palm_gt_m * 1000.0))
        print(
            f"[Step 2 E2E] verdict={tcp_res.verdict} | est={[round(v, 2) for v in tcp_res.xyz_mm]} mm "
            f"(gt={(p_palm_gt_m*1000).tolist()} mm) | err={palm_err_mm:.2f} mm | rmse={tcp_res.rmse_mm:.2f} mm"
        )
        assert tcp_res.verdict == "PASS", f"Expected PASS, got {tcp_res.verdict}: {tcp_res.verdict_reason}"
        assert palm_err_mm < 5.0

        # --- Step 3: YAML Persistence + AtomKinematics Reload + Lift Invariance ---
        yaml_copy = tmp_dir / "robot_calibration.yaml"
        shutil.copy2(DEFAULT_CALIBRATION_PATH, yaml_copy)
        update_calibration_yaml(yaml_copy, handeye=he, d455_serial="254122304597", palm_tcp=tcp_res)

        calib_reloaded = load_calibration(str(yaml_copy))
        kin_reloaded = AtomKinematics(calibration=calib_reloaded)
        T_bc_reloaded = kin_reloaded.T_waist_head_d455_optical(obs_waist, obs_head)
        rt_rot = rot_err_deg(T_bc_reloaded[:3, :3], he.T_base_cam[:3, :3])
        rt_t = float(np.linalg.norm(T_bc_reloaded[:3, 3] - he.T_base_cam[:3, 3]) * 1000.0)
        tcp_reloaded = kin_reloaded.calibration.T_wrist_tcp("left")[:3, 3] * 1000.0
        rt_tcp = float(np.linalg.norm(tcp_reloaded - np.array(tcp_res.xyz_mm)))
        print(
            f"[YAML Round-Trip] T_base_cam diff={rt_rot:.5f} deg / {rt_t:.4f} mm | "
            f"TCP diff={rt_tcp:.4f} mm | calibrated=({calib_reloaded.head_d455_calibrated}, {calib_reloaded.tcp_left_calibrated})"
        )
        assert calib_reloaded.head_d455_calibrated and calib_reloaded.tcp_left_calibrated
        assert rt_rot < 0.01 and rt_t < 0.05 and rt_tcp < 0.05

        # --- Step 4: Verify damping-mode helpers (novel pose filter, FSM label, CLI args) ---
        T0 = make_transform([0.35, 0.10, 0.15], [0.0, 0.0, 0.0])
        T_near = make_transform([0.36, 0.10, 0.15], [3.0, 0.0, 0.0])
        T_far_rot = make_transform([0.35, 0.10, 0.15], [18.0, 0.0, 0.0])
        T_far_pos = make_transform([0.42, 0.10, 0.15], [0.0, 0.0, 0.0])
        assert is_novel_pose(T0, []) is True
        assert is_novel_pose(T_near, [T0]) is False
        assert is_novel_pose(T_far_rot, [T0]) is True
        assert is_novel_pose(T_far_pos, [T0]) is True
        assert "阻尼抱闸" in fsm_label(1)
        p = build_parser()
        ns = p.parse_args(["capture-handeye", "--arm", "left", "--session", "tmp"])
        assert ns.max_obs_drift == 0.8
        ns1 = p.parse_args(["capture-handeye", "--arm", "left", "--session", "tmp", "--ids", "0", "--marker-mm", "60", "--link", "forearm"])
        assert ns1.ids == [0] and ns1.marker_mm == 60.0 and ns1.link == "forearm"

        # --- Step 5: fk_matrix(link_index) consistency (forearm / elbow_roll frames) ---
        q_test = [12.0, -8.0, 25.0, 40.0, 33.0, -20.0, 15.0]
        T7 = kin.fk_matrix("left", q_test, use_tcp=False, link_index=7)
        T5 = kin.fk_matrix("left", q_test, use_tcp=False, link_index=5)
        T4 = kin.fk_matrix("left", q_test, use_tcp=False, link_index=4)
        # With wrist joints at zero, wrist_yaw_Link is a pure +X offset of 0.05345 + 0.085 m from elbow_roll_Link
        q_w0 = list(q_test)
        q_w0[5] = 0.0
        q_w0[6] = 0.0
        T5z = kin.fk_matrix("left", q_w0, use_tcp=False, link_index=5)
        T7z = kin.fk_matrix("left", q_w0, use_tcp=False, link_index=7)
        rel = invert_transform(T5z) @ T7z
        assert np.allclose(rel[:3, 3], [0.05345 + 0.085, 0.0, 0.0], atol=1e-12)
        assert np.allclose(rel[:3, :3], np.eye(3), atol=1e-12)
        # With a non-zero wrist pitch the 0.085 m lever rotates with q6 (proves link_index=5 stops BEFORE the wrist)
        rel_pitch = invert_transform(T5) @ T7
        R67 = rot_y(math.radians(-20.0)) @ rot_z(math.radians(15.0))
        t67 = np.array([0.05345, 0.0, 0.0]) + rot_y(math.radians(-20.0)) @ np.array([0.085, 0.0, 0.0])
        assert np.allclose(rel_pitch[:3, :3], R67, atol=1e-12)
        assert np.allclose(rel_pitch[:3, 3], t67, atol=1e-12)
        # forearm link origin sits exactly 0.1453 m behind the elbow-roll origin (along the elbow_pitch frame X)
        assert abs(float(np.linalg.norm(T5[:3, 3] - T4[:3, 3])) - 0.1453) < 1e-12
        assert np.allclose(T4[:3, :3].T @ (T5[:3, 3] - T4[:3, 3]), [0.1453, 0.0, 0.0], atol=1e-12)
        assert abs(rot_err_deg(T5[:3, :3], T4[:3, :3]) - 33.0) < 1e-6  # q[4]=33 deg is the elbow_roll rotation
        assert np.allclose(kin.fk_matrix("left", q_test, use_tcp=False), T7)
        assert fk_marker_link(kin, "left", q_test, 0.0, "forearm").shape == (4, 4)

        alias_pairs = check_dict_rotation_aliasing("DICT_4X4_50")
        print(f"{tag}[DICT_4X4_50] 180-degree rotation alias pairs: {alias_pairs} (0 = no flip ambiguity)")

        print(f"{tag} ALL ROUTE A2 E2E PIXEL-TO-YAML TESTS PASSED!")


if __name__ == "__main__":
    run_e2e_test(single=False)
    run_e2e_test(single=True)
