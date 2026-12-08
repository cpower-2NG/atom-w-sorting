#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定头姿 3D-3D 手眼标定全套工具（与手型和升降解耦，全程纯只读，绝不驱动任何电机）。

内置 4 种模式，开箱即用：
  1. --generate-marker : 生成精确 300 DPI 可打印 ArUco 标定贴纸 PNG（默认 40mm DICT_4X4_50 ID=0）；
  2. --dry-run-sim     : 纯离线 6 点仿真标定 + OpenCV ArUco 检测自测；
  3. --live --mode aruco : 真机只读自动标定（腕部贴 ArUco，阻尼态 LB+A 下肢锁抱闸后手动缓慢摆臂 6 个高低不同点，按回车采样）；
  4. --live --mode click : 真机只读「无贴纸」标定（无打印机时，拍照后点选/输入法兰标记像素坐标）；
  5. --verify-live     : 标定完成后独立验证点复核（另摆 2~3 个新点，检查实测 3D 预测误差是否 < 5mm）。

兼容 PC2 的 OpenCV 4.1.2 与新版 OpenCV 4.7+！
"""

from __future__ import annotations

import argparse
import os
import sys
import yaml
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from atom_skill.calibration import calibrate_fixed_head_camera, format_calibration_yaml_dict
from atom_skill.kinematics import AtomKinematics, make_se3
from atom_skill.perception import CameraExtrinsics


# ---------------------------------------------------------------------------
# OpenCV 4.1.2 / 4.7+ 双版本兼容 ArUco 工具
# ---------------------------------------------------------------------------

def _get_aruco_dict(cv2):
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)


def detect_aruco_markers(cv2, img_bgr: np.ndarray):
    """兼容 OpenCV 4.1.2 与 4.7+ 的 ArUco 检测接口，返回 (corners, ids)。"""
    aruco_dict = _get_aruco_dict(cv2)
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        corners, ids, _ = detector.detectMarkers(img_bgr)
        return corners, ids
    params = cv2.aruco.DetectorParameters_create()
    corners, ids, _ = cv2.aruco.detectMarkers(img_bgr, aruco_dict, parameters=params)
    return corners, ids


def generate_printable_aruco_png(output_path: str, marker_id: int = 0, size_mm: float = 40.0, dpi: int = 300) -> str:
    """生成带精确物理尺寸和裁剪白边的 300 DPI 可打印 ArUco 标定贴纸。"""
    import cv2

    aruco_dict = _get_aruco_dict(cv2)
    marker_px = int(round(size_mm / 25.4 * dpi))
    border_px = int(round(8.0 / 25.4 * dpi))  # 四周留 8mm 静音白边（保证检测率）
    footer_px = int(round(12.0 / 25.4 * dpi))

    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_px)
    else:
        marker = np.zeros((marker_px, marker_px), dtype=np.uint8)
        cv2.aruco.drawMarker(aruco_dict, marker_id, marker_px, marker, 1)

    H = marker_px + 2 * border_px + footer_px
    W = marker_px + 2 * border_px
    canvas = np.full((H, W, 3), 255, dtype=np.uint8)
    canvas[border_px:border_px + marker_px, border_px:border_px + marker_px] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)

    # 外框浅灰裁剪线 + 尺寸标注
    cv2.rectangle(canvas, (2, 2), (W - 3, H - 3), (180, 180, 180), 2)
    label = f"DICT_4X4_50 ID={marker_id} | {size_mm:.0f}x{size_mm:.0f}mm @ {dpi}DPI (100% scale)"
    cv2.putText(canvas, label, (border_px // 2, H - footer_px // 3), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 2)

    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    cv2.imwrite(output_path, canvas)
    # 立即用双版本检测器自检一次，确保生成的贴纸 100% 可识别
    corners, ids = detect_aruco_markers(cv2, canvas)
    assert ids is not None and marker_id in ids.flatten().tolist(), "Generated ArUco self-check failed!"
    return output_path


def _depth_patch_to_cam_xyz(dep: np.ndarray, u: float, v: float, intr, half_win: int = 5):
    H, W = dep.shape
    ui, vi = int(round(u)), int(round(v))
    y0, y1 = max(0, vi - half_win), min(H, vi + half_win + 1)
    x0, x1 = max(0, ui - half_win), min(W, ui + half_win + 1)
    patch = dep[y0:y1, x0:x1]
    good = patch[(patch > 0.25) & (patch < 2.2) & np.isfinite(patch)]
    if good.size < 5:
        return None
    z = float(np.median(good))
    return np.array([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z], dtype=np.float64)


def _sample_point_click(cv2, rgb: np.ndarray, dep: np.ndarray, intr, idx_label: str):
    """无贴纸模式：支持有显示器鼠标点选，或 SSH 无图形界面时保存带坐标网格图并手动输入 u,v。"""
    H, W = rgb.shape[:2]
    has_display = bool(os.environ.get("DISPLAY")) or sys.platform.startswith("win")
    if has_display:
        clicked = []

        def _on_mouse(event, x, y, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN:
                clicked.append((x, y))

        win = f"Click target center [{idx_label}] (ESC to retry)"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(win, _on_mouse)
        while not clicked:
            vis = rgb.copy()
            cv2.putText(vis, f"Click marker center [{idx_label}], ESC=cancel", (20, 36),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            cv2.imshow(win, vis)
            key = cv2.waitKey(30) & 0xFF
            if key == 27:
                cv2.destroyWindow(win)
                return None
        cv2.destroyWindow(win)
        u, v = clicked[0]
        return _depth_patch_to_cam_xyz(dep, float(u), float(v), intr)

    # 无 DISPLAY 时导出带像素坐标网格的参考图，允许通过终端输入 u,v
    grid = rgb.copy()
    for x in range(0, W, 100):
        cv2.line(grid, (x, 0), (x, H), (90, 90, 90), 1)
        cv2.putText(grid, str(x), (x + 3, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    for y in range(0, H, 100):
        cv2.line(grid, (0, y), (W, y), (90, 90, 90), 1)
        cv2.putText(grid, str(y), (4, y + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    snap_path = os.path.join(ROOT, f"calib_click_{idx_label}.jpg")
    cv2.imwrite(snap_path, grid, [cv2.IMWRITE_JPEG_QUALITY, 92])
    print(f"  [无图形界面] 已保存带像素网格图: {snap_path}")
    raw = input("  请输入标记点像素坐标 'u,v'（留空重拍）: ").strip()
    if not raw or "," not in raw:
        return None
    u_s, v_s = raw.split(",", 1)
    return _depth_patch_to_cam_xyz(dep, float(u_s), float(v_s), intr)


def run_dry_run_sim(output_yaml: str) -> int:
    """离线 6 点仿真标定 + OpenCV ArUco 双版本自检。"""
    import cv2

    # 1. 验证 ArUco 生成与检测在当前 OpenCV 版本上完全正常
    tmp_png = os.path.join(ROOT, "calibration_assets", "aruco_4x4_id0_40mm_300dpi.png")
    generate_printable_aruco_png(tmp_png, marker_id=0, size_mm=40.0, dpi=300)
    print(f"[ArUco OK] OpenCV {cv2.__version__} generated & verified: {tmp_png}")

    # 2. 6 点带噪声 3D-3D SVD 标定仿真
    waist_deg, head_yaw_deg, head_pitch_deg, hips_mm = 0.0, 0.0, 34.0, 560.0
    R_raw = np.array([
        [0.0, -0.829038, 0.559193],
        [-1.0, 0.0, 0.0],
        [0.0, -0.559193, -0.829038],
    ], dtype=np.float64)
    U, _, Vt = np.linalg.svd(R_raw)
    R_true = U @ Vt
    t_true = np.array([0.085, 0.004, 0.575], dtype=np.float64)

    pts_base_m = np.array([
        [0.32, +0.22, -0.02],
        [0.48, +0.18, +0.08],
        [0.40,  0.00, +0.18],
        [0.34, -0.22, -0.01],
        [0.50, -0.16, +0.10],
        [0.42, +0.05, -0.06],
    ], dtype=np.float64)

    rng = np.random.default_rng(2026)
    pts_cam_clean = (R_true.T @ (pts_base_m - t_true).T).T
    pts_cam_noisy = pts_cam_clean + rng.normal(0.0, 0.0012, size=pts_cam_clean.shape)

    report = calibrate_fixed_head_camera(
        pts_cam_noisy,
        pts_base_m,
        waist_deg=waist_deg,
        head_yaw_deg=head_yaw_deg,
        head_pitch_deg=head_pitch_deg,
    )
    trans_err_mm = float(np.linalg.norm(report.T_base_cam[:3, 3] - t_true) * 1000.0)
    R_err = report.T_base_cam[:3, :3] @ R_true.T
    rot_err_deg = float(np.degrees(np.arccos(np.clip((np.trace(R_err) - 1.0) * 0.5, -1.0, 1.0))))

    print("=== [DRY-RUN SIM] Fixed-Head 3D-3D Calibration ===")
    print(f"Points: {report.num_points} | RMSE: {report.rmse_mm:.3f} mm | MaxErr: {report.max_err_mm:.3f} mm")
    print(f"Per-point errors (mm): {report.per_point_err_mm}")
    print(f"Recovered vs GT: trans_err={trans_err_mm:.3f} mm, rot_err={rot_err_deg:.3f} deg")

    if output_yaml:
        data = format_calibration_yaml_dict(
            report,
            waist_deg=waist_deg,
            head_yaw_deg=head_yaw_deg,
            head_pitch_deg=head_pitch_deg,
            hips_height_mm=hips_mm,
            camera_serial="SIM_D455",
            camera_resolution=(1280, 720),
        )
        with open(output_yaml, "w", encoding="utf-8") as f:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
        print(f"Saved dry-run calibration YAML to: {output_yaml}")
    return 0


def _open_live_readonly(config_path: str, arm: str, marker_offset_wrist_m: list):
    from atom_skill.motion_backend import Mit1120Backend, PosCtl1200Backend, detect_live_firmware_backend
    from atom_skill.perception import PerceptionPipeline

    with open(config_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    kin = AtomKinematics.from_config(cfg)
    kin.set_tcp_offset(arm, marker_offset_wrist_m, [0.0, 0.0, 0.0])

    fw = detect_live_firmware_backend(cfg)
    if fw == "posctl_1200":
        backend = PosCtl1200Backend(cfg, kin, allow_motion=False)
    elif fw == "mit_1120":
        backend = Mit1120Backend(cfg, kin, allow_motion=False)
    else:
        raise RuntimeError("No live robot DDS state detected. Check CycloneDDS / robot power.")

    backend.connect()
    st = backend.read_state()
    if not st.motors_powered:
        print(
            "[WARNING] 检测到关节尚未上使能 (motors_powered=False)，读出的关节角可能无效！\n"
            "          请先在 DobotEX App 点击「上使能」进入零力矩态 (fsm=0) 后再采集标定点。"
        )
    perc = PerceptionPipeline(cfg)
    intr = perc.open_realsense()
    return cfg, kin, backend, perc, intr, fw


def _sample_one_cam_point(cv2, perc, intr, mode: str, marker_id: int, label: str):
    if mode == "click":
        rgb, dep, _ = perc.grab_rgbd()
        return _sample_point_click(cv2, rgb, dep, intr, label)

    cam_samples = []
    for _ in range(7):
        rgb, dep, _ = perc.grab_rgbd()
        corners, ids = detect_aruco_markers(cv2, rgb)
        if ids is None or len(ids) == 0:
            continue
        id_list = ids.flatten().tolist()
        if marker_id not in id_list:
            continue
        c = corners[id_list.index(marker_id)][0]
        u, v = float(c[:, 0].mean()), float(c[:, 1].mean())
        p = _depth_patch_to_cam_xyz(dep, u, v, intr, half_win=4)
        if p is not None:
            cam_samples.append(p)
    if len(cam_samples) < 3:
        return None
    return np.median(np.asarray(cam_samples), axis=0)


def run_live_readonly(
    config_path: str,
    output_yaml: str,
    arm: str,
    marker_offset_wrist_m: list,
    num_points: int,
    mode: str,
    marker_id: int,
) -> int:
    import cv2

    cfg, kin, backend, perc, intr, fw = _open_live_readonly(config_path, arm, marker_offset_wrist_m)
    print(f"[LIVE READ-ONLY] Firmware={fw}, Mode={mode}, Camera={intr.model} SN={intr.serial} ({intr.width}x{intr.height})")
    print("操作要点：锁定头部与腰部观察姿态勿动，在视野内尽量覆盖【左/中/右 + 近/远 + 低/高】非共面 6 个点。")

    pts_cam, pts_base = [], []
    obs_state = backend.read_state()
    print(
        f"锁定观测姿态记录: waist={obs_state.waist_deg:.2f}deg, "
        f"head=({obs_state.head_deg[0]:.2f}, {obs_state.head_deg[1]:.2f})deg, "
        f"hips_height={obs_state.hips_height_mm:.1f}mm"
    )

    try:
        while len(pts_cam) < num_points:
            input(f"\n[{len(pts_cam)+1}/{num_points}] 摆好 {arm} 标记点并保持静止，按 Enter 采样 (Ctrl+C 取消)...")
            p_cam = _sample_one_cam_point(cv2, perc, intr, mode, marker_id, f"pt{len(pts_cam)+1}")
            if p_cam is None:
                print("  [重试] 未稳定检测到标记点或深度无效，请调整朝向/光照后再按 Enter。")
                continue

            st = backend.read_state()
            q7 = st.left_arm_deg if arm == "left_arm" else st.right_arm_deg
            T_base_marker = kin.fk_arm_se3(arm, np.deg2rad(q7), waist_q_rad=np.deg2rad(st.waist_deg), use_tcp=True)
            p_base = T_base_marker[:3, 3]
            pts_base.append(p_base)
            pts_cam.append(p_cam)
            print(f"  已记录 #{len(pts_cam)}: p_base={np.round(p_base*1000,1)}mm | p_cam={np.round(p_cam*1000,1)}mm")

        report = calibrate_fixed_head_camera(
            pts_cam,
            pts_base,
            waist_deg=obs_state.waist_deg,
            head_yaw_deg=float(obs_state.head_deg[0]),
            head_pitch_deg=float(obs_state.head_deg[1]),
        )
        print(f"\n=== 标定完成 === RMSE={report.rmse_mm:.2f}mm, MaxErr={report.max_err_mm:.2f}mm")
        print(f"逐点误差 (mm): {report.per_point_err_mm}")
        if report.rmse_mm > 6.0:
            print("[警告] RMSE > 6.0mm，建议检查是否有单点异常或头/腰被碰动，必要时重采。")
        data = format_calibration_yaml_dict(
            report,
            waist_deg=obs_state.waist_deg,
            head_yaw_deg=float(obs_state.head_deg[0]),
            head_pitch_deg=float(obs_state.head_deg[1]),
            hips_height_mm=obs_state.hips_height_mm,
            camera_serial=intr.serial,
            camera_resolution=(intr.width, intr.height),
        )
        with open(output_yaml, "w", encoding="utf-8") as f:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
        print(f"已写入外参标定文件: {output_yaml}")
        return 0
    finally:
        perc.close()
        backend.close()


def run_verify_live(
    config_path: str,
    calib_yaml: str,
    arm: str,
    marker_offset_wrist_m: list,
    num_checks: int,
    mode: str,
    marker_id: int,
) -> int:
    """独立验证点复核：用未参与标定的新位置检验 calibration.yaml 的真实 3D 误差 (mm)。"""
    import cv2

    with open(calib_yaml, "r", encoding="utf-8") as f:
        calib = CameraExtrinsics(yaml.safe_load(f))
    if not calib.calibrated:
        print(f"[ERROR] {calib_yaml} 尚未完成标定 (calibrated=false)！")
        return 1

    _, kin, backend, perc, intr, fw = _open_live_readonly(config_path, arm, marker_offset_wrist_m)
    print(f"[VERIFY LIVE] Firmware={fw}, Mode={mode}, 待测验证点数={num_checks}")
    errs = []
    try:
        for i in range(num_checks):
            input(f"\n[验证点 {i+1}/{num_checks}] 摆到新的位置后按 Enter 采样...")
            p_cam = _sample_one_cam_point(cv2, perc, intr, mode, marker_id, f"val{i+1}")
            if p_cam is None:
                print("  [跳过] 检测失败")
                continue
            st = backend.read_state()
            q7 = st.left_arm_deg if arm == "left_arm" else st.right_arm_deg
            p_fk_mm = kin.fk_arm_se3(arm, np.deg2rad(q7), waist_q_rad=np.deg2rad(st.waist_deg), use_tcp=True)[:3, 3] * 1000.0
            p_pred_mm = calib.cam_point_to_base_mm(p_cam)
            diff = p_pred_mm - p_fk_mm
            err_mm = float(np.linalg.norm(diff))
            errs.append(err_mm)
            print(f"  FK={np.round(p_fk_mm,1)}mm | CamPred={np.round(p_pred_mm,1)}mm | dXYZ={np.round(diff,1)}mm | err={err_mm:.2f}mm")
        if errs:
            print(f"\n独立验证结果: avg={np.mean(errs):.2f}mm, max={np.max(errs):.2f}mm ({'PASS < 5mm' if max(errs) < 5.0 else 'CHECK > 5mm'})")
        return 0
    finally:
        perc.close()
        backend.close()


def main() -> int:
    ap = argparse.ArgumentParser(description="Atom-W 固定头姿 3D-3D 手眼标定全套工具（只读安全）")
    ap.add_argument("--generate-marker", action="store_true", help="生成 300 DPI 可打印 ArUco 标定贴纸 PNG")
    ap.add_argument("--dry-run-sim", action="store_true", help="离线 6 点仿真 + OpenCV ArUco 双版本自测")
    ap.add_argument("--live", action="store_true", help="真机只读采样标定（不驱动电机）")
    ap.add_argument("--verify-live", action="store_true", help="标定后独立新点精度复核（不驱动电机）")
    ap.add_argument("--mode", default="aruco", choices=["aruco", "click"], help="特征点采集方式：aruco 贴纸 / click 无贴纸点选")
    ap.add_argument("--marker-id", type=int, default=0)
    ap.add_argument("--marker-size-mm", type=float, default=40.0)
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "robot_config.yaml"))
    ap.add_argument("--output", default=os.path.join(ROOT, "config", "calibration.yaml"))
    ap.add_argument("--arm", default="right_arm", choices=["left_arm", "right_arm"])
    ap.add_argument("--marker-offset-m", nargs=3, type=float, default=[0.06475, 0.0, 0.0],
                    help="标记中心相对 wrist_yaw_Link 的已知偏置 (m)，默认法兰+转接端面 64.75mm")
    ap.add_argument("--points", type=int, default=6)
    args = ap.parse_args()

    if args.generate_marker:
        out_png = os.path.join(ROOT, "calibration_assets", f"aruco_4x4_id{args.marker_id}_{int(args.marker_size_mm)}mm_300dpi.png")
        generate_printable_aruco_png(out_png, marker_id=args.marker_id, size_mm=args.marker_size_mm, dpi=300)
        print(f"已生成并自检通过可打印 ArUco 贴纸: {out_png}")
        return 0
    if args.dry_run_sim:
        out = "" if args.output == os.path.join(ROOT, "config", "calibration.yaml") else args.output
        return run_dry_run_sim(out)
    if args.live:
        return run_live_readonly(args.config, args.output, args.arm, args.marker_offset_m, args.points, args.mode, args.marker_id)
    if args.verify_live:
        return run_verify_live(args.config, args.output, args.arm, args.marker_offset_m, min(3, args.points), args.mode, args.marker_id)
    ap.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
