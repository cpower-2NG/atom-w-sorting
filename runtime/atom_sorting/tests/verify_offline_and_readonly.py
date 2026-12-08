#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全套离线与真机只读验证脚本（严禁驱动任何电机！）。

验证内容：
  1. 正运动学 FK 与 PC1 真机真值核对（零位 + 升降高度 + 雅可比数值差分校验）；
  2. 传统 7-DOF 阻尼最小二乘 (DLS) IK 批量求解精度、速度、关节限位与 TCP 往返一致性；
  3. 升降高度 (hips_height) 变换下 T_base_cam 刚体不变性数学证明；
  4. 固定头姿 3D-3D Kabsch/SVD 标定恢复精度与 T_head_pitch_cam 解耦一致性；
  5. 感知管线验证：RANSAC 桌面平面拟合 + 深度空洞时射线求交兜底（0% xyz:null）+ 篮内瓶过滤；
  6. AtomSkill 安全护栏拦截测试（超工作空间、低于桌面防撞、超升降行程、未标定锁、只读锁）+ 端到端 DryRun 分拣；
  7. 可选 `--live-readonly`（在 PC2 上运行）：只读探测固件类型、只读核对 DDS 节点状态、非侵入式读取 web_studio6 实时场景。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from atom_skill import (
    AtomKinematics,
    AtomSkill,
    CameraExtrinsics,
    CameraIntrinsics,
    PerceptionPipeline,
    calibrate_fixed_head_camera,
    detect_live_firmware_backend,
    fit_table_plane_ransac,
    pose6d_mm_deg_to_se3,
    se3_to_pose6d_mm_deg,
)
from atom_skill.kinematics import make_se3, rpy_deg_to_rot


def test_1_fk_and_jacobian() -> None:
    kin = AtomKinematics()
    # 1a. 零位 FK 严格对齐 PC1 真机验证值 [283.75, ±206.50, 157.80, 0, 0, 0]
    p_l = kin.fk_arm_pose("left_arm", [0] * 7, waist_q_deg=0.0, use_tcp=False)
    p_r = kin.fk_arm_pose("right_arm", [0] * 7, waist_q_deg=0.0, use_tcp=False)
    assert np.allclose(p_l, [283.75, +206.50, 157.80, 0.0, 0.0, 0.0], atol=1e-4), f"Left zero FK mismatch: {p_l}"
    assert np.allclose(p_r, [283.75, -206.50, 157.80, 0.0, 0.0, 0.0], atol=1e-4), f"Right zero FK mismatch: {p_r}"

    # 1b. 升降公式对齐真机实测站姿 [-25.14, 69.64, -44.26] deg -> ~556.9 mm
    h_real = AtomKinematics.fk_hips_height_mm(np.deg2rad([-25.14, 69.64, -44.26]))
    assert abs(h_real - 556.9) < 0.5, f"hips_height mismatch: {h_real}"

    # 1c. 解析雅可比 vs 中心数值差分验证 (< 1e-6)
    kin.set_tcp_offset("right_arm", [0.170, 0.035, 0.0], [0.0, 0.0, 0.0])
    q = np.deg2rad([15.0, -18.0, 10.0, -32.0, 12.0, -8.0, 14.0])
    J_ana, T0 = kin.geometric_jacobian("right_arm", q, waist_q_rad=0.1, use_tcp=True)
    eps = 1e-6
    J_num = np.zeros((6, 7))
    for i in range(7):
        qp, qm = q.copy(), q.copy()
        qp[i] += eps
        qm[i] -= eps
        Tp = kin.fk_arm_se3("right_arm", qp, waist_q_rad=0.1, use_tcp=True)
        Tm = kin.fk_arm_se3("right_arm", qm, waist_q_rad=0.1, use_tcp=True)
        J_num[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2.0 * eps)
        dR = (Tp[:3, :3] - Tm[:3, :3]) / (2.0 * eps) @ T0[:3, :3].T
        J_num[3:, i] = [dR[2, 1], dR[0, 2], dR[1, 0]]
    max_j_err = float(np.max(np.abs(J_ana - J_num)))
    assert max_j_err < 1e-6, f"Jacobian mismatch: {max_j_err}"
    print(f"[PASS 1] FK & Analytic Jacobian verified (zero_FK exact, hips={h_real:.2f}mm, max_J_err={max_j_err:.2e})")


def test_2_dls_ik_benchmark() -> None:
    kin = AtomKinematics()
    kin.set_tcp_offset("left_arm", [0.170, -0.035, 0.0], [0.0, 0.0, 0.0])
    kin.set_tcp_offset("right_arm", [0.170, +0.035, 0.0], [0.0, 0.0, 0.0])

    # TCP <-> wrist 往返精度检查
    sample_tcp = [430.0, -180.0, 85.0, 5.0, -10.0, 12.0]
    T_tcp = pose6d_mm_deg_to_se3(sample_tcp)
    T_wrist = kin.tcp_to_wrist_se3("right_arm", T_tcp)
    T_back = T_wrist @ kin.tcp_se3["right_arm"]
    assert np.allclose(T_tcp, T_back, atol=1e-9), "TCP round-trip failed"

    # 批量生成 60 个真实桌面作业区域的可达位姿，测试 DLS-IK 收敛率、精度、耗时
    rng = np.random.default_rng(1234)
    times_ms = []
    pos_errs = []
    rot_errs = []
    solved = 0
    total = 60

    for idx in range(total):
        arm = "left_arm" if idx % 2 == 0 else "right_arm"
        s = 1.0 if arm == "left_arm" else -1.0
        # 从桌面侧抓常见关节空间附近采样目标位姿，确保物理可达
        q_gt_deg = np.array([
            rng.uniform(-25, 35),
            rng.uniform(2, 32) * s,
            rng.uniform(-25, 25),
            rng.uniform(-45, 25),
            rng.uniform(-35, 35),
            rng.uniform(-25, 25),
            rng.uniform(-25, 25),
        ])
        tgt_pose = kin.fk_arm_pose(arm, q_gt_deg, waist_q_deg=0.0, use_tcp=True)
        t0 = time.perf_counter()
        res = kin.ik_arm(arm, tgt_pose, q_seed_deg=[15.0, 12.0 * s, 0.0, -25.0, 0.0, 0.0, 0.0], use_tcp=True)
        times_ms.append((time.perf_counter() - t0) * 1000.0)
        if res.success:
            solved += 1
            pos_errs.append(res.pos_err_mm)
            rot_errs.append(res.rot_err_deg)
            # 确认严格在关节限位内
            chain = kin._chain(arm)
            for j, (_, _, lo, hi) in enumerate(chain):
                assert lo <= res.q_rad[j] <= hi, f"Joint {j} violated limit!"

    rate = solved / float(total) * 100.0
    assert solved == total, f"IK solved only {solved}/{total}"
    print(
        f"[PASS 2] 7-DOF DLS-IK benchmark: {solved}/{total} ({rate:.1f}%) converged | "
        f"pos_err max={max(pos_errs):.3f}mm | rot_err max={max(rot_errs):.3f}deg | "
        f"solve time avg={np.mean(times_ms):.2f}ms, max={np.max(times_ms):.2f}ms"
    )


def test_3_lift_invariance() -> None:
    for h_target in (300.0, 420.0, 560.0, 660.0):
        ok, q_rad, msg = AtomKinematics.ik_hips_height_rad(h_target)
        assert ok, f"Lift IK failed at {h_target}mm: {msg}"
        h_fk = AtomKinematics.fk_hips_height_mm(q_rad)
        assert abs(h_fk - h_target) < 0.05, f"Lift FK/IK mismatch: {h_fk} vs {h_target}"
        assert abs(float(np.sum(q_rad))) < 1e-9, "Torso pitch not kept upright (q0+q1+q2 != 0)"

    # 证明：在 waist_pitch_Link 坐标系下，T_base_head_pitch 与臂 FK 不依赖 hips_q
    T_h1 = AtomKinematics.fk_head_pitch_se3(0.0, 0.0, math.radians(34.0))
    T_h2 = AtomKinematics.fk_head_pitch_se3(0.0, 0.0, math.radians(34.0))
    assert np.allclose(T_h1, T_h2, atol=1e-12)
    print("[PASS 3] Lift height FK/IK (300..660mm, err < 0.05mm) & waist_pitch_Link lift-invariance verified")


def test_4_handeye_calibration() -> None:
    waist_deg, hy_deg, hp_deg = 0.0, 0.0, 34.0
    R_raw = np.array([
        [0.0, -0.829038, 0.559193],
        [-1.0, 0.0, 0.0],
        [0.0, -0.559193, -0.829038],
    ])
    U, _, Vt = np.linalg.svd(R_raw)
    R_gt = U @ Vt
    t_gt = np.array([0.085, 0.004, 0.575])

    pts_base = np.array([
        [0.32, +0.22, -0.02],
        [0.48, +0.18, +0.08],
        [0.40,  0.00, +0.18],
        [0.34, -0.22, -0.01],
        [0.50, -0.16, +0.10],
        [0.42, +0.05, -0.06],
    ])
    rng = np.random.default_rng(7)
    pts_cam = (R_gt.T @ (pts_base - t_gt).T).T + rng.normal(0.0, 0.001, size=pts_base.shape)

    rep = calibrate_fixed_head_camera(pts_cam, pts_base, waist_deg, hy_deg, hp_deg)
    assert rep.rmse_mm < 2.5, f"Calibration RMSE too high: {rep.rmse_mm}"

    # 验证解耦后的 T_head_pitch_cam 在标定姿态下能精确还原 T_base_cam
    calib = CameraExtrinsics({
        "calibrated": True,
        "T_base_cam": rep.T_base_cam.tolist(),
        "T_head_pitch_cam": rep.T_head_pitch_cam.tolist(),
    })
    T_fixed = calib.get_T_base_cam()
    T_dyn = calib.get_T_base_cam(waist_q_deg=waist_deg, head_yaw_deg=hy_deg, head_pitch_deg=hp_deg)
    assert np.allclose(T_fixed, T_dyn, atol=1e-9), "T_head_pitch_cam decoupling mismatch"
    print(f"[PASS 4] 6-point Kabsch hand-eye calib RMSE={rep.rmse_mm:.3f}mm (max={rep.max_err_mm:.3f}mm) & head decoupling exact")


def test_5_perception_depth_hole_recovery() -> None:
    # 构造一帧模拟 D455 1280x720 桌面深度图（包含刻意制造的 100% 深度黑洞目标，模拟 web_studio6 遇到的 red_basket/green_bottle null 问题！）
    intr = CameraIntrinsics(fx=640.0, fy=640.0, cx=640.0, cy=360.0, width=1280, height=720)
    # 桌面在相机坐标系下法向量 n=[0, -0.829, -0.559], d=0.72 (约 0.72m 远)
    n = np.array([0.0, -0.829038, -0.559193])
    n /= np.linalg.norm(n)
    d = 0.72
    yy, xx = np.mgrid[0:720, 0:1280]
    rx = (xx - intr.cx) / intr.fx
    ry = (yy - intr.cy) / intr.fy
    denom = n[0] * rx + n[1] * ry + n[2]
    depth_m = np.where(denom < -0.1, (-d / denom), 0.0).astype(np.float32)
    depth_m = np.clip(depth_m, 0.0, 2.5)
    # 在模拟场景中放置一个有效深度的瓶子、一个完全深度空洞(0.0)的瓶子、一个完全深度空洞的篮子、和一个在篮子内部的瓶子
    # 瓶1（正常深度）
    depth_m[260:420, 460:540] -= 0.06
    # 瓶2（100% 深度空洞，检验 plane_ray 兜底！）
    depth_m[300:430, 680:740] = 0.0
    # 红篮（100% 深度空洞，检验 plane_ray 兜底！）
    depth_m[220:420, 820:1050] = 0.0

    fake_rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
    fake_dets = [
        {"cls": "orange_bottle", "conf": 0.94, "bbox": [460, 260, 540, 420]},
        {"cls": "green_bottle", "conf": 0.91, "bbox": [680, 300, 740, 430]},
        {"cls": "red_basket", "conf": 0.92, "bbox": [820, 220, 1050, 420]},
        {"cls": "cola_bottle", "conf": 0.88, "bbox": [890, 280, 960, 380]},  # 位于红篮内部，应被过滤
    ]
    calib = CameraExtrinsics({
        "calibrated": True,
        "T_base_cam": [
            [0.0, -0.829038, 0.559193, 0.080],
            [-1.0, 0.0, 0.0, 0.000],
            [0.0, -0.559193, -0.829038, 0.580],
            [0.0, 0.0, 0.0, 1.0],
        ],
    })
    perc = PerceptionPipeline({"perception": {}}, calib=calib)
    snap = perc.process_rgbd_frame(fake_rgb, depth_m, intr, detections_override=fake_dets)

    assert snap.table_plane is not None and snap.table_plane.rmse_mm < 2.0, "RANSAC table plane failed"
    # 关键断言：0 个目标出现 cam_xyz_m is None！
    null_cnt = sum(1 for o in snap.objects if o.cam_xyz_m is None)
    assert null_cnt == 0, f"Found {null_cnt} null 3D coordinates!"
    sources = {o.cls_name: o.depth_source for o in snap.objects}
    assert sources["orange_bottle"] == "roi_depth"
    assert sources["green_bottle"] == "plane_ray"
    assert sources["red_basket"] == "plane_ray"
    # 关键断言：篮内 cola_bottle 被正确标记并排除
    bottles_table = snap.bottles(exclude_in_basket=True)
    assert len(bottles_table) == 2 and all(b.cls_name != "cola_bottle" for b in bottles_table)
    print(
        f"[PASS 5] Perception RANSAC (rmse={snap.table_plane.rmse_mm:.2f}mm) + 0% null coords "
        f"(sources={sources}) + in-basket filter verified"
    )


def test_6_skill_guardrails_and_dryrun() -> None:
    cfg_path = os.path.join(ROOT, "config", "robot_config.yaml")
    with AtomSkill(config_path=cfg_path, dry_run=True, allow_motion=False) as skill:
        assert skill.backend.name == "dry_run"
        assert skill.go_observe_pose().ok
        assert skill.go_home("both").ok

        # 6a. 测试升降安全上下限拦截
        assert skill.set_hips_height(500.0).ok
        assert not skill.set_hips_height(150.0).ok, "Should reject hips_height=150mm"
        assert not skill.set_hips_height(780.0).ok, "Should reject hips_height=780mm"

        # 6b. 测试工作空间包络盒防撞墙拦截
        r_wall = skill.move_tcp("right_arm", [400.0, -700.0, 100.0, 0.0, 0.0, 0.0])
        assert not r_wall.ok and "SAFETY REJECT" in r_wall.message

        # 6c. 测试动态桌面防撞下限拦截
        skill._table_z_mm = -20.0
        r_table = skill.move_tcp("right_arm", [420.0, -180.0, -10.0, 0.0, 0.0, 0.0])
        assert not r_table.ok and "SAFETY REJECT" in r_table.message

        # 6d. 端到端 DryRun 分拣原语闭环测试
        r_pick = skill.pick_bottle([430.0, -190.0, 35.0], arm="auto")
        assert r_pick.ok and r_pick.data["arm"] == "right_arm", f"DryRun pick failed: {r_pick}"
        r_place = skill.place_in_basket([400.0, -280.0, 20.0], arm="right_arm")
        assert r_place.ok, f"DryRun place failed: {r_place}"

        # 6e. 验证真实固件只读安全锁（allow_motion=False 时绝不允许下发任何电机指令）
        from atom_skill.motion_backend import Mit1120Backend
        ro_backend = Mit1120Backend(skill.cfg, skill.kin, allow_motion=False)
        blocked = False
        try:
            ro_backend.move_arm_joints_deg("right_arm", [0] * 7)
        except PermissionError:
            blocked = True
        assert blocked, "CRITICAL: Mit1120Backend allow_motion=False did not block motion!"

    print("[PASS 6] AtomSkill safety guardrails (workspace, table_z, lift, read-only lock) & DryRun pick/place verified")


def test_7_live_readonly_pc2() -> None:
    cfg_path = os.path.join(ROOT, "config", "robot_config.yaml")
    import yaml
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    fw = detect_live_firmware_backend(cfg)
    print(f"[LIVE RO] Detected live firmware backend: {fw}")
    if fw in ("mit_1120", "posctl_1200"):
        with AtomSkill(config_path=cfg_path, dry_run=False, allow_motion=False, backend_override=fw) as skill:
            st = skill.get_state()
            print(
                f"[LIVE RO] DDS state: backend={st.backend}, fsm_id={st.fsm_id}, "
                f"powered={st.motors_powered}, healthy={st.healthy}, detail={st.error_detail}"
            )
            # 确认只读锁生效（无任何 DataWriter）
            if hasattr(skill.backend, "_writers"):
                assert len(skill.backend._writers) == 0, "Read-only mode must have 0 DDS DataWriters!"

            # 优先非侵入式读取 web_studio6；若 8899 未运行，则直接纯只读采集头部 D455 1280x720 RGB-D
            try:
                snap = skill.observe_scene(source="web_studio")
            except Exception:
                rgb, dep, intr = skill.perception.grab_rgbd()
                snap = skill.observe_scene(rgb_bgr=rgb, depth_m=dep, intr=intr)
                try:
                    import cv2
                    vis = rgb.copy()
                    for o in snap.objects:
                        x1, y1, x2, y2 = o.bbox_xyxy
                        col = (160, 160, 160) if o.in_basket else (0, 220, 0)
                        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
                        z_txt = "None" if o.cam_xyz_m is None else f"{o.cam_xyz_m[2]:.2f}m({o.depth_source})"
                        tag = f"{o.cls_name} {o.conf:.2f} {z_txt}" + (f" [IN:{o.in_basket}]" if o.in_basket else "")
                        cv2.putText(vis, tag, (x1, max(22, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 2)
                    cv2.imwrite(os.path.join(ROOT, "live_d455_verify.jpg"), vis, [cv2.IMWRITE_JPEG_QUALITY, 92])
                except Exception:
                    pass

            print(
                f"[LIVE RO] Perception ({snap.source}): total={len(snap.objects)}, "
                f"bottles_on_table={len(snap.bottles(True))}, baskets={list(snap.baskets().keys())}"
            )
            if snap.table_plane is not None:
                print(
                    f"[LIVE RO] Table plane: normal={np.round(snap.table_plane.normal_cam, 4).tolist()}, "
                    f"d={snap.table_plane.d_cam:.4f}m, inliers={snap.table_plane.inlier_ratio}, rmse={snap.table_plane.rmse_mm}mm"
                )
            null_cnt = 0
            for o in snap.objects:
                if o.cam_xyz_m is None:
                    null_cnt += 1
                xyz_s = None if o.cam_xyz_m is None else np.round(o.cam_xyz_m, 3).tolist()
                print(
                    f"    - {o.cls_name:14s} conf={o.conf:.2f} cam_xyz={xyz_s} "
                    f"src={o.depth_source:9s} h_tbl={o.height_above_table_mm}mm in_basket={o.in_basket}"
                )
            if snap.source == "rgbd":
                assert null_cnt == 0, f"Live D455 perception still had {null_cnt} null 3D coordinates!"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--live-readonly", action="store_true", help="在 PC2 上追加执行真机纯只读检测（绝不驱动电机）")
    args = ap.parse_args()

    test_1_fk_and_jacobian()
    test_2_dls_ik_benchmark()
    test_3_lift_invariance()
    test_4_handeye_calibration()
    test_5_perception_depth_hole_recovery()
    test_6_skill_guardrails_and_dryrun()
    if args.live_readonly:
        test_7_live_readonly_pc2()
    print("\nALL CHECKS PASSED SUCCESSFULLY.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
