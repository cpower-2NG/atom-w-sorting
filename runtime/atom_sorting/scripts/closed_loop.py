# -*- coding: utf-8 -*-
"""视觉抓取闭环（阶段1：只测量，不运动）

一帧 → YOLO 检测 → 点云拟合瓶轴 → 桌面/防撞体积 → 可达性 → 抓取+投放规划

本阶段只输出测量与规划结果，ALLOW_MOTION=False 硬锁，绝不创建 DataWriter。
"""
from __future__ import annotations
import json
import os
import sys
import time

import numpy as np

ALLOW_MOTION = False
OUT = "/home/dobotpc2/pipeline_test"


# ---------------------------------------------------------------- 圆柱拟合
def fit_circle_xy(P):
    A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
    b = -(P[:, 0] ** 2 + P[:, 1] ** 2)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    D, E, F = sol
    cx, cy = -D / 2.0, -E / 2.0
    r = np.sqrt(max(cx * cx + cy * cy - F, 1e-9))
    return np.array([cx, cy]), float(r)


def ransac_circle(P, iters=400, tol=2.5, seed=0):
    rng = np.random.default_rng(seed)
    n = len(P)
    if n < 10:
        c, r = fit_circle_xy(P)
        return c, r, np.ones(n, bool), 0
    best = None
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        try:
            c, r = fit_circle_xy(P[idx])
        except Exception:
            continue
        if not (5.0 < r < 100.0):
            continue
        d = np.abs(np.linalg.norm(P[:, :2] - c, axis=1) - r)
        m = d < tol
        k = int(m.sum())
        if best is None or k > best[0]:
            best = (k, c, r, m)
    if best is None:
        c, r = fit_circle_xy(P)
        return c, r, np.ones(n, bool), 0
    k, c, r, m = best
    if m.sum() >= 10:
        c, r = fit_circle_xy(P[m])
    return c, float(r), m, k


def measure_bottle(depth, intr, T_bc, bbox, table_z, name=""):
    """从检测框提取瓶子点云 → 轴心/半径/高度"""
    H, W = depth.shape
    x1, y1, x2, y2 = [int(v) for v in bbox]
    x1, x2 = max(0, x1 - 3), min(W - 1, x2 + 3)
    y1, y2 = max(0, y1 - 3), min(H - 1, y2 + 3)
    roi = depth[y1:y2, x1:x2]
    vv, uu = np.mgrid[y1:y2, x1:x2]
    m = (roi > 0.20) & (roi < 1.30) & np.isfinite(roi)
    if m.sum() < 30:
        return None
    z = roi[m].astype(np.float64)
    u = uu[m].astype(np.float64)
    v = vv[m].astype(np.float64)
    X = (u - intr.cx) * z / intr.fx
    Y = (v - intr.cy) * z / intr.fy
    Pc = np.stack([X, Y, z], axis=1)
    Pb = (T_bc[:3, :3] @ Pc.T).T + T_bc[:3, 3]
    Pb *= 1000.0

    # 去掉桌面附近（低于桌面+25mm）与过高的背景
    keep = Pb[:, 2] > (table_z + 25.0)
    Pb2 = Pb[keep]
    if len(Pb2) < 30:
        return None
    # 去掉离群背景（按 z 的中位数 ±80mm 收窄）
    zmed = np.median(Pb2[:, 2])
    Pb3 = Pb2[np.abs(Pb2[:, 2] - zmed) < 90.0]
    if len(Pb3) < 25:
        Pb3 = Pb2

    c, r, inl, ninl = ransac_circle(Pb3[:, :2], seed=1)
    Pin = Pb3[inl]
    z_low = float(np.percentile(Pin[:, 2], 2))
    z_high = float(np.percentile(Pin[:, 2], 98))
    return {
        "name": name, "axis_xy": [round(float(c[0]), 1), round(float(c[1]), 1)],
        "radius_mm": round(float(r), 1),
        "z_low": round(z_low, 1), "z_high": round(z_high, 1),
        "height_mm": round(z_high - z_low, 1),
        "n_points": int(len(Pb3)), "n_inliers": int(ninl),
        "inlier_ratio": round(float(ninl) / max(1, len(Pb3)), 2),
        "z_median": round(float(np.median(Pin[:, 2])), 1),
    }


def main():
    sys.path.insert(0, "/home/dobotpc2/atom_sorting")
    sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
    os.chdir("/home/dobotpc2/atom_sorting")
    import pipeline as PL
    import cv2
    from atom_skill.collision_volume import CollisionVolume

    assert ALLOW_MOTION is False

    cfg, calib_dict, kin, calib, perc = PL.load_runtime()

    print("=" * 80)
    print("视觉抓取闭环 —— 阶段1（测量 + 规划，不下发任何指令）")
    print("=" * 80)
    print("  calibrated = %s | T_head_pitch_cam = %s"
          % (calib.calibrated, "OK" if calib.T_head_pitch_cam is not None else "缺失"))

    # ---------- 1. 原子化抓帧 ----------
    print("\n[1] 取一帧（同时锁定关节角）")
    t0 = time.time()
    color, depth, intr, pose, meta = PL.grab_frame_with_pose(warmup=12)
    print("    %.1fs  漂移 %.3f°  tries=%d  %s"
          % (time.time() - t0, meta["drift_deg"], meta["tries"],
             "STABLE" if meta.get("stable") else "!! 不稳定"))
    waist = float(pose["waist_deg"])
    head = [float(v) for v in pose["head_deg"]]
    print("    腰=%.2f°  头=[%.2f, %.2f]°  臀高=%.1fmm"
          % (waist, head[0], head[1], pose["hips_height_mm"]))
    print("    右臂=%s°" % [round(v, 1) for v in pose["right_arm_deg"]])
    print("    内参 fx=%.1f fy=%.1f cx=%.1f cy=%.1f  %dx%d"
          % (intr.fx, intr.fy, intr.cx, intr.cy, intr.width, intr.height))
    cv2.imwrite(OUT + "/cl_rgb.png", color)
    np.save(OUT + "/cl_depth_m.npy", depth)

    # ---------- 2. 防撞体积 + 桌面高度 ----------
    print("\n[2] 桌面基准与防撞体积")
    T_bc = calib.get_T_base_cam(waist, head[0], head[1])
    cam_p = T_bc[:3, 3] * 1000
    print("    相机位姿(基座) = [%.1f %.1f %.1f] mm" % tuple(cam_p))

    cvol = None
    try:
        cvol = CollisionVolume(cell_mm=10.0).build(depth, intr, T_bc)
        s = cvol.summary()
        print("    防撞体积 %dx%d 格(%.0fmm) 覆盖%.0f%% 障碍%d格 最高%.0fmm"
              % (s["grid"][1], s["grid"][0], s["cell_mm"], s["coverage"] * 100,
                 s["obstacle_cells"], s["max_obstacle_mm"] or 0))
        cvol.render(OUT + "/cl_cvol.png")
    except Exception as e:
        print("    !! 构建失败: %s" % e)

    objs, plane = PL.detect_and_locate(color, depth, intr, calib, waist, head, conf=0.25)
    tz, tz_src = PL.robust_table_z(calib, waist, head, depth, intr, plane=plane, cvol=cvol)
    print("    桌面高度 = %.1f mm  (来源 %s)" % (tz, tz_src))
    if plane is not None:
        print("    RANSAC 平面: 内点率%.0f%% 残差%.2fmm 质心z_base=%.1f"
              % (plane.inlier_ratio * 100, plane.rmse_mm, plane.z_base_mm))

    # ---------- 3. 检测 + 拟合瓶轴 ----------
    print("\n[3] 检测与瓶轴拟合")
    print("    %-15s %5s %-24s %-8s %s" % ("类别", "conf", "ROI点", "来源", "在篮内"))
    print("    " + "-" * 74)
    for o in sorted(objs, key=lambda x: -x["conf"]):
        b = o["base_xyz_mm"]
        bs = "[  ---   ---   --- ]" if b is None else "[%7.1f %7.1f %7.1f]" % tuple(b)
        print("    %-15s %5.2f %-24s %-8s %s"
              % (o["cls"], o["conf"], bs, o["depth_source"], o.get("in_basket")))

    measured = []
    for o in objs:
        if "bottle" not in o["cls"] or o["base_xyz_mm"] is None:
            continue
        mm = measure_bottle(depth, intr, T_bc, o["bbox"], tz, o["cls"])
        if mm is None:
            print("\n    %s: 点云不足，无法拟合" % o["cls"])
            continue
        rd = float(np.hypot(mm["axis_xy"][0], mm["axis_xy"][1]))
        mm["reach_radius"] = round(rd, 1)
        mm["obj"] = o
        measured.append(mm)
        print("\n    %s (conf=%.2f)" % (o["cls"], o["conf"]))
        print("      轴心 XY   = [%.1f, %.1f]   半径 %.1f mm" % (mm["axis_xy"][0], mm["axis_xy"][1], mm["radius_mm"]))
        print("      高度      = %.1f mm (z %.1f → %.1f, 桌面 %.1f)"
              % (mm["height_mm"], mm["z_low"], mm["z_high"], tz))
        print("      点云      = %d 点 / 内点 %d (%.0f%%)"
              % (mm["n_points"], mm["n_inliers"], mm["inlier_ratio"] * 100))
        print("      距基座原点 = %.0f mm  (右臂最大伸展 1188)" % rd)
        roi_xy = o["base_xyz_mm"][:2]
        print("      与 ROI 单点偏差 = %.1f mm"
              % float(np.hypot(mm["axis_xy"][0] - roi_xy[0], mm["axis_xy"][1] - roi_xy[1])))

    json.dump({"pose": pose, "table_z": tz, "table_z_src": tz_src,
               "objects": objs, "measured": [{k: v for k, v in m.items() if k != "obj"}
                                              for m in measured]},
              open(OUT + "/cl_measure.json", "w"), indent=2, ensure_ascii=False)
    print("\n    已保存 cl_measure.json / cl_rgb.png / cl_depth_m.npy")
    print("\n[ALLOW_MOTION=False] 未下发任何指令")


if __name__ == "__main__":
    sys.exit(main())
