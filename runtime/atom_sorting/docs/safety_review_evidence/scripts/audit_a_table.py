# -*- coding: utf-8 -*-
"""审查脚本 A（纯计算，只读）：桌面基准可靠性。

用今天保存的真实深度图，量化：
  A1. 每帧 RANSAC 桌面在基座系里的高度 / 倾斜 / 离散度
  A2. 图像与位姿错配时，桌面高度估计会偏多少
  A3. 感知给的 tz（质心高度）与抓取工作区内真实桌面的最大偏差
  A4. CollisionVolume 自身估计的桌面法向与高度
不碰相机、不碰 DDS、不写项目目录。
"""
import json
import math
import sys

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
from atom_skill.kinematics import AtomKinematics  # noqa: E402
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402
from atom_skill.collision_volume import CollisionVolume  # noqa: E402
import pipeline as PL  # noqa: E402

PT = "/home/dobotpc2/pipeline_test/"
calib_dict = yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8"))
calib = CameraExtrinsics(calib_dict)


def intr_for(d):
    H, W = d.shape
    s = W / 1280.0
    return CameraIntrinsics(fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s,
                            cx=PL.K_D455["cx"] * s, cy=PL.K_D455["cy"] * s,
                            width=W, height=H, depth_scale=0.001, serial="254122304597")


def cam_pts(d, intr, roi=(0.12, 0.88, 0.22, 0.92)):
    """复现 fit_table_plane_ransac 的取点方式，返回相机系点 (m)。"""
    H, W = d.shape
    x0, x1 = int(W * roi[0]), int(W * roi[1])
    y0, y1 = int(H * roi[2]), int(H * roi[3])
    step = max(2, min(H, W) // 120)
    ys, xs = np.mgrid[y0:y1:step, x0:x1:step]
    zs = d[ys, xs]
    m = (zs > 0.40) & (zs < 1.80) & np.isfinite(zs)
    u = xs[m].astype(np.float64)
    v = ys[m].astype(np.float64)
    z = zs[m].astype(np.float64)
    return np.stack([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z], axis=1)


def to_base(P_cam_m, waist, head):
    T = calib.get_T_base_cam(waist, head[0], head[1])
    return (T[:3, :3] @ P_cam_m.T).T * 1000.0 + (T[:3, 3] * 1000.0)[None, :]


poses = {
    "P1=plan.json(w3.81,h28.3)": (3.8087866887659105, [-1.294, 28.306]),
}
for tag in ("live2", "live3"):
    j = json.load(open(PT + tag + "_pose.json"))
    poses["P_%s(w%.1f,h%.1f)" % (tag, j["waist_deg"], j["head_deg"][1])] = (j["waist_deg"], j["head_deg"])

frames = {"live1": np.load(PT + "live1_depth_m.npy").astype(np.float32),
          "live2": np.load(PT + "live2_depth_m.npy").astype(np.float32),
          "live3": np.load(PT + "live3_depth_m.npy").astype(np.float32)}

print("=" * 88)
print("A1/A3  每帧：RANSAC 桌面在基座系(waist_pitch_Link)的高度 / 倾斜 / 工作区内偏差")
print("=" * 88)
pair = {"live1": "P1=plan.json(w3.81,h28.3)", "live2": "P_%s" % "live2(w%.1f,h%.1f)" % (
    json.load(open(PT + "live2_pose.json"))["waist_deg"], json.load(open(PT + "live2_pose.json"))["head_deg"][1]),
    "live3": "P_%s" % "live3(w%.1f,h%.1f)" % (
    json.load(open(PT + "live3_pose.json"))["waist_deg"], json.load(open(PT + "live3_pose.json"))["head_deg"][1])}

results = {}
for tag, d in frames.items():
    intr = intr_for(d)
    pk = pair[tag]
    waist, head = poses[pk]
    plane = fit_table_plane_ransac(d, intr)
    if plane is None:
        print("  %-6s %s -> 桌面拟合失败" % (tag, pk))
        continue
    Pc = cam_pts(d, intr)
    inl = np.abs(Pc @ plane.normal_cam + plane.d_cam) < 0.012
    plane.z_base_mm = float(to_base(np.array([plane.centroid_cam]), waist, head)[0][2])   # 与 pipeline.detect_and_locate 同式
    Pb = to_base(Pc[inl], waist, head)
    # 工作区附近的桌面内点
    ws = Pb[(Pb[:, 0] > 150) & (Pb[:, 0] < 750) & (np.abs(Pb[:, 1]) < 500)]
    a, b = np.polyfit(ws[:, 0], ws[:, 2], 1)          # z = a*x + b
    c = ws.mean(0)
    _, _, vh = np.linalg.svd(ws - c)
    n = vh[-1]
    n = n if n[2] > 0 else -n
    tilt = math.degrees(math.acos(min(1.0, n[2])))
    results[tag] = dict(tz=plane.z_base_mm, a=a, b=b, tilt=tilt, n=n)
    print("  [%s] 位姿 %s" % (tag, pk))
    print("     感知 tz(质心高度) = %+.1f mm | 内点率 %.1f%% | 平面拟合残差 %.2f mm"
          % (plane.z_base_mm, plane.inlier_ratio * 100, plane.rmse_mm))
    print("     基座系内点 z: p5=%+.1f  p50=%+.1f  p95=%+.1f mm  (n=%d)"
          % (np.percentile(ws[:, 2], 5), np.percentile(ws[:, 2], 50), np.percentile(ws[:, 2], 95), len(ws)))
    print("     桌面在基座系的倾斜 = %.1f deg (法向 [%+.3f %+.3f %+.3f])  -> 沿 X 坡度 %+.1f mm / 100mm"
          % (tilt, n[0], n[1], n[2], a * 100.0))
    zs = "  ".join("x=%d:%+.1f" % (x, a * x + b) for x in (250, 400, 550, 620))
    print("     回归桌面高度: " + zs + " mm")
    dev = [abs(a * x + b - plane.z_base_mm) for x in (250, 400, 550, 620)]
    print("     >> tz 标量相对工作区(x250~620)真实桌面的最大偏差 = %.1f mm   (护栏余量仅 25+20=45 mm)"
          % max(dev))

print()
print("=" * 88)
print("A2  图像 × 位姿 错配矩阵：感知 tz(质心高度) [mm]   (行=图像, 列=解算用位姿)")
print("=" * 88)
keys = list(poses.keys())
print("  %-8s" % "" + "".join("%26s" % k for k in keys))
for ftag, d in frames.items():
    intr = intr_for(d)
    row = "  %-8s" % ftag
    for pk in keys:
        waist, head = poses[pk]
        plane = fit_table_plane_ransac(d, intr)
        if plane is None:
            row += "%26s" % "FAIL"
        else:
            Pb = to_base(np.array([plane.centroid_cam]), waist, head)[0]
            mark = "  <-- 正确配对" if pk == pair[ftag] else ""
            row += "%26s" % ("%+.1f%s" % (Pb[2], mark))
    print(row)

print()
print("=" * 88)
print("A4  CollisionVolume 估计的桌面（局部系法向/原点高度）")
print("=" * 88)
for ftag, d in frames.items():
    intr = intr_for(d)
    waist, head = poses[pair[ftag]]
    T = calib.get_T_base_cam(waist, head[0], head[1])
    try:
        cv = CollisionVolume(cell_mm=10.0).build(d, intr, T)
        s = cv.summary()
        print("  [%s] table_z_base=%+.1f mm | 法向(基座系)=%s (倾角 %.1f deg) | 内点率 %.1f%% | 高度 p50=%.1f p95=%.1f"
              % (ftag, s["table_z_base_mm"], s["table_normal_base"],
                 math.degrees(math.acos(min(1.0, s["table_normal_base"][2]))), s["inlier_ratio"] * 100,
                 s["height_p50_mm"], s["height_p95_mm"]))
    except Exception as e:
        print("  [%s] 构建失败: %s" % (ftag, e))

print()
print("=" * 88)
print("A5  ROI 敏感性：把画面下部(可能的地面)排除后重新拟合，tz 是否变化")
print("=" * 88)
for ftag, d in frames.items():
    intr = intr_for(d)
    waist, head = poses[pair[ftag]]
    out = []
    for roi in ((0.12, 0.88, 0.22, 0.92), (0.12, 0.88, 0.30, 0.70), (0.12, 0.88, 0.40, 0.62)):
        pl = fit_table_plane_ransac(d, intr, roi_frac=roi)
        if pl is None:
            out.append("ROI%s:FAIL" % (roi[2:],))
            continue
        Pb = to_base(np.array([pl.centroid_cam]), waist, head)[0]
        out.append("ROI v%.0f-%.0f%%: tz=%+.1f (内点%.0f%% 残差%.1f)"
                   % (roi[2] * 100, roi[3] * 100, Pb[2], pl.inlier_ratio * 100, pl.rmse_mm))
    print("  [%s]" % ftag)
    for o in out:
        print("     " + o)
print("\n[审查脚本 A 结束 · 纯计算，未触碰相机/DDS]")
