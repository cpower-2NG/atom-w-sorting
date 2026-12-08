# -*- coding: utf-8 -*-
"""审查脚本 H（纯计算，只读）：用组员 14:43 新采的同秒数据 live4（图 + 位姿）再验一次相机位姿模型。
不碰相机、不碰 DDS（位姿直接读 live4_pose.json）。"""
import json
import math
import os
import sys
import time

import numpy as np

ROOT = "/home/dobotpc2/atom_sorting"
PT = "/home/dobotpc2/pipeline_test/"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
import cv2  # noqa: E402
import yaml  # noqa: E402
import pipeline as PL  # noqa: E402
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402

calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))
K = PL.K_D455
P = json.load(open(PT + "live4_pose.json"))
for f in ("live4_rgb.png", "live4_depth_m.npy", "live4_pose.json"):
    print("  %-20s mtime %s" % (f, time.strftime("%H:%M:%S", time.localtime(os.path.getmtime(PT + f)))))
print("  live4 位姿:", json.dumps(P, ensure_ascii=False))

img = cv2.imread(PT + "live4_rgb.png")
d = np.load(PT + "live4_depth_m.npy").astype(np.float32)
H, W = d.shape
s = W / 1280.0
intr = CameraIntrinsics(fx=K["fx"] * s, fy=K["fy"] * s, cx=K["cx"] * s, cy=K["cy"] * s, width=W, height=H, depth_scale=0.001)


def T_of(w, hy, hp):
    return calib.get_T_base_cam(w, hy, hp)


T = T_of(P["waist_deg"], P["head_deg"][0], P["head_deg"][1])
plane = fit_table_plane_ransac(d, intr)
n = np.asarray(plane.normal_cam, float)
meas = math.degrees(math.acos(np.clip(-n[1], -1, 1)))
model = math.degrees(math.asin(np.clip(-T[2, 2], -1, 1)))
nb = T[:3, :3] @ n
nb /= np.linalg.norm(nb)
tilt = math.degrees(math.acos(np.clip(nb[2], -1, 1)))
zb = calib.cam_point_to_base_mm(plane.centroid_cam, waist_q_deg=P["waist_deg"], head_yaw_deg=P["head_deg"][0], head_pitch_deg=P["head_deg"][1])[2]
print()
print("=" * 88)
print("H1  live4 同秒验证")
print("=" * 88)
print("  读数: 腰 %.2f°  头 yaw %.2f° pitch %.2f°  髋 %.1f mm  fsm %s" % (P["waist_deg"], P["head_deg"][0], P["head_deg"][1], P.get("hips_height_mm", float("nan")), P.get("fsm_id")))
print("  实测光轴-最大平面 = %.2f°   模型(该读数) = %.2f°   差 %+.2f°" % (meas, model, meas - model))
print("  该平面在基座系倾角 = %.2f°  法向 %s" % (tilt, np.round(nb, 4).tolist()))
print("  平面质心高度(基座系) = %+.1f mm   内点率 %.1f%%  残差 %.2f mm   深度质心 %.3f m" % (zb, plane.inlier_ratio * 100, plane.rmse_mm, plane.centroid_cam[2]))
best = (None, 999.0)
for hp in np.arange(15.0, 60.0, 0.05):
    b = T_of(P["waist_deg"], P["head_deg"][0], float(hp))[:3, :3] @ n
    b /= np.linalg.norm(b)
    t = math.degrees(math.acos(np.clip(b[2], -1, 1)))
    if t < best[1]:
        best = (float(hp), t)
print("  若只动头 pitch 把该平面摆平: 需要 %.2f° (残差 %.2f°)；与同秒读数 %.2f° 相差 %+.2f°" % (best[0], best[1], P["head_deg"][1], P["head_deg"][1] - best[0]))

print()
print("=" * 88)
print("H2  live4 检测结果（项目自己的 detect_and_locate，同秒位姿）")
print("=" * 88)
objs, _ = PL.detect_and_locate(img, d, intr, calib, P["waist_deg"], P["head_deg"])
print("  桌面 z = %+.1f mm" % zb)
for o in objs:
    if o["base_xyz_mm"] is None:
        continue
    b = o["base_xyz_mm"]
    print("  %-14s conf=%.2f  基座系 [%6.1f %6.1f %6.1f]  高出桌面 %+6.1f mm %s" % (o["cls"], o["conf"], b[0], b[1], b[2], b[2] - zb, "(在篮内)" if o.get("in_basket") else ""))

print()
print("=" * 88)
print("H3  桌面近边/范围（同秒位姿，和 12:27 那帧对比）")
print("=" * 88)
y0, y1, x0, x1 = int(H * 0.22), int(H * 0.92), int(W * 0.12), int(W * 0.88)
step = max(2, min(H, W) // 120)
ys, xs = np.mgrid[y0:y1:step, x0:x1:step]
zs = d[ys, xs]
m = (zs > 0.40) & (zs < 1.80) & np.isfinite(zs)
Pc = np.stack([(xs[m] - intr.cx) * zs[m] / intr.fx, (ys[m] - intr.cy) * zs[m] / intr.fy, zs[m]], 1).astype(float)
inl = np.abs(Pc @ n + plane.d_cam) < 0.012
R, t = T[:3, :3], T[:3, 3] * 1000.0
Pb = (R @ Pc[inl].T).T * 1000.0 + t[None, :]
ws = Pb[(Pb[:, 0] > 150) & (Pb[:, 0] < 750) & (np.abs(Pb[:, 1]) < 500)]
if len(ws):
    print("  内点 %d 个 -> 工作区内 %d 个: x [%.0f .. %.0f]  y [%.0f .. %.0f]  z p5/p50/p95 = %+.1f / %+.1f / %+.1f mm" % (
        inl.sum(), len(ws), np.percentile(ws[:, 0], 0.5), np.percentile(ws[:, 0], 99.5), np.percentile(ws[:, 1], 0.5), np.percentile(ws[:, 1], 99.5),
        np.percentile(ws[:, 2], 5), np.percentile(ws[:, 2], 50), np.percentile(ws[:, 2], 95)))
    print("  近边 x(0.5 分位) ≈ %.0f mm   （12:27 那帧: 近边 259 mm, 桌面 -48.6 mm）" % np.percentile(ws[:, 0], 0.5))
else:
    print("  工作区内没有平面内点（最大平面可能不是桌面）")
print("\n[审查脚本 H 结束 · 纯计算，未触碰相机/DDS]")
