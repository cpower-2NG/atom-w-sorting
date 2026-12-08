# -*- coding: utf-8 -*-
"""审查脚本 M（纯计算，只读）：从已有深度图量出桌面箱体。

思路（对应用户的方案）：
    桌子当成一个实心长方体：桌面 XY 范围内、从桌面高度往下到"足够深"，
    全部视为障碍。这样"手在桌外下方 -> 向桌内移动 -> 在桌内上升"这条
    路径无论从哪个方向接近，只要进入箱体就会被拦。

输出：基座系下的 x0/x1/y0/y1/z_top/z_bottom（mm），以及不同分位数的敏感性。
不碰相机、不碰 DDS。
"""
import json
import math
import sys

import numpy as np

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
import cv2  # noqa: E402
import yaml  # noqa: E402
import pipeline as PL  # noqa: E402
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402

PT = "/home/dobotpc2/pipeline_test/"
K = PL.K_D455
calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))


def load(tag):
    d = np.load(PT + tag + "_depth_m.npy").astype(np.float32)
    H, W = d.shape
    s = W / 1280.0
    intr = CameraIntrinsics(fx=K["fx"] * s, fy=K["fy"] * s, cx=K["cx"] * s, cy=K["cy"] * s,
                            width=W, height=H, depth_scale=0.001)
    pose = json.load(open(PT + tag + "_pose.json"))
    return d, intr, pose


for tag in ("live2", "live3"):
    d, intr, pose = load(tag)
    plane = fit_table_plane_ransac(d, intr)
    T = calib.get_T_base_cam(pose["waist_deg"], pose["head_deg"][0], pose["head_deg"][1])
    # 平面内点 -> 基座系
    ys, xs = np.mgrid[0:d.shape[0]:2, 0:d.shape[1]:2]
    zs = d[ys, xs]
    m = np.isfinite(zs) & (zs > 0.15) & (zs < 3.0)
    P = np.stack([(xs[m] - intr.cx) * zs[m] / intr.fx,
                  (ys[m] - intr.cy) * zs[m] / intr.fy, zs[m]], 1).astype(float)
    inl = np.abs(P @ np.asarray(plane.normal_cam) + plane.d_cam) < 0.012
    Pb = (T[:3, :3] @ P[inl].T).T * 1000.0 + T[:3, 3] * 1000.0
    zmed = float(np.median(Pb[:, 2]))
    # 横向只取桌面前方一带，避免把远处地面/墙算进来
    near = Pb[(Pb[:, 2] > zmed - 25) & (Pb[:, 2] < zmed + 25)]
    print("=" * 92)
    print("[%s] 位姿 waist=%.2f head=[%.2f %.2f]  平面内点 %d  桌面 z=%+.1f mm" % (
        tag, pose["waist_deg"], pose["head_deg"][0], pose["head_deg"][1], inl.sum(), zmed))
    for lo, hi in ((1, 99), (0.5, 99.5), (0.2, 99.8)):
        x0, x1 = np.percentile(near[:, 0], [lo, hi])
        y0, y1 = np.percentile(near[:, 1], [lo, hi])
        print("  %4.1f/%-4.1f%%: x[%6.0f, %6.0f]  y[%6.0f, %6.0f]  宽 %.0f x 深 %.0f mm" % (
            lo, hi, x0, x1, y0, y1, y1 - y0, x1 - x0))
    print("  点数 %d   x 直方图(50mm bins):" % len(near))
    hist, edges = np.histogram(near[:, 0], bins=np.arange(0, 1200, 50))
    for h, e in zip(hist, edges):
        if h > 0:
            print("      x=%4.0f  %s" % (e, "#" * max(1, int(h / max(1, hist.max()) * 40))))
    # 按 x 分带看 y 范围（桌腿/边缘会收窄）
    print("  分带 y 范围（2~98%）：")
    for a in range(200, 900, 100):
        q = near[(near[:, 0] >= a) & (near[:, 0] < a + 100)]
        if len(q) < 50:
            continue
        print("      x[%3d,%3d) n=%5d  y[%6.0f, %6.0f]  z p50=%+.0f" % (
            a, a + 100, len(q), np.percentile(q[:, 1], 2), np.percentile(q[:, 1], 98), np.median(q[:, 2])))

print()
print("[说明] 建议箱体：x 取 0.5/99.5 分位再外扩 20mm；y 同理；z_top=桌面+3mm；z_bottom=桌面-500mm")
print("       （桌面到地约 820mm；取 -500 已覆盖手的最低可达 z≈-270，且不会把机身算进去）")
