# -*- coding: utf-8 -*-
"""复核（纯计算，仅用已保存的数据）：'相机俯角 62°' 与 '模型 50°' 是不是 90° 的定义差？

  V1 合成自检：造一个已知俯角 θ 的相机去看水平面，走项目自己的 RANSAC，
     看 acos(-n.y) / acos(|n.z|) 各等于什么 —— 不依赖任何真实数据
  V2 真实帧：同一法向的两种读数（轴-平面 / 轴-法向）
  V3 模型：项目自己的 get_T_base_cam 在头 28.3° / 39.75° 下的相机俯角
  V4 "同法向 ⇒ 同相机姿态"：11:49~12:27 五帧法向一致，而头读数变了 11.5°
"""
import json
import math
import sys
import time

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
PT = "/home/dobotpc2/pipeline_test/"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402
import pipeline as PL  # noqa: E402
import cv2  # noqa: E402

K = PL.K_D455
intr1280 = CameraIntrinsics(fx=K["fx"], fy=K["fy"], cx=K["cx"], cy=K["cy"], width=1280, height=720, depth_scale=0.001)


def cam_axes(theta_deg):
    t = math.radians(theta_deg)
    Zc = np.array([math.cos(t), 0.0, -math.sin(t)])      # 光轴：前下方
    Yc = np.array([-math.sin(t), 0.0, -math.cos(t)])     # 图像向下方向
    Xc = np.cross(Yc, Zc)
    return np.stack([Xc, Yc, Zc], axis=1)                # 列 = 相机轴在世界系(前/左/上)


def synth_depth(theta_deg, h=0.67, W=1280, H=720):
    R = cam_axes(theta_deg)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    r = np.stack([(u - K["cx"]) / K["fx"], (v - K["cy"]) / K["fy"], np.ones_like(u, dtype=float)], axis=-1)
    d = r @ R.T                                           # 相机系射线 -> 世界系
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -h / d[..., 2]
    z = np.where(d[..., 2] < 0, t, 0.0)
    z[(z < 0.25) | (z > 1.6)] = 0.0
    return z.astype(np.float32), R


print("=" * 92)
print("V1  合成自检：相机俯角已知为 θ，看 0.67 m 下的水平面，走项目自己的 fit_table_plane_ransac")
print("=" * 92)
print("  %6s | %14s | %16s | %10s | %s" % ("真值θ", "acos(-n.y)", "acos(|n.z|)轴-法向", "两者之和", "内点率/残差"))
for th in (28.3, 50.0, 62.0, 39.75):
    d, R = synth_depth(th)
    pl = fit_table_plane_ransac(d, intr1280)
    a1 = math.degrees(math.acos(np.clip(-pl.normal_cam[1], -1, 1)))
    a2 = math.degrees(math.acos(np.clip(abs(pl.normal_cam[2]), 0, 1)))
    print("  %6.2f | %14.2f | %16.2f | %10.2f | %.0f%% / %.2f mm" % (th, a1, a2, a1 + a2, pl.inlier_ratio * 100, pl.rmse_mm))
print("  -> acos(-n.y) 就是'光轴与水平面的夹角'(=俯角)；acos(|n.z|) 是它的余角。两个读数量的是同一件事。")

print()
print("=" * 92)
print("V2/V3  真实帧 vs 模型：把两种读数都摆出来，看哪种配对能对上")
print("=" * 92)
calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))


def model_pitch(waist, hy, hp):
    T = calib.get_T_base_cam(waist, hy, hp)
    return math.degrees(math.asin(np.clip(-T[2, 2], -1, 1))), T


def load_depth(tag):
    if tag.startswith("live"):
        d = np.load(PT + tag + "_depth_m.npy").astype(np.float32)
    else:
        d = cv2.imread(PT + tag + "_depth.png", cv2.IMREAD_UNCHANGED).astype(np.float32)
        d = d / 1000.0 if d.max() > 20 else d
    H, W = d.shape
    s = W / 1280.0
    return d, CameraIntrinsics(fx=K["fx"] * s, fy=K["fy"] * s, cx=K["cx"] * s, cy=K["cy"] * s, width=W, height=H, depth_scale=0.001)


frames = {}
for tag in ("n_030", "live1", "live2"):
    d, intr = load_depth(tag)
    pl = fit_table_plane_ransac(d, intr)
    frames[tag] = pl.normal_cam

m28, T28 = model_pitch(3.81, -1.29, 28.306)
m39, T39 = model_pitch(-12.46, -2.7, 39.75)
print("  模型(项目 get_T_base_cam)：头 28.3° -> 光轴俯角 %.1f°（光轴与竖直夹角 %.1f°）" % (m28, 90 - m28))
print("                        头 39.75° -> 光轴俯角 %.1f°（光轴与竖直夹角 %.1f°）" % (m39, 90 - m39))
print()
print("  %-6s | %-22s | %-22s | %-30s" % ("帧", "实测: 光轴-水平面", "实测: 光轴-法向(竖直)", "模型把该桌面法向放到腰系后的倾角"))
for tag, n in frames.items():
    a1 = math.degrees(math.acos(np.clip(-n[1], -1, 1)))
    a2 = math.degrees(math.acos(np.clip(abs(n[2]), 0, 1)))
    nb28 = T28[:3, :3] @ n
    nb39 = T39[:3, :3] @ n
    print("  %-6s | %22.2f | %22.2f | 头28.3°: %5.2f°   头39.75°: %5.2f°" % (
        tag, a1, a2, math.degrees(math.acos(np.clip(nb28[2], -1, 1))), math.degrees(math.acos(np.clip(nb39[2], -1, 1)))))
n = frames["live1"]
a1 = math.degrees(math.acos(-n[1]))
a2 = math.degrees(math.acos(abs(n[2])))
print()
print("  同口径配对（都量'光轴-水平面' 或 都量'光轴-竖直'）：")
print("     头28.3° : |%.1f - %.1f| = %.1f°   |%.1f - %.1f| = %.1f°" % (a1, m28, abs(a1 - m28), a2, 90 - m28, abs(a2 - (90 - m28))))
print("     头39.75°: |%.1f - %.1f| = %.1f°   |%.1f - %.1f| = %.1f°" % (a1, m39, abs(a1 - m39), a2, 90 - m39, abs(a2 - (90 - m39))))
print("  按'90° 定义差'去配（一个量水平边、一个量竖直边）：")
print("     头28.3° : |%.1f - %.1f| = %.1f°   |%.1f - %.1f| = %.1f°" % (a1, 90 - m28, abs(a1 - (90 - m28)), a2, m28, abs(a2 - m28)))

print()
print("=" * 92)
print("V4  不涉及任何角度定义的判据：图像里桌面法向相同 ⇔ 相机姿态相同")
print("=" * 92)
tags = ("n_010", "n_030", "n_050", "live1", "live2")
ns = {}
for tag in tags:
    d, intr = load_depth(tag)
    ns[tag] = fit_table_plane_ransac(d, intr).normal_cam
ref = ns["n_030"]
print("  %-6s %-22s %s" % ("帧", "相机系法向", "与 n_030 的夹角"))
for tag in tags:
    print("  %-6s [%+.4f %+.4f %+.4f]  %.2f°" % (tag, *ns[tag], math.degrees(math.acos(np.clip(ns[tag] @ ref, -1, 1)))))
print("  这五帧跨越 11:49 ~ 12:27。若头在 12:05~12:27 间确实从 28.31° 垂到 39.75°（+11.5°），")
print("  相机随头转动，后拍的帧里桌面法向必然转约 11.5°；实测最大只差 %.2f°。" % max(
    math.degrees(math.acos(np.clip(ns[t] @ ref, -1, 1))) for t in tags))
print("  90-62 的巧合：各帧'光轴-竖直' = %s；头读数却是常数 28.2~28.3。" % ", ".join(
    "%.1f" % math.degrees(math.acos(abs(ns[t][2]))) for t in tags))
print("\n[复核结束 · 仅使用已保存的深度图，未触碰相机/DDS]")
