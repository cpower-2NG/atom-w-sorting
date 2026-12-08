# -*- coding: utf-8 -*-
"""审查脚本 A3（纯计算，只读）：桌面到底在哪（续）。

  A3.1  各帧 RANSAC 平面的相机系法向 —— 两帧若在同一头姿下拍摄，法向必然相同
  A3.2  live3 强制在其"桌面"深度带内拟合，检验同一帧内 桌面/地面 两个水平面是否自洽
  A3.3  在位姿有据可查的帧(live1, 头 28.3°)上，只校正相机俯仰(绕相机 X 轴 δ)，求真实桌面高度
  A3.4  用"桌面水平"反推各帧拍摄时的真实头 pitch，与各帧留存/邻近的 DDS 读数对照
不碰相机、不碰 DDS、不写项目目录（仅 /tmp/audit 下生成缩略图供人眼比对）。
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
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402
import pipeline as PL  # noqa: E402
import cv2  # noqa: E402

PT = "/home/dobotpc2/pipeline_test/"
calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    M = np.eye(4)
    M[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]
    return M


def intr_for(d):
    H, W = d.shape
    s = W / 1280.0
    return CameraIntrinsics(fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s, cx=PL.K_D455["cx"] * s,
                            cy=PL.K_D455["cy"] * s, width=W, height=H, depth_scale=0.001)


def load_depth(tag):
    if tag.startswith("live"):
        return np.load(PT + tag + "_depth_m.npy").astype(np.float32)
    d = cv2.imread(PT + tag + "_depth.png", cv2.IMREAD_UNCHANGED).astype(np.float32)
    return d / 1000.0 if d.max() > 20 else d


def fit(d, intr, zlo, zhi):
    """在给定相机深度带内做 RANSAC 最大平面，返回 (法向(相机系, 朝相机即 nz<0), d, 内点点集)"""
    H, W = d.shape
    x0, x1, y0, y1 = int(W * 0.12), int(W * 0.88), int(H * 0.22), int(H * 0.92)
    step = max(2, min(H, W) // 120)
    ys, xs = np.mgrid[y0:y1:step, x0:x1:step]
    zs = d[ys, xs]
    m = (zs > zlo) & (zs < zhi) & np.isfinite(zs)
    u, v, z = xs[m].astype(float), ys[m].astype(float), zs[m].astype(float)
    P = np.stack([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z], 1)
    rng = np.random.default_rng(42)
    best = None
    for _ in range(300):
        i = rng.choice(len(P), 3, replace=False)
        p0, p1, p2 = P[i]
        n = np.cross(p1 - p0, p2 - p0)
        nn = np.linalg.norm(n)
        if nn < 1e-6:
            continue
        n /= nn
        if n[2] > 0:
            n = -n
        if n[1] > -0.35:
            continue
        dd = -float(n @ p0)
        cnt = int((np.abs(P @ n + dd) < 0.012).sum())
        if best is None or cnt > best[0]:
            best = (cnt, n, dd)
    cnt, n, dd = best
    inl = P[np.abs(P @ n + dd) < 0.012]
    c = inl.mean(0)
    _, _, vh = np.linalg.svd(inl - c)
    n = vh[-1]
    if n[2] > 0:
        n = -n
    dd = -float(n @ c)
    return n, dd, inl


def geom(Pc, T):
    Pb = (T[:3, :3] @ Pc.T).T * 1000.0 + (T[:3, 3] * 1000.0)[None, :]
    ws = Pb[(Pb[:, 0] > 150) & (Pb[:, 0] < 750) & (np.abs(Pb[:, 1]) < 500)]
    if len(ws) < 200:
        return None
    ax, bx_ = np.polyfit(ws[:, 0], ws[:, 2], 1)
    return dict(n=len(ws), tilt_f=math.degrees(math.atan(ax)), z=ws[:, 2].mean(),
                near_x=float(np.percentile(ws[:, 0], 1)), far_x=float(np.percentile(ws[:, 0], 99)),
                half_y=float(np.percentile(np.abs(ws[:, 1]), 98)))


tags = ("n_010", "n_030", "n_050", "live1", "live2", "live3")
F = {}
for t in tags:
    d = load_depth(t)
    F[t] = dict(d=d, intr=intr_for(d))
    F[t]["plane"] = fit(d, F[t]["intr"], 0.40, 1.80)

print("=" * 92)
print("A3.1  各帧最大平面的相机系法向 n_cam（同一头姿拍摄 -> 法向相同；头多低 1° -> n_cam 转约 1°）")
print("=" * 92)
print("  %-6s %-28s %8s %9s %9s" % ("帧", "n_cam(相机系)", "倾角*", "深度质心", "内点n"))
for t in tags:
    n, dd, inl = F[t]["plane"]
    print("  %-6s [%+.4f %+.4f %+.4f]   %8.2f°  %8.3f m  %7d" % (t, n[0], n[1], n[2], math.degrees(math.acos(min(1, -n[1]))), inl[:, 2].mean(), len(inl)))
print("  * 相机俯角 = acos(-n_cam.y)：相机光轴相对该平面的下俯角（水平面 + 相机俯视 50° 时该值≈50°）")
print("  相邻帧法向夹角: " + "  ".join("%s-%s:%.2f°" % (a, b, math.degrees(math.acos(np.clip(F[a]["plane"][0] @ F[b]["plane"][0], -1, 1))))
                                   for a, b in zip(tags[:-1], tags[1:]) if not (a == "live2")))

print()
print("=" * 92)
print("A3.2  live3 双平面自检（同一帧、同一位姿 waist 3.17 / head[-53.0, 39.85]，位姿与图像同秒保存）")
print("=" * 92)
d3, i3 = F["live3"]["d"], F["live3"]["intr"]
P3 = json.load(open(PT + "live3_pose.json"))
T3 = calib.get_T_base_cam(P3["waist_deg"], P3["head_deg"][0], P3["head_deg"][1])
for lo, hi, nm in ((0.40, 0.80, "近带(桌面候选)"), (0.40, 0.95, "近带加宽"), (0.40, 1.80, "全带(=管线默认)"), (1.00, 1.80, "远带(地面候选)")):
    n, dd, inl = fit(d3, i3, lo, hi)
    g = geom(inl, T3)
    if g is None:
        print("  %-14s 内点不足" % nm)
        continue
    print("  %-14s 相机深度质心 %.2f m | 基座系: 前后倾角 %+6.2f°  平面高度 %+8.1f mm  x范围[%4.0f,%4.0f] |y|98%%≤%4.0f  内点n=%d"
          % (nm, inl[:, 2].mean(), g["tilt_f"], g["z"], g["near_x"], g["far_x"], g["half_y"], g["n"]))
print("  -> 若'近带'与'远带'两个平面在基座系里都水平，则该位姿下的外参旋转是对的；两者高度差即桌面离地高度(应为 ~750-800mm)")

print()
print("=" * 92)
print("A3.3  live1（12:05 采集；邻近两次 DDS 读数均为 head_pitch 28.31°）：只校正相机俯仰 δ(绕相机 X 轴)")
print("=" * 92)
d1, i1 = F["live1"]["d"], F["live1"]["intr"]
n1, dd1, inl1 = F["live1"]["plane"]
W1, H1 = 3.8087866887659105, -1.294
best = None
for k in range(-250, 251):
    dl = k / 10.0
    T = calib.get_T_base_cam(W1, H1, 28.306) @ rot_x(math.radians(dl))
    g = geom(inl1, T)
    if best is None or abs(g["tilt_f"]) < abs(best[1]["tilt_f"]):
        best = (dl, g)
dl, g = best
Tc = calib.get_T_base_cam(W1, H1, 28.306) @ rot_x(math.radians(dl))
raw = geom(inl1, calib.get_T_base_cam(W1, H1, 28.306))
print("  未校正(头 28.31°): 前后倾角 %+.2f°  平面高度 %+.1f mm   <- plan.json 用的 tz=+41 就来自这类解算" % (raw["tilt_f"], raw["z"]))
print("  校正 δ* = %+.1f° 后 : 前后倾角 %+.2f°  平面高度 %+.1f mm   桌面 x 范围[%.0f, %.0f]" % (dl, g["tilt_f"], g["z"], g["near_x"], g["far_x"]))
print("  等价说法: 外参 T_head_pitch_cam 在头 pitch≈28° 时有约 %+.1f° 的俯仰误差; 标定恰好就是在头 28.22° 下做的" % (-dl))

print()
print("=" * 92)
print("A3.4  用'桌面水平'反推各帧真实头 pitch（腰/头yaw 用邻近读数），对照留存读数")
print("=" * 92)
for t in tags:
    n, dd, inl = F[t]["plane"]
    if t == "live3":
        w, hy, rec = P3["waist_deg"], P3["head_deg"][0], "39.85(同秒保存)"
    elif t == "live2":
        w, hy, rec = -12.46, -2.7, "39.75(晚8分钟)"
    else:
        w, hy, rec = 3.81, -1.29, "28.31(邻近)"
    bp = None
    for k in range(150, 501):
        hp = k / 10.0
        g = geom(inl, calib.get_T_base_cam(w, hy, hp))
        if g is None:
            continue
        if bp is None or abs(g["tilt_f"]) < abs(bp[1]["tilt_f"]):
            bp = (hp, g)
    if bp is None:
        print("  %-6s 无法估计" % t)
        continue
    print("  %-6s 留存/邻近读数 head_pitch=%-16s  桌面水平所要求的头 pitch = %+.1f°  (差 %+.1f°)  此时平面高度 %+.1f mm"
          % (t, rec, bp[0], bp[0] - float(rec.split("(")[0]), bp[1]["z"]))

for tag in ("n_030", "live1", "live2", "live3"):
    p = PT + tag + "_rgb.png" if tag.startswith("live") else PT + tag + ".png"
    im = cv2.imread(p)
    if im is not None:
        cv2.imwrite("/tmp/audit/thumb_%s.jpg" % tag, cv2.resize(im, (640, int(640 * im.shape[0] / im.shape[1]))), [cv2.IMWRITE_JPEG_QUALITY, 68])
print("\n[审查脚本 A3 结束 · 纯计算，未触碰相机/DDS]")
