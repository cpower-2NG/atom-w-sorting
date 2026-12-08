# -*- coding: utf-8 -*-
"""探索性核对：网格尺度、各 link 尺寸、关节方向、拇指/手指尖随角度的运动。只读，只打印 + 出图。"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from o6grasp import O6Hand, AngleMap, FINGERS  # noqa: E402


def bbox(P):
    lo, hi = P.min(axis=0), P.max(axis=0)
    return "x[%7.1f,%7.1f] y[%7.1f,%7.1f] z[%7.1f,%7.1f]" % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])

DATA = sys.argv[1]
OUT = sys.argv[2]
os.makedirs(OUT, exist_ok=True)

hand = O6Hand(os.path.join(DATA, "atom_official.urdf"), DATA, voxel_mm=2.5)
am = AngleMap()

print("=" * 90)
print("link 点云（各自 link 系，mm）")
print("=" * 90)
for link, P in sorted(hand.cloud.items()):
    lo, hi = P.min(axis=0), P.max(axis=0)
    print("  %-26s n=%5d  %s" % (link, len(P), bbox(P)))

print("\n关节链（H 系零位原点）")
T0 = hand.fk({})
for j in hand.order:
    print("  %-30s parent=%-24s xyz=%s rpy=%s axis=%s mimic=%s -> H原点 %s"
          % (j["name"], j["parent"], np.round(j["xyz"], 4).tolist(), np.round(j["rpy"], 3).tolist(),
             j["axis"], j["mimic"], np.round(T0[j["child"]][:3, 3], 1).tolist()))

print("\n" + "=" * 90)
print("零位（URDF 全零）各 link 在 H 系的范围")
print("=" * 90)
P0 = hand.points({})
for link, P in sorted(P0.items()):
    lo, hi = P.min(axis=0), P.max(axis=0)
    print("  %-26s %s" % (link, bbox(P)))

palm = P0["R_hand_base_link"]
print("\n手掌网格在 H 系：X(掌厚方向) %.1f..%.1f  Y(手指方向) %.1f..%.1f  Z(掌宽) %.1f..%.1f"
      % (palm[:, 0].min(), palm[:, 0].max(), palm[:, 1].min(), palm[:, 1].max(), palm[:, 2].min(), palm[:, 2].max()))
# 掌面前缘：Y<-100 的点里 X 的分布
front = palm[palm[:, 1] < -100.0]
print("掌前缘(Y<-100)：X 范围 %.1f..%.1f，点数 %d" % (front[:, 0].min(), front[:, 0].max(), len(front)))
for y0 in (-110, -120, -130, -136):
    sel = palm[(palm[:, 1] >= y0 - 2) & (palm[:, 1] < y0 + 2)]
    if len(sel):
        print("   Y≈%4d : X %6.1f..%6.1f  (掌面最靠 -X 的点)" % (y0, sel[:, 0].min(), sel[:, 0].max()))
# 腕系说法
print("\n换算到腕系 W（X_w=-Y_h, Y_w=-X_h, Z_w=-Z_h；手根在腕 +52mm）")
print("  手指根 X_w ≈ %.1f，指尖 X_w ≈ %.1f，掌面 Y_w ≈ %.1f，手背 Y_w ≈ %.1f"
      % (188.5, -P0["R_index_intermediate"][:, 1].min() + 52.0, -palm[:, 0].max(), -palm[:, 0].min()))

print("\n" + "=" * 90)
print("手指：proximal 角度 -> 指尖位置（H 系）")
print("=" * 90)
for q in (176.7, 160, 140, 120, 102, 80, 19):
    T = hand.fk(am.q_rad([q] * 4 + [53.6, 165]))
    rows = []
    for f in FINGERS:
        li = "R_%s_intermediate" % f
        P = (T[li][:3, :3] @ hand.cloud[li].T).T + T[li][:3, 3]
        tip = P[P[:, 1].argmin()]  # 最远端
        rows.append("%s θ=%5.1f° tip=(%6.1f,%6.1f,%6.1f)" % (f[:3], math.degrees(am.finger_rad(q)), *tip))
    print("  q=%5.1f | " % q + " | ".join(rows))

print("\n" + "=" * 90)
print("拇指：yaw γ / pitch β -> 拇指尖（distal 最远点）与各段原点（H 系）")
print("=" * 90)


def thumb_info(gamma_deg, beta_deg):
    q = {"R_thumb_proximal_yaw_joint": math.radians(gamma_deg), "R_thumb_proximal_pitch_joint": math.radians(beta_deg)}
    T = hand.fk(q)
    li = "R_thumb_distal"
    P = (T[li][:3, :3] @ hand.cloud[li].T).T + T[li][:3, 3]
    o = [T[k][:3, 3] for k in ("R_thumb_proximal_base", "R_thumb_proximal", "R_thumb_intermediate", li)]
    d = P[o[3]] if False else None
    # 指尖 = distal 点里离 proximal 原点最远的
    tip = P[np.argmax(np.linalg.norm(P - o[1], axis=1))]
    return tip, o


for g in (0, 20, 40, 60, 75):
    for b in (0, 20, 34):
        tip, o = thumb_info(g, b)
        print("  γ=%3d β=%3d | base %s prox %s inter %s tip %s"
              % (g, b, np.round(o[0], 0).astype(int).tolist(), np.round(o[1], 0).astype(int).tolist(),
                 np.round(o[2], 0).astype(int).tolist(), np.round(tip, 0).astype(int).tolist()))

print("\n  腕系解释：Y_w = -X_h（掌面朝 +Y_w），X_w = -Y_h + 52（手指朝 +X_w），Z_w = -Z_h（食指在上）")

# ------------------------------------------------------------------ 出图：零位与几个构型
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: F401

try:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
except Exception:
    pass

R_B, H_B = 32.5, 115.0


def to_W(P):  # H -> W
    Q = np.empty_like(P)
    Q[:, 0] = -P[:, 1] + 52.0
    Q[:, 1] = -P[:, 0]
    Q[:, 2] = -P[:, 2]
    return Q


def plot_case(ax_top, ax_side, q6, bxw, byw, zt, title):
    P = hand.points(am.q_rad(q6))
    for link, p in P.items():
        w = to_W(p)
        c = "#d95f02" if "thumb" in link else ("#1b9e77" if "hand_base" in link else "#7570b3")
        ax_top.scatter(w[:, 0], w[:, 1], s=1.5, c=c)
        ax_side.scatter(w[:, 0], w[:, 2], s=1.5, c=c)
    th = np.linspace(0, 2 * np.pi, 200)
    ax_top.plot(bxw + R_B * np.cos(th), byw + R_B * np.sin(th), "-", color="#1f77b4", lw=1.5)
    ax_top.plot(bxw, byw, "+", color="#1f77b4")
    ax_side.plot([bxw - R_B, bxw + R_B, bxw + R_B, bxw - R_B, bxw - R_B], [zt, zt, zt + H_B, zt + H_B, zt], "-", color="#1f77b4", lw=1.2)
    ax_side.axhline(zt, color="k", lw=0.8)
    ax_top.plot(170.0, 35.0, "r*", ms=9)  # 名义 TCP
    ax_top.set_title(title, fontsize=9)
    ax_top.set_aspect("equal"); ax_side.set_aspect("equal")
    ax_top.set_xlim(110, 270); ax_top.set_ylim(-45, 115)
    ax_side.set_xlim(110, 270); ax_side.set_ylim(-95, 60)
    ax_top.set_xlabel("X_w 手指方向"); ax_top.set_ylabel("Y_w 掌面法向")
    ax_side.set_xlabel("X_w"); ax_side.set_ylabel("Z_w")


cases = [
    ([176.7] * 4 + [53.6, 165], "零位近似: q=176.7, 拇指 53.6/165 (拇指朝上)"),
    ([140.0] * 4 + [53.6, 165], "preshape: 四指140, 拇指朝上 165"),
    ([140.0] * 4 + [45.0, 125.0], "捏握预置: 四指140, 拇指 45/125"),
    ([140.0] * 4 + [38.0, 90.0], "拇指全对掌: 四指140, 拇指 38/90"),
    ([102.0] * 4 + [38.0, 90.0], "官方终值: 四指102, 拇指 38/90"),
]
fig, axes = plt.subplots(2, len(cases), figsize=(4.6 * len(cases), 8.2))
for k, (q6, title) in enumerate(cases):
    plot_case(axes[0, k], axes[1, k], q6, 195.0, 35.0, 75.0, title + "\n瓶轴在腕系(195,35)，桌面在腕下75")
fig.suptitle("O6 右手 vs Ø65 瓶（腕系 W，mm；橙=拇指 绿=掌 紫=四指；上=俯视 下=侧视）", fontsize=11)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "hand_geom_check.png"), dpi=110)
print("\n图:", os.path.join(OUT, "hand_geom_check.png"))
