# -*- coding: utf-8 -*-
"""汇总 shapes_results.json：瓶型 × 四指闭合深度 × 高度 的夹住数热图 + 推荐窗口。
运行：python -I -X utf8 work/grasp_sim/shapes_report.py <out_dir>"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

OUT = sys.argv[1]
D = json.load(open(os.path.join(OUT, "shapes_results.json"), encoding="utf-8"))
XW, YW, ZT = D["XW"], D["YW"], D["ZT"]
R = D["results"]
for r in R:
    r["clamp"] = int(r["cls"] >= 1 and r["squeeze"])
    r["good"] = int(r["cls"] >= 1)
    r["all4"] = int(r["n_finger"] == 4)
    r["pm"] = float(np.hypot(r["push"][0], r["push"][1]))
FQ = sorted({r["fq"] for r in R}, reverse=True)


def sel(shape, fq, press=38, mp="M1", pre5=90):
    return [r for r in R if r["shape"] == shape and r["fq"] == fq and r["press"] == press and r["map"] == mp and r["pre5"] == pre5]


def window(rs, key="clamp", x=205, y=35, z=75):
    zs = [r["pose"][2] for r in rs if r["pose"][0] == x and r["pose"][1] == y and r[key]]
    zw = "%d..%d" % (min(zs), max(zs)) if zs else "-"
    best = max(ZT, key=lambda zz: sum(1 for r in rs if r["pose"][2] == zz and r[key]))
    zr = [r for r in rs if r["pose"][2] == best and r[key]]
    xy = "X%d..%d Y%d..%d n=%d" % (min(r["pose"][0] for r in zr), max(r["pose"][0] for r in zr),
                                   min(r["pose"][1] for r in zr), max(r["pose"][1] for r in zr), len(zr)) if zr else "-"
    return zw, best, xy


print("=" * 120)
print("四指闭合深度 × 瓶型（映射 M1 kf.59/kb.52，拇指预转 90°，下压 38°）：每格 392 个位姿")
print("  夹住=瓶不再滑动  全四指=四根手指都贴着瓶  高度窗=X_w205,Y_w35 处能夹住的腕高范围  XY*=夹住最多的那层高度的 X/Y 范围")
print("=" * 120)
hdr = "%-10s %5s | %4s %5s %5s | %-9s %-26s | %-17s | %s" % ("瓶型", "闭合°", "抓住", "夹住", "全四指", "高度窗", "XY*@最佳高度", "推瓶 中位/最大mm", "名义(205,35,75)")
print(hdr)
for shape in D["shapes"]:
    for fq in FQ:
        rs = sel(shape, fq)
        if not rs:
            continue
        cl = [r for r in rs if r["clamp"]]
        zw, zb, xy = window(rs)
        pm = "%4.0f / %4.0f" % (np.median([r["pm"] for r in cl]), max(r["pm"] for r in cl)) if cl else "-"
        nom = [r for r in rs if r["pose"] == [205.0, 35.0, 75.0]]
        nm = ("夹住" if nom[0]["squeeze"] else "接触") + " 指%d" % nom[0]["n_finger"] if nom else "-"
        print("%-10s %5d | %4d %5d %5d | %-9s %-26s | %-17s | %s" % (
            shape, fq, sum(r["good"] for r in rs), len(cl), sum(1 for r in cl if r["all4"]), zw, xy, pm, nm))
    print()

print("=" * 120)
print("角度映射假设（真瓶轮廓，下压 38°）：M1 kf.59  M3 kf.75  M5 kf.50（四指一关节结构最大 80° 对应 DDS 全程）")
print("=" * 120)
print("%-5s | %-26s | %-26s | %-26s" % ("闭合°", "M1 夹住(全四指) 高度窗", "M3 夹住(全四指) 高度窗", "M5 夹住(全四指) 高度窗"))
for fq in FQ:
    cells = []
    for mp in ("M1", "M3", "M5"):
        rs = sel("real", fq, mp=mp)
        cl = [r for r in rs if r["clamp"]]
        zw = window(rs)[0] if cl else "-"
        cells.append("%4d (%4d)  %s" % (len(cl), sum(1 for r in cl if r["all4"]), zw))
    print("%5d | %s" % (fq, " | ".join("%-26s" % c for c in cells)))

print("\n拇指预转 95°（离限位 5°） vs 90°（真瓶，下压 38°）")
for fq in FQ:
    for mp in ("M1", "M3", "M5"):
        a_, b_ = sel("real", fq, mp=mp, pre5=90), sel("real", fq, mp=mp, pre5=95)
        if b_:
            print("  闭合 %d  %s: 90° -> 夹住 %d   95° -> 夹住 %d" % (fq, mp, sum(r["clamp"] for r in a_), sum(r["clamp"] for r in b_)))

print("\n下压 30° vs 38°（真瓶，M1）")
for fq in FQ:
    a_, b_ = sel("real", fq, press=38), sel("real", fq, press=30)
    print("  闭合 %d: 38° -> 夹住 %d (全四指 %d)   30° -> 夹住 %d (全四指 %d)" % (
        fq, sum(r["clamp"] for r in a_), sum(1 for r in a_ if r["clamp"] and r["all4"]),
        sum(r["clamp"] for r in b_), sum(1 for r in b_ if r["clamp"] and r["all4"])))

# ------------------------------------------------------------------ 热图数据
print("\n" + "=" * 120)
print("热图：每格 = 该腕高 zt 下、X_w∈{185..215} × Y_w∈{25..85} 共 24 个位姿里夹住的个数（M1，下压 38°）")
print("=" * 120)
shapes = [s for s in D["shapes"]]
grid = {}
for shape in shapes:
    print("\n--- %s ---" % shape)
    print("  闭合°  " + "".join(" zt=%3d " % z for z in ZT))
    for fq in FQ:
        row = []
        for z in ZT:
            rs = [r for r in sel(shape, fq) if r["pose"][2] == z and r["pose"][0] in (185, 195, 205, 215)]
            row.append(sum(r["clamp"] for r in rs))
        grid[(shape, fq)] = row
        print("  %4d   " % fq + "".join("   %2d   " % v for v in row))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
try:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
except Exception:
    pass
fig, axes = plt.subplots(1, len(shapes), figsize=(3.4 * len(shapes), 4.6), squeeze=False)
for j, shape in enumerate(shapes):
    ax = axes[0, j]
    G = np.array([grid[(shape, fq)] for fq in FQ], float)
    im = ax.imshow(G, cmap="YlGn", vmin=0, vmax=24, aspect="auto")
    for a in range(G.shape[0]):
        for b in range(G.shape[1]):
            ax.text(b, a, "%d" % G[a, b], ha="center", va="center", fontsize=8, color="#135" if G[a, b] < 16 else "white")
    ax.set_xticks(range(len(ZT))); ax.set_xticklabels(["%d" % z for z in ZT], fontsize=8)
    ax.set_yticks(range(len(FQ))); ax.set_yticklabels(["%d°" % q for q in FQ], fontsize=8)
    ax.set_xlabel("腕轴离桌高度 zt (mm)", fontsize=9)
    if j == 0:
        ax.set_ylabel("四指闭合目标 (DDS °)", fontsize=9)
    ax.set_title(shape, fontsize=10)
fig.suptitle("夹住的位姿数（每格最多 24：X_w 185..215 × Y_w 25..85）  拇指预转 90°、下压 38°、映射 kf.59/kb.52", fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "shape_depth_maps.png"), dpi=110)
print("\n图:", os.path.join(OUT, "shape_depth_maps.png"))
