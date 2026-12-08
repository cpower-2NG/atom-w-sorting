# -*- coding: utf-8 -*-
"""汇总 grid*_results.json（可传多个，后者覆盖前者同名位姿）：各策略/映射假设的容差窗口 + 图。
运行：python -I -X utf8 work/grasp_sim/grid_report2.py <out_dir> <results.json> [<results.json> ...]
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

OUT = sys.argv[1]
FILES = sys.argv[2:]
R = []
for fn in FILES:
    D = json.load(open(fn, encoding="utf-8"))
    XW, YW, ZT = D["XW"], D["YW"], D["ZT"]
    MAPS = D["mappings"]
    R += D["results"]
for r in R:
    r["map"] = [k for k, v in MAPS.items() if v == [r["kf"], r["kb"]]][0]
    r["good"] = int(r["cls"] >= 1)
    r["clamp"] = int(r["cls"] >= 1 and r["squeeze"])
    pe = r.get("push_entry") or [0.0, 0.0]
    r["pe_mag"] = float(np.hypot(pe[0], pe[1]))
    r["pc_mag"] = float(np.hypot(r["push"][0] - pe[0], r["push"][1] - pe[1]))
    r["push_mag"] = float(np.hypot(r["push"][0], r["push"][1]))
# 去重（同策略+映射+位姿保留最后一次）
seen = {}
for r in R:
    seen[(r["strategy"], r["map"], tuple(r["pose"]))] = r
R = list(seen.values())
MP1 = "M1_kf.59_kb.52"
MPS = ["M1_kf.59_kb.52", "M2_kf.59_kb1.0", "M3_kf.75_kb.52", "M4_kf.59_kb.35"]
STRATS = sorted({r["strategy"] for r in R}, key=lambda s: (0 if s.startswith("A") else 1 if s.startswith("D") else 2 if s.startswith("J") else 3 if s.startswith("H") else 4 if s.startswith("I") else 5, s))
N = len(XW) * len(YW) * len(ZT)


def sel(name, mp):
    return [r for r in R if r["strategy"] == name and r["map"] == mp]


def win(rs, key="clamp", x=195, y=35, z=75):
    """高度窗口（固定 X,Y）、XY 范围（固定 z）、沿手指 X 的窗口（固定 Y,z）"""
    zs = sorted(r["pose"][2] for r in rs if r["pose"][0] == x and r["pose"][1] == y and r[key])
    zw = ("%d..%d" % (min(zs), max(zs))) if zs else "无"
    zr = [r for r in rs if r["pose"][2] == z and r[key]]
    xy = ("[%d..%d, %d..%d] n=%d" % (min(r["pose"][0] for r in zr), max(r["pose"][0] for r in zr),
                                     min(r["pose"][1] for r in zr), max(r["pose"][1] for r in zr), len(zr))) if zr else "无"
    xr = [r for r in rs if r["pose"][1] == y and r["pose"][2] == z and r[key]]
    xw = ("%d..%d" % (min(r["pose"][0] for r in xr), max(r["pose"][0] for r in xr))) if xr else "无"
    return zw, xy, xw


print("=" * 128)
print("容差总览（每策略 %d 个位姿：X_w %s × Y_w %s × zt %s）  映射 %s" % (N, XW, YW, ZT, MP1))
print("  抓住=cls>=1（至少有对向接触、μ_req<=0.8）  夹住=瓶被挤住不再滑动  无碰入=进入阶段手没碰到瓶")
print("=" * 128)
print("%-16s %4s %4s %5s | %-9s | %-24s | %-9s | %-17s | %-9s | %s" % (
    "策略", "抓住", "夹住", "无碰", "高度窗@195,35", "XY范围@zt=75", "X窗@35,75", "推瓶中位 入/合/总mm", "最大推mm", "夹住位姿中心"))
for name in STRATS:
    rs = sel(name, MP1)
    if not rs:
        continue
    cl = [r for r in rs if r["clamp"]]
    zw, xy, xw = win(rs)
    if cl:
        pm = "%3.0f/%3.0f/%3.0f" % (np.median([r["pe_mag"] for r in cl]), np.median([r["pc_mag"] for r in cl]),
                                     np.median([r["push_mag"] for r in cl]))
        pmax = "%.0f" % max(r["push_mag"] for r in cl)
        cen = "(%d,%d,%d)" % tuple(np.median([r["pose"] for r in cl], axis=0).astype(int))
    else:
        pm, pmax, cen = "-", "-", "-"
    print("%-16s %4d %4d %5d | %-9s | %-24s | %-9s | %-17s | %-9s | %s" % (
        name, sum(r["good"] for r in rs), len(cl), sum(1 for r in cl if not r.get("entry_touch")), zw, xy, xw, pm, pmax, cen))

print("\n" + "=" * 128)
print("角度映射假设稳健性：夹住数（无碰入夹住数）  M1 kf.59/kb.52（基准）  M2 kf.59/kb1.0  M3 kf.75/kb.52  M4 kf.59/kb.35")
print("=" * 128)
for name in STRATS:
    cells = []
    for mp in MPS:
        cl = [r for r in sel(name, mp) if r["clamp"]]
        cells.append("%4d (%3d)" % (len(cl), sum(1 for r in cl if not r.get("entry_touch"))) if cl else "   0 (  0)")
    print("%-16s | %s" % (name, " | ".join("%-14s" % c for c in cells)))

# ------------------------------------------------------------------ 细表（M1）
SHOW = [s for s in ("A_official", "D_full90", "J_pre160", "J_pre150", "H_side_172", "I_pre110", "G_front_172") if s in STRATS]


def code(r):
    if r is None:
        return " ? "
    if r["table_clear"] < 10:
        return " · "
    return "%d%s" % (r["cls"], "s" if r["squeeze"] else " ") + ("E" if r.get("entry_touch") else " ")


print("\n" + "=" * 128)
print("细表（映射 %s）：数字=质量等级(0 抓不住 / 1 需μ≤0.8 / 2 需μ≤0.5)  s=瓶被夹住  E=进入阶段就碰到瓶  ·=桌面净空不足" % MP1)
print("=" * 128)
for name in SHOW:
    rs = sel(name, MP1)
    lk = {(r["pose"][0], r["pose"][1], r["pose"][2]): r for r in rs}
    print("\n--- %s ---" % name)
    print("A) X_w=195：高度 zt(行) × 掌向偏移 Y_w(列)")
    print("          " + "".join("Y=%3d " % y for y in YW))
    for z in ZT:
        print("  zt=%3d  " % z + "".join("  %s  " % code(lk.get((195, y, z))) for y in YW))
    print("B) zt=75：沿手指 X_w(行) × 掌向偏移 Y_w(列)")
    print("          " + "".join("Y=%3d " % y for y in YW))
    for x in XW:
        print("  X_w=%3d " % x + "".join("  %s  " % code(lk.get((x, y, 75))) for y in YW))
    print("C) Y_w=35：沿手指 X_w(行) × 高度 zt(列)")
    print("          " + "".join("zt=%3d " % z for z in ZT))
    for x in XW:
        print("  X_w=%3d " % x + "".join("  %s   " % code(lk.get((x, 35, z))) for z in ZT))

# ------------------------------------------------------------------ 名义位姿附近逐档（给臂侧的推荐窗口）
print("\n" + "=" * 128)
print("推荐窗口（M1，取夹住且进入不碰瓶的位姿）：D_full90 / J_pre160  在 zt=65..85 的逐格清单")
print("=" * 128)
for name in [s for s in ("D_full90", "J_pre160", "H_side_172") if s in STRATS]:
    cl = [r for r in sel(name, MP1) if r["clamp"]]
    print("\n--- %s ---" % name)
    print("%5s %5s %4s | %-7s %-6s %-5s %-5s %-4s %-4s %-5s %-5s | %s" % (
        "X_w", "Y_w", "zt", "进入碰", "推入", "推合", "推总", "μ需", "指n", "掌碰", "指高", "备注"))
    for r in sorted(cl, key=lambda r: (r["pose"][2], r["pose"][1], r["pose"][0])):
        if r["pose"][2] in (65, 75, 85):
            print("%5d %5d %4d | %-7s %5.0f %5.0f %5.0f %4.2f %4d %5s %5.0f %s" % (
                r["pose"][0], r["pose"][1], r["pose"][2], "是" if r.get("entry_touch") else "否",
                r["pe_mag"], r["pc_mag"], r["push_mag"], r["mu_req"], r["n_finger"], "是" if r["palm_contact"] else "否",
                float(np.min(r["finger_z"])) if r.get("finger_z") else -1,
                "" if r["cls"] >= 2 else "(需μ≤0.8)"))

# ------------------------------------------------------------------ 图
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

try:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
except Exception:
    pass

FIG = [s for s in ("A_official", "D_full90", "J_pre160", "H_side_172", "I_pre110", "G_front_172") if s in STRATS]
cmap = ListedColormap(["#eeeeee", "#fdd49e", "#31a354"])
fig, axes = plt.subplots(3, len(FIG), figsize=(2.6 * len(FIG), 9.0))
axes = np.atleast_2d(axes)
for j, name in enumerate(FIG):
    rs = sel(name, MP1)
    for i, z in enumerate((55, 75, 95)):
        ax = axes[i, j]
        G = np.full((len(XW), len(YW)), np.nan)
        S = np.zeros_like(G)
        E = np.zeros_like(G)
        for r in rs:
            if r["pose"][2] == z:
                a, b = XW.index(r["pose"][0]), YW.index(r["pose"][1])
                G[a, b] = r["cls"]
                S[a, b] = r["squeeze"]
                E[a, b] = 1 if r.get("entry_touch") else 0
        ax.imshow(G.T, origin="lower", cmap=cmap, vmin=0, vmax=2, extent=(XW[0] - 5, XW[-1] + 5, YW[0] - 5, YW[-1] + 5), aspect="auto")
        for a in range(len(XW)):
            for b in range(len(YW)):
                if np.isnan(G[a, b]):
                    continue
                if S[a, b]:
                    ax.text(XW[a], YW[b], "s" if not E[a, b] else "sE", ha="center", va="center", fontsize=6.5, color="#135", fontweight="bold")
                elif E[a, b]:
                    ax.text(XW[a], YW[b], "E", ha="center", va="center", fontsize=6.5, color="#a50f15")
        ax.plot(195, 35, "r*", ms=9)
        if i == 0:
            ax.set_title(name, fontsize=9)
        if j == 0:
            ax.set_ylabel("zt=%d\nY_w 掌向偏移(mm)" % z, fontsize=8)
        if i == 2:
            ax.set_xlabel("X_w 沿手指(mm)", fontsize=8)
        ax.tick_params(labelsize=7)
fig.suptitle("容差图（映射 %s）：灰=抓不住 橙=需μ≤0.8 绿=需μ≤0.5  s=瓶被夹住  E=进入阶段已碰瓶  红*=现行名义位姿(195,35)"
             % MP1, fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "tolerance_maps2.png"), dpi=110)

fig, ax = plt.subplots(figsize=(max(11, 0.62 * len(STRATS) * 4 + 3), 4.8))
w = 0.38
xs, vals, labs = [], [], []
x = 0
for name in STRATS:
    for mp in MPS:
        rs = sel(name, mp)
        if rs:
            vals.append((sum(r["good"] for r in rs), sum(r["clamp"] for r in rs)))
            xs.append(x)
            labs.append((name, mp.split("_")[0]))
    x += 1
for k in range(2):
    ax.bar([x_ + (k - 0.5) * w for x_ in xs], [v[k] for v in vals], width=w,
           color="#9ecae1" if k == 0 else "#08519c", label="抓住(cls≥1)" if k == 0 else "夹住(瓶不再滑动)")
ax.set_xticks(xs)
ax.set_xticklabels(["%s\n%s" % l for l in labs], rotation=90, fontsize=6)
ax.set_ylabel("%d 个位姿中可行的个数" % N)
ax.set_title("各策略 × 角度映射假设：容差体积（深蓝=夹住，浅蓝=仅接触）  M1 kf.59/kb.52  M2 kf.59/kb1.0  M3 kf.75/kb.52  M4 kf.59/kb.35")
ax.legend(fontsize=8)
ax.grid(axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "tolerance_volume2.png"), dpi=110)
print("\n图:", os.path.join(OUT, "tolerance_maps2.png"), os.path.join(OUT, "tolerance_volume2.png"))
