# -*- coding: utf-8 -*-
"""汇总 grid_results.json：各策略/映射假设的容差窗口 + 图。"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

OUT = sys.argv[1]
D = json.load(open(os.path.join(OUT, "grid_results.json"), encoding="utf-8"))
XW, YW, ZT = D["XW"], D["YW"], D["ZT"]
MAPS = D["mappings"]
R = D["results"]
for r in R:
    r["map"] = [k for k, v in MAPS.items() if v == [r["kf"], r["kb"]]][0]
    r["good"] = int(r["cls"] >= 1)
    r["clamp"] = int(r["cls"] >= 1 and r["squeeze"])
    r["push_mag"] = float(np.hypot(r["push"][0], r["push"][1]))
STRATS = list(D["strats"].keys())


def sel(name, mp):
    return [r for r in R if r["strategy"] == name and r["map"] == mp]


def grid(rs, key):
    """-> array [Xw, Yw, zt]"""
    A = np.full((len(XW), len(YW), len(ZT)), np.nan)
    for r in rs:
        A[XW.index(r["pose"][0]), YW.index(r["pose"][1]), ZT.index(r["pose"][2])] = r[key]
    return A


print("=" * 110)
print("总览：容差体积（343 个位姿里，抓得住(cls>=1) / 其中被夹住(squeeze) 的个数）+ 名义XY处的高度窗口 + zt=75 的 XY 范围")
print("=" * 110)
hdr = "%-16s %-15s %6s %6s | %-14s | %-26s | %-22s | %s" % ("策略", "映射", "抓住", "夹住", "高度窗口(Xw195,Yw35)", "XY范围@zt75 [Xmin..Xmax, Ymin..Ymax]",
                                                             "夹住位姿瓶被推中位/最大(mm)", "夹住位姿中心(Xw,Yw,zt)")
print(hdr)
for name in STRATS:
    for mp in MAPS:
        rs = sel(name, mp)
        if not rs:
            continue
        g = grid(rs, "good")
        c = grid(rs, "clamp")
        ix, iy = XW.index(195), YW.index(35)
        zs = [ZT[k] for k in range(len(ZT)) if g[ix, iy, k] >= 0.5]
        zwin = ("%d..%d (%d档)" % (min(zs), max(zs), len(zs))) if zs else "无"
        iz = ZT.index(75)
        m = g[:, :, iz] >= 0.5
        if m.any():
            xs = [x for i, x in enumerate(XW) if m[i, :].any()]
            ys = [y for j, y in enumerate(YW) if m[:, j].any()]
            xy = "[%d..%d, %d..%d] n=%d" % (min(xs), max(xs), min(ys), max(ys), int(m.sum()))
        else:
            xy = "无"
        cl = [r for r in rs if r["clamp"]]
        pm = ("%4.0f / %4.0f" % (np.median([r["push_mag"] for r in cl]), max(r["push_mag"] for r in cl))) if cl else "-"
        cen = ("(%d,%d,%d)" % tuple(np.median([r["pose"] for r in cl], axis=0).astype(int))) if cl else "-"
        print("%-16s %-15s %6d %6d | %-14s | %-26s | %-22s | %s" % (name, mp, int(np.nansum(g)), int(np.nansum(c)), zwin, xy, pm, cen))

# ------------------------------------------------------------------ M1 细表
MP = "M1_kf.59_kb.52"
print("\n" + "=" * 110)
print("映射 %s 细表（0=抓不住 1=需μ≤0.8 2=需μ≤0.5；带 s=被夹住；·=桌面净空不足）" % MP)
print("=" * 110)


def code(r):
    if r["table_clear"] < 10:
        return " · "
    s = "%d" % r["cls"]
    return (s + "s") if r["squeeze"] else (s + " ")


for name in STRATS:
    rs = sel(name, MP)
    if not rs:
        continue
    lookup = {(r["pose"][0], r["pose"][1], r["pose"][2]): r for r in rs}
    print("\n--- %s ---" % name)
    print("A) X_w=195，高度 zt(行) × 掌向偏移 Y_w(列)：")
    print("        " + "".join("Y=%3d " % y for y in YW))
    for z in ZT:
        print("  zt=%3d " % z + "".join(" %s   " % code(lookup[(195, y, z)]) for y in YW))
    print("B) zt=75，沿手指 X_w(行) × 掌向 Y_w(列)：")
    print("        " + "".join("Y=%3d " % y for y in YW))
    for x in XW:
        print("  X_w=%3d" % x + "".join(" %s   " % code(lookup[(x, y, 75)]) for y in YW))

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

names = [n for n in STRATS if not n.endswith("_front")]
fig, axes = plt.subplots(3, len(names), figsize=(2.35 * len(names), 8.6))
cmap = ListedColormap(["#eeeeee", "#fdd49e", "#31a354"])
for j, name in enumerate(names):
    rs = sel(name, MP)
    for i, z in enumerate((55, 75, 95)):
        ax = axes[i, j]
        G = np.full((len(XW), len(YW)), np.nan)
        S = np.zeros_like(G)
        for r in rs:
            if r["pose"][2] == z:
                G[XW.index(r["pose"][0]), YW.index(r["pose"][1])] = r["cls"]
                S[XW.index(r["pose"][0]), YW.index(r["pose"][1])] = r["squeeze"]
        ax.imshow(G.T, origin="lower", cmap=cmap, vmin=0, vmax=2, extent=(XW[0] - 5, XW[-1] + 5, YW[0] - 5, YW[-1] + 5), aspect="auto")
        for a in range(len(XW)):
            for b in range(len(YW)):
                if S[a, b]:
                    ax.text(XW[a], YW[b], "s", ha="center", va="center", fontsize=7, color="#135", fontweight="bold")
        ax.plot(195, 35, "r*", ms=9)
        if i == 0:
            ax.set_title(name, fontsize=9)
        if j == 0:
            ax.set_ylabel("zt=%d\nY_w 掌向偏移" % z, fontsize=8)
        if i == 2:
            ax.set_xlabel("X_w 沿手指", fontsize=8)
        ax.tick_params(labelsize=7)
fig.suptitle("容差图（映射 %s）：灰=抓不住 橙=需μ≤0.8 绿=需μ≤0.5  s=瓶被夹住  红*=现行名义位姿(195,35)" % MP, fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "tolerance_maps.png"), dpi=110)

fig, ax = plt.subplots(figsize=(11, 4.6))
w = 0.38
for k, key in enumerate(("good", "clamp")):
    vals, xs, labs = [], [], []
    x = 0
    for name in names:
        for mp in MAPS:
            rs = sel(name, mp)
            if rs:
                vals.append(sum(r[key] for r in rs))
                xs.append(x + (k - 0.5) * w)
                labs.append((name, mp))
            x += 1
    ax.bar(xs, vals, width=w, color="#9ecae1" if key == "good" else "#08519c", label="抓住(cls≥1)" if key == "good" else "夹住(squeeze)")
ax.set_xticks(range(len(names) * len(MAPS)))
ax.set_xticklabels(["%s\n%s" % (n, m.split("_")[0]) for n, m in labs], rotation=90, fontsize=6)
ax.set_ylabel("343 个位姿中可行的个数")
ax.set_title("各策略 × 角度映射假设：容差体积（蓝=夹住，浅蓝=仅接触）  M1 kf.59/kb.52  M2 kf.59/kb1.0  M3 kf.75/kb.52  M4 kf.59/kb.35")
ax.legend(fontsize=8)
ax.grid(axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "tolerance_volume.png"), dpi=110)
print("\n图:", os.path.join(OUT, "tolerance_maps.png"), os.path.join(OUT, "tolerance_volume.png"))
