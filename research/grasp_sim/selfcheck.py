# -*- coding: utf-8 -*-
"""名义位姿自检 + 出构型图（俯视/侧视），核对模型是否符合直觉。"""
from __future__ import annotations

import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import strategy_scan as ss  # noqa: E402
from pose_sim import run_one, fmt  # noqa: E402

DATA, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)
model = ss.Model(DATA)

XW, YW, ZT = 195.0, 35.0, 75.0
kf, kb = float(os.environ.get("KF", "0.587")), float(os.environ.get("KB", "0.5166"))
mp = ss.Map(kf=kf, kb=kb)
print("映射 kf=%.3f kb=%.4f | 四指 140->θ%.1f° 102->θ%.1f° | 拇弯 38->β%.1f° 20->β%.1f° 0->β%.1f° | 名义位姿 Xw=%g Yw=%g zt=%g"
      % (kf, kb, mp.finger_deg(140), mp.finger_deg(102), mp.thumb_flex_deg(38), mp.thumb_flex_deg(20), mp.thumb_flex_deg(0), XW, YW, ZT))
res = {}
for name, st in ss.STRATS.items():
    t1 = time.time()
    r = run_one(model, mp, st, XW, YW, ZT)
    res[name] = r
    print("%-16s cls=%d %s  (%.2fs)" % (name, r["cls"], fmt(r), time.time() - t1))
json.dump(res, open(os.path.join(OUT, "selfcheck_v3.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

# ------------------------------------------------------------------ 构型图
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

try:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
except Exception:
    pass


def to_W(P):
    Q = np.empty_like(P)
    Q[:, 0] = -P[:, 1] + 52.0
    Q[:, 1] = -P[:, 0]
    Q[:, 2] = -P[:, 2]
    return Q


def draw(ax_top, ax_side, name, r, st):
    # 重跑一次拿到状态（run_one 不返回状态）
    from pose_sim import simulate
    s = simulate(model, mp, st, XW, YW, ZT)
    th = np.linspace(0, 2 * np.pi, 360)
    bx, by = r["bottle_rel"]
    cols = {"palm": "#1b9e77"}
    ax_top.plot(bx + ss.R_B * np.cos(th), by + ss.R_B * np.sin(th), "-", color="#1f77b4", lw=1.8)
    ax_top.plot(XW + ss.R_B * np.cos(th), YW + ss.R_B * np.sin(th), "--", color="#1f77b4", lw=0.8)
    ax_top.plot([XW, bx], [YW, by], "-", color="#1f77b4", lw=0.8)
    P = [to_W(model.palm)]
    for i in range(4):
        t = int(round(s["th"][i]))
        P += [to_W(model.FP[i][0][t]), to_W(model.FP[i][1][t])]
    TP = model.TP[s["gi"], s["bi"]]
    o = 0
    for k, nm in enumerate(model.tl):
        P.append(to_W(TP[o:o + model.TN[k]]))
        o += model.TN[k]
    for j, Q in enumerate(P):
        c = "#d95f02" if j >= 9 else ("#1b9e77" if j == 0 else "#7570b3")
        ax_top.scatter(Q[:, 0], Q[:, 1], s=1.2, c=c)
        ax_side.scatter(Q[:, 0], Q[:, 2], s=1.2, c=c)
    zt = -ZT
    ax_side.plot([bx - ss.R_B, bx + ss.R_B, bx + ss.R_B, bx - ss.R_B, bx - ss.R_B],
                 [zt, zt, zt + ss.H_B, zt + ss.H_B, zt], "-", color="#1f77b4", lw=1.2)
    ax_side.axhline(zt, color="k", lw=0.8)
    ax_top.plot(170.0, 35.0, "r*", ms=9)
    ax_top.plot(188.5, 0.0, "k.", ms=4)
    ax_top.set_title("%s\nclass=%d μ_req=%s push=(%s,%s) 拇指=%s 夹住=%s" %
                     (name, r["cls"], r["mu_req"], r["push"][0], r["push"][1], int(r["thumb_contact"]), int(r["squeeze"])), fontsize=9)
    for ax in (ax_top, ax_side):
        ax.set_aspect("equal")
        ax.set_xlim(115, 265)
        ax.grid(alpha=0.25)
    ax_top.set_ylim(-55, 125)
    ax_side.set_ylim(-90, 70)
    ax_top.set_xlabel("X_w 手指方向"); ax_top.set_ylabel("Y_w 掌面法向")
    ax_side.set_xlabel("X_w"); ax_side.set_ylabel("Z_w")


names = os.environ.get("NAMES", "A_official,A_press0,C_pre125,D_full90").split(",")
fig, axes = plt.subplots(2, len(names), figsize=(5.0 * len(names), 9.0))
for k, name in enumerate(names):
    draw(axes[0, k], axes[1, k], name, res[name], ss.STRATS[name])
axes[0, 0].set_ylabel("上：俯视(X_w-Y_w)  Y_w 掌面法向")
fig.suptitle("O6 右手 vs Ø65×115 瓶，名义位姿 瓶轴腕系(195,35)、桌面腕下75；绿=掌 紫=四指 橙=拇指 蓝实线=瓶最终位置 蓝虚线=瓶原位 红*=名义TCP 黑点=指根", fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "selfcheck_v3.png"), dpi=100)
print("图:", os.path.join(OUT, "selfcheck_v3.png"))
