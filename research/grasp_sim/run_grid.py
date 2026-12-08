# -*- coding: utf-8 -*-
"""网格扫描：策略 × 角度映射假设 × (X_w, Y_w, zt)。多进程。输出 grid2_results.json。"""
from __future__ import annotations

import json
import os
import sys
import time
from multiprocessing import Pool, cpu_count

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import strategy_scan as ss  # noqa: E402
from pose_sim import run_one  # noqa: E402

F102, F90 = ("fingers", 102), ("fingers", 90)
R90, P38, P20, P30 = ("rot", 90), ("press", 38), ("press", 20), ("press", 30)
GRID_STRATS = {
    "A_official":   ss.strat(seq=[F102, R90, P38]),
    "A_p30":        ss.strat(seq=[F102, R90, P30]),
    "A_press0":     ss.strat(seq=[F102, R90, ("press", 0)]),
    "B_rot1st":     ss.strat(seq=[R90, F102, P38]),
    "B_rot1st_p20": ss.strat(seq=[R90, F102, P20]),
    "C_pre140":     ss.strat(pre_q5=140, seq=[F102, R90, P38]),
    "C_pre125":     ss.strat(pre_q5=125, seq=[F102, R90, P38]),
    "C_pre125_p20": ss.strat(pre_q5=125, seq=[F102, R90, P20]),
    "D_full90":     ss.strat(pre_q5=90, seq=[F102, P38]),
    "D_full90_p20": ss.strat(pre_q5=90, seq=[F102, P20]),
    "D_full90_f90": ss.strat(pre_q5=90, seq=[F90, P20]),
    "E_thumb_set":  ss.strat(seq=[R90, P20, F102]),
    "F_open160":    ss.strat(pre_f=160, seq=[R90, F102, P20]),
    "D_full90_front": ss.strat(pre_q5=90, entry="front", seq=[F102, P20]),
    # ---- 第二轮：前向叉入（四指伸直让瓶从指尖与拇指之间进入）、侧向伸直指、预转角度细扫
    "G_front_172":      ss.strat(pre_f=172, pre_q5=90, entry="front", seq=[F102, P38]),
    "G_front_172_p20":  ss.strat(pre_f=172, pre_q5=90, entry="front", seq=[F102, P20]),
    "G_front_172_f90":  ss.strat(pre_f=172, pre_q5=90, entry="front", seq=[F90, P38]),
    "G_front_125":      ss.strat(pre_f=172, pre_q5=125, entry="front", seq=[F102, P38]),
    "G_front_150":      ss.strat(pre_f=172, pre_q5=150, entry="front", seq=[F102, P38]),
    "H_side_172":       ss.strat(pre_f=172, pre_q5=90, entry="side", seq=[F102, P38]),
    "I_pre150":         ss.strat(pre_q5=150, seq=[F102, R90, P38]),
    "I_pre135":         ss.strat(pre_q5=135, seq=[F102, R90, P38]),
    "I_pre110":         ss.strat(pre_q5=110, seq=[F102, R90, P38]),
    "I_pre100":         ss.strat(pre_q5=100, seq=[F102, R90, P38]),
    # ---- 第三轮：拇指先全对掌 + 侧入，手指预置取中间值；以及 D_full90 的下压量/合拢量余量
    "J_pre160":         ss.strat(pre_f=160, pre_q5=90, seq=[F102, P38]),
    "J_pre150":         ss.strat(pre_f=150, pre_q5=90, seq=[F102, P38]),
    "D_full90_p30":     ss.strat(pre_q5=90, seq=[F102, P30]),
    "D_full90_f112":    ss.strat(pre_q5=90, seq=[("fingers", 112), P38]),
    "D_full90_f95":     ss.strat(pre_q5=90, seq=[("fingers", 95), P38]),
}
MAPPINGS = {"M1_kf.59_kb.52": (0.587, 0.5166), "M2_kf.59_kb1.0": (0.587, 1.0),
            "M3_kf.75_kb.52": (0.75, 0.5166), "M4_kf.59_kb.35": (0.587, 0.35)}
XW = [175, 185, 195, 205, 215, 225, 235]
YW = [25, 35, 45, 55, 65, 75, 85, 95]
ZT = [45, 55, 65, 75, 85, 95, 105]

_MODEL = None


def _init(data_dir):
    global _MODEL
    _MODEL = ss.Model(data_dir)


def _job(a):
    name, kf, kb, Xw, Yw, zt = a
    mp = ss.Map(kf=kf, kb=kb)
    r = run_one(_MODEL, mp, GRID_STRATS[name], Xw, Yw, zt)
    r.update(strategy=name, kf=kf, kb=kb)
    return r


def main():
    data, out = sys.argv[1], sys.argv[2]
    out_name = sys.argv[3] if len(sys.argv) > 3 else "grid2_results.json"
    os.makedirs(out, exist_ok=True)
    only = os.environ.get("ONLY")
    names = [n for n in GRID_STRATS if (not only or n in only.split(","))]
    jobs = [(n, kf, kb, x, y, z) for n in names for (kf, kb) in MAPPINGS.values() for x in XW for y in YW for z in ZT]
    print("jobs:", len(jobs), "cpus:", cpu_count(), flush=True)
    t0 = time.time()
    res = []
    with Pool(min(8, cpu_count()), initializer=_init, initargs=(data,)) as pool:
        for i, r in enumerate(pool.imap_unordered(_job, jobs, chunksize=16)):
            res.append(r)
            if (i + 1) % 2000 == 0:
                print("  %d/%d  %.0fs" % (i + 1, len(jobs), time.time() - t0), flush=True)
    json.dump(dict(XW=XW, YW=YW, ZT=ZT, strats={k: {kk: list(vv) if isinstance(vv, tuple) else vv for kk, vv in v.items()} for k, v in GRID_STRATS.items()},
                   mappings=MAPPINGS, results=res),
              open(os.path.join(out, out_name), "w", encoding="utf-8"), ensure_ascii=False)
    print("done %.0fs ->" % (time.time() - t0), os.path.join(out, out_name), flush=True)


if __name__ == "__main__":
    main()
