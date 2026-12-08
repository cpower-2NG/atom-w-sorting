# -*- coding: utf-8 -*-
"""瓶型 × 四指闭合深度 × 下压量 × (X_w,Y_w,zt) 扫描。多进程。输出 shapes_results.json。
运行：python -I -X utf8 work/grasp_sim/run_shapes.py <urdf/stl 目录> <out 目录>"""
from __future__ import annotations

import json
import os
import sys
import time
from multiprocessing import Pool, cpu_count

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import strategy_scan as ss  # noqa: E402
from pose_sim import run_one  # noqa: E402
from bottle_shape import REAL, REAL_ELL0, REAL_ELL90, REAL_FAT, CYL_166  # noqa: E402

FINGERS_Q = [102, 95, 90, 85, 80, 75, 70]
SHAPES = {"cyl166": CYL_166, "real": REAL, "real_ell0": REAL_ELL0, "real_ell90": REAL_ELL90, "real_fat": REAL_FAT}
JOBS = []
MAPS = (("M1", 0.587, 0.5166), ("M3", 0.75, 0.5166), ("M5", 0.50, 0.5166))
for sname, shape in SHAPES.items():
    for fq in FINGERS_Q:
        for press in ((38, 30) if sname == "real" else (38,)):
            for mname, kf, kb in (MAPS if (sname == "real" and press == 38) else MAPS[:1]):
                JOBS.append(dict(sname=sname, fq=fq, press=press, map=mname, kf=kf, kb=kb, pre5=90, bottle=shape))
# 拇指预转 95°（离旋转限位 90° 留 5°）只对最有希望的闭合深度
for fq in (90, 85):
    for mname, kf, kb in MAPS:
        JOBS.append(dict(sname="real", fq=fq, press=38, map=mname, kf=kf, kb=kb, pre5=95, bottle=REAL))
XW = [175, 185, 195, 205, 215, 225, 235]
YW = [25, 35, 45, 55, 65, 75, 85, 95]
ZT = [45, 55, 65, 75, 85, 95, 105]

_MODEL = None


def _init(data_dir):
    global _MODEL
    _MODEL = ss.Model(data_dir)


def _job(a):
    cfg, Xw, Yw, zt = a
    st = dict(pre_f=140, pre_q4=53.6, pre_q5=cfg["pre5"], entry="side", seq=[("fingers", cfg["fq"]), ("press", cfg["press"])],
              bottle=cfg["bottle"])
    r = run_one(_MODEL, ss.Map(kf=cfg["kf"], kb=cfg["kb"]), st, Xw, Yw, zt)
    r.update(shape=cfg["sname"], fq=cfg["fq"], press=cfg["press"], map=cfg["map"], pre5=cfg["pre5"])
    return r


def main():
    data, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    jobs = [(c, x, y, z) for c in JOBS for x in XW for y in YW for z in ZT]
    print("configs:", len(JOBS), "jobs:", len(jobs), "cpus:", cpu_count(), flush=True)
    t0 = time.time()
    res = []
    with Pool(min(12, cpu_count()), initializer=_init, initargs=(data,)) as pool:
        for i, r in enumerate(pool.imap_unordered(_job, jobs, chunksize=16)):
            res.append(r)
            if (i + 1) % 3000 == 0:
                print("  %d/%d  %.0fs" % (i + 1, len(jobs), time.time() - t0), flush=True)
    json.dump(dict(XW=XW, YW=YW, ZT=ZT, fingers_q=FINGERS_Q, shapes=list(SHAPES), results=res),
              open(os.path.join(out, "shapes_results.json"), "w", encoding="utf-8"), ensure_ascii=False)
    print("done %.0fs ->" % (time.time() - t0), os.path.join(out, "shapes_results.json"), flush=True)


if __name__ == "__main__":
    main()
