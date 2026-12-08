# -*- coding: utf-8 -*-
"""只读：从已存采集的深度图重建高度图（与 plan_task.py 同一流程，不跑检测模型、不接 DDS、不开相机），
打印瓶子到红篮之间沿线的高度剖面，用来判断"持瓶跨过篮沿"需要多高。PC2 Atom 环境运行：
  python probe_hmap.py <capture_dir>"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/scripts")
os.chdir("/home/dobotpc2/atom_sorting")
from atom_skill.collision_volume import CollisionVolume  # noqa: E402
from atom_skill.perception import CameraIntrinsics  # noqa: E402
import pipeline as PL  # noqa: E402

cap = sys.argv[1]
cfg_r, cd, kinx, calib, perc = PL.load_runtime()
pose = json.load(open(os.path.join(cap, "pose.json")))
depth = np.load(os.path.join(cap, "depth_m.npy"))
intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5, width=depth.shape[1], height=depth.shape[0], depth_scale=0.001)
waist, head = float(pose["waist_deg"]), [float(v) for v in pose["head_deg"]]
T_bc = calib.get_T_base_cam(waist, head[0], head[1])
cvol = CollisionVolume(cell_mm=10.0).build(depth, intr, T_bc)
n, d = np.asarray(cvol.plane_normal, float), float(cvol.plane_height_mm)


def tz_at(x, y):
    return float((-d - n[0] * x - n[1] * y) / n[2])


def h(x, y):
    lp = cvol.base_to_local(np.array([x, y, cvol.table_z_base_mm]))
    ix, iy = int((lp[0] - cvol.x0) / cvol.cell), int((lp[1] - cvol.y0) / cvol.cell)
    if 0 <= ix < cvol.nx and 0 <= iy < cvol.ny:
        v = cvol.hmap[iy, ix]
        return float(v) if np.isfinite(v) else None
    return None


bx, by = 392.6, -85.0
print("桌面：法向 %s，瓶处 z=%.1f（桌面离桌高度 = hmap 值，mm）" % (np.round(n, 4).tolist(), tz_at(bx, by)))
print("瓶周围高度（x 330..460 每 10mm，y -85）：")
print("  " + " ".join("%d:%s" % (x, ("%.0f" % v) if (v := h(x, by)) is not None else "·") for x in range(330, 461, 10)))
for y in (-150.0, -182.0, -210.0, -240.0):
    print("沿线 y=%.0f，x 440..760：" % y)
    print("  " + " ".join("%d:%s" % (x, ("%.0f" % v) if (v := h(x, y)) is not None else "·") for x in range(440, 761, 10)))
print("篮内不同落点附近的近沿：各 y 上，x 从 480 起第一个 h≥60 的格（= 篮子近沿位置/高度）")
for y in range(-300, -60, 20):
    rim = next(((x, h(x, y)) for x in range(480, 641, 10) if h(x, y) is not None and h(x, y) >= 60.0), None)
    print("  y=%4d  近沿 x=%s 高=%s" % (y, rim[0] if rim else "—", ("%.0f" % rim[1]) if rim else "—"))
