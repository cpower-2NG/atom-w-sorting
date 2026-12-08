# -*- coding: utf-8 -*-
"""离线探测（不碰机器人、不取帧）：转折点 transit 的可达 IK 解。

用最近一次试跑采集（pose/depth）重建桌面平面，对不同的转折点位置、高度、手部姿态做带"肘部在验证区间"筛选的 IK，
列出可行解及各关节角，供选择转折点。纯计算，只读文件。
用法：python ik_probe_transit.py --trial ~/atom_ctrl/plans/trial_214305
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

ap = argparse.ArgumentParser()
ap.add_argument("--trial", required=True)
ap.add_argument("--elbow", default="15,110")
args = ap.parse_args()
ELBOW_OK = tuple(float(v) for v in args.elbow.split(","))

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/scripts")
os.chdir("/home/dobotpc2/atom_sorting")
from atom_skill.kinematics import AtomKinematics  # noqa: E402
from atom_skill.collision_volume import CollisionVolume  # noqa: E402
from atom_skill.perception import CameraIntrinsics  # noqa: E402
from ik_multiseed import default_seeds  # noqa: E402
import pipeline as PL  # noqa: E402

pose = json.load(open(os.path.join(args.trial, "pose.json")))
depth = np.load(os.path.join(args.trial, "depth_m.npy"))
waist = float(pose["waist_deg"])
head = [float(v) for v in pose["head_deg"]]
q_now = [float(v) for v in pose["right_arm_deg"]]
cfg = yaml.safe_load(open("config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
cfg_r, cd, kinx, calib, perc = PL.load_runtime()
H, W = depth.shape
T_bc = calib.get_T_base_cam(waist, head[0], head[1])
cvol = CollisionVolume(cell_mm=10.0).build(depth, CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5, width=W, height=H, depth_scale=0.001), T_bc)
n_pl = np.asarray(cvol.plane_normal, dtype=float)
d_pl = float(cvol.plane_height_mm)


def tz_at(x, y):
    return float((-d_pl - n_pl[0] * x - n_pl[1] * y) / n_pl[2])


SEEDS = [list(q_now), [73.8, -16.6, -4.4, 17.4, 14.8, -85.3, 29.2], [0.3, -3.0, 0.2, 32.2, 3.5, -32.5, 0.8],
         [-6.9, 6.7, 5.7, 52.7, -8.3, -44.8, -13.2], [61.7, -17.3, -8.5, 15.0, 18.9, -80.8, 24.8],
         [9.1, -2.0, -0.3, 28.9, 2.5, -38.0, 1.2]] + default_seeds("right_arm", q_now)[1:]


def ik(p6, pos_only=False):
    best = None
    for sd in SEEDS:
        try:
            r = kin.ik_arm("right_arm", p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True,
                           position_only=pos_only, max_iters=200)
        except Exception:
            continue
        if not r.success:
            continue
        q = [float(v) for v in r.q_deg]
        if not (ELBOW_OK[0] <= q[3] <= ELBOW_OK[1]):
            continue
        sc = r.pos_err_mm + (0.0 if pos_only else r.rot_err_deg * 3.0)
        if best is None or sc < best[0]:
            best = (sc, q)
    return None if best is None else best[1]


def show(tag, q):
    if q is None:
        print("    %-34s --" % tag)
        return
    print("    %-34s q=[%5.1f %5.1f %5.1f %5.1f %5.1f %6.1f %6.1f]" % ((tag,) + tuple(q)))


pre = [9.1, -2.0, -0.3, 28.9, 2.5, -38.0, 1.2]
print("当前右臂=%s" % [round(v, 1) for v in q_now])
print("pre_approach(上次解)=%s  TCP=[371.4 -185.8 39.0]  桌面(该处) %.1f" % (pre, tz_at(371.4, -185.8)))
print("\n[A] 同位置 (371.4,-185.8)，姿态 [0, ry, 0]（手指前+俯仰），各高度（桌面之上 dz）")
for dz in (260, 240, 220, 200, 180, 160, 140, 120, 100):
    row = []
    for ry in (0.0, 20.0, 40.0, 60.0, 80.0):
        q = ik([371.4, -185.8, tz_at(371.4, -185.8) + dz, 0.0, ry, 0.0])
        row.append("--" if q is None else "e%.0f/w%.0f" % (q[3], q[5]))
    print("    dz=%3d: %s" % (dz, "  ".join("%9s" % v for v in row)))
print("         （列 = ry 0/20/40/60/80；e=肘 w=腕pitch）")

print("\n[B] 姿态 [0,0,0]，不同 xy 与高度（肘 OK 才列）")
for (x, y) in ((371.4, -185.8), (340.0, -185.8), (310.0, -185.8), (371.4, -150.0), (371.4, -230.0), (340.0, -230.0)):
    for dz in (260, 240, 220, 200, 180, 160, 140, 120, 100):
        q = ik([x, y, tz_at(x, y) + dz, 0.0, 0.0, 0.0])
        if q is not None:
            print("    (%.0f,%.0f) dz=%3d  q=[%5.1f %5.1f %5.1f %5.1f %5.1f %6.1f %6.1f]" % ((x, y, dz) + tuple(q)))

print("\n[C] 位置 IK（姿态自由），(371.4,-185.8) 各高度：看手腕会不会翻得很怪")
for dz in (260, 240, 220, 200, 180, 160, 140, 120, 100):
    show("pos-only dz=%d" % dz, ik([371.4, -185.8, tz_at(371.4, -185.8) + dz, 0, 0, 0], pos_only=True))

print("\n[D] 参考：lift_vert(+190)=[61.7,-17.3,-8.5,15.0,18.9,-80.8,24.8] → transit → pre_approach 的关节行程")
for ry in (0.0, 20.0, 40.0, 60.0):
    for dz in (240, 220, 200, 180):
        q = ik([371.4, -185.8, tz_at(371.4, -185.8) + dz, 0.0, ry, 0.0])
        if q is None:
            continue
        d_in = max(abs(q[k] - v) for k, v in enumerate([61.7, -17.3, -8.5, 15.0, 18.9, -80.8, 24.8]))
        d_out = max(abs(q[k] - pre[k]) for k in range(7))
        print("    ry=%2.0f dz=%3d  lift→transit 行程 %.1f°   transit→pre 行程 %.1f°" % (ry, dz, d_in, d_out))
