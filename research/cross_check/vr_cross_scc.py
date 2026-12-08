# -*- coding: utf-8 -*-
"""核对 VR 遥操作交叉段（右臂→蓝篮近沿）在规划器自碰撞模型下的最小间隙。
用法: python -I vr_cross_scc.py <trajectory.txt> [t0 t1]
"""
import os, sys
import numpy as np, yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
ROOT = os.path.join(WS, "work", "offline_pc2", "atom_sorting")
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
sys.path.insert(0, os.path.join(ROOT, "atom_skill"))
os.chdir(ROOT)
from atom_skill.kinematics import AtomKinematics
import self_collision_check as SCC

cfg = yaml.safe_load(open("config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
path = sys.argv[1]
t0 = float(sys.argv[2]) if len(sys.argv) > 2 else 41.5
t1 = float(sys.argv[3]) if len(sys.argv) > 3 else 54.5
WAIST = 0.378

rows = []
with open(path, encoding="utf-8") as f:
    for ln in f:
        v = [float(x) for x in ln.strip().rstrip(",").split(",") if x.strip()]
        if len(v) == 28:
            rows.append(v)
A = np.array(rows)
DUR = 65.0
ts = np.linspace(0.0, DUR, len(A))

sel = (ts >= t0) & (ts <= t1)
idx = np.where(sel)[0]
print("samples %d in t=[%.1f,%.1f] (of %d)" % (len(idx), t0, t1, len(A)))
worst = None
levels = {}
for i in idx:
    qL = np.degrees(A[i, 0:7]).tolist()
    qR = np.degrees(A[i, 13:20]).tolist()
    head = np.degrees(A[i, 26:28]).tolist()
    r = SCC.check_pose(kin, WAIST, qL, qR, head)
    levels[r["level"]] = levels.get(r["level"], 0) + 1
    if worst is None or r["min_mm"] < worst[0]:
        T = kin.fk_arm_se3("right_arm", np.radians(qR), waist_q_rad=np.radians(WAIST), use_tcp=True)
        tcp = (T[:3, 3] * 1000).tolist()
        worst = (r["min_mm"], ts[i], r["level"], r["min_pair"], tcp, r["ok"])
print("levels:", levels)
if worst:
    print("最差: %.1f mm  t=%.2fs  level=%s  pair=%s  rightTCP=[%.0f,%.0f,%.0f]" % (
        worst[0], worst[1], worst[2], worst[3], worst[4][0], worst[4][1], worst[4][2]))
    print("规划器判据: SELF_MIN=20mm; danger<30mm 即拒绝。")
