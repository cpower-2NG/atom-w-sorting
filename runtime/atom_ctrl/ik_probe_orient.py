# -*- coding: utf-8 -*-
"""离线：给定关节角，打印 TCP 位置/姿态与手指轴方向（纯 FK 计算）。"""
import json, math, os, sys
import numpy as np, yaml
sys.path.insert(0, "/home/dobotpc2/atom_sorting"); sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
os.chdir("/home/dobotpc2/atom_sorting")
from atom_skill.kinematics import AtomKinematics
cfg = yaml.safe_load(open("config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
WAIST = 0.38
Q = {
 "pre_approach  [0,0,0]":      [9.1, -2.0, -0.3, 28.9, 2.5, -38.0, 1.2],
 "transit+120 [0,0,0]":        [12.5, -2.2, -0.4, 17.3, 2.6, -29.8, 0.8],
 "transit+240 pos-only":       [9.0, -3.7, 0.1, 15.3, 4.6, -49.0, 3.1],
 "transit+260 pos-only":       [6.2, -8.9, -0.0, 15.1, 12.3, -49.2, 17.8],
 "transit+220 pos-only":       [2.6, 1.0, 1.1, 34.7, -5.1, -67.0, -16.3],
 "transit+200 pos-only":       [3.2, 0.8, 1.1, 36.3, -5.2, -65.6, -16.2],
 "transit+180 pos-only":       [3.7, 0.7, 1.1, 37.9, -5.3, -64.0, -16.2],
 "lift_vert+190":              [61.7, -17.3, -8.5, 15.0, 18.9, -80.8, 24.8],
 "approach_side":              [7.6, 7.2, 6.9, 32.0, -10.2, -38.3, -12.7],
}
print("%-26s %-26s %-22s %-24s %s" % ("位姿", "TCP(x,y,z) mm", "手指轴(TCP x)方向", "掌面法向(TCP y)", "rpy(deg)"))
for name, q in Q.items():
    T = kin.fk_arm_se3("right_arm", [math.radians(v) for v in q], waist_q_rad=math.radians(WAIST), use_tcp=True)
    p = T[:3, 3] * 1000.0
    xax, yax, zax = T[:3, 0], T[:3, 1], T[:3, 2]
    p6 = kin.fk_arm_pose("right_arm", q, waist_q_deg=WAIST, use_tcp=True)
    print("%-26s [%6.1f %6.1f %6.1f]   [%5.2f %5.2f %5.2f]        [%5.2f %5.2f %5.2f]        rpy=[%.0f %.0f %.0f]" % (
        name, p[0], p[1], p[2], xax[0], xax[1], xax[2], yax[0], yax[1], yax[2], p6[3], p6[4], p6[5]))
    # 关节位置（肘、腕），看肘部高度
    fr = []
    import atom_skill.kinematics as K
    Tt = K.make_se3([0, 0, 0.1833], K.rot_z(math.radians(WAIST)))
    for i, (xyz, axis, lo, hi) in enumerate(kin._chain("right_arm")):
        Tt = Tt @ K.make_se3(xyz, K.rot_axis(axis, math.radians(q[i])))
        fr.append(Tt[:3, 3] * 1000.0)
    print("%-26s 肩=[%.0f %.0f %.0f] 肘=[%.0f %.0f %.0f] 腕=[%.0f %.0f %.0f]  (基座系 mm)" % ("", *fr[0], *fr[3], *fr[6]))
