# -*- coding: utf-8 -*-
"""算跨侧/同侧投放的“瓶子中心相对篮近壁”的余量（离线，只读计划/日志）。
用法: python -I cross_clearance.py <plan.json> <log> [r_mm]
"""
import json, math, os, re, sys
import numpy as np, yaml

WS = r"<团队工作区>"
ROOT = os.path.join(WS, "work", "offline_pc2", "atom_sorting")
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "atom_skill"))
from atom_skill.kinematics import AtomKinematics

cfg = yaml.safe_load(open(os.path.join(ROOT, "config", "robot_config.yaml"), encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
plan, log = sys.argv[1], sys.argv[2]
r = float(sys.argv[3]) if len(sys.argv) > 3 else 25.0
j = json.load(open(plan, encoding="utf-8"))
arm = j["arm"]
q = j["waypoints_deg"]["hover"]
waist = float(j["state"]["waist_deg"])
T = kin.fk_arm_se3(arm + "_arm", np.radians(q), waist_q_rad=np.radians(waist), use_tcp=True)
tcp = T[:3, 3] * 1000.0
xax = T[:3, 0]
bottle = tcp + 35.0 * xax
txt = open(log, encoding="utf-8", errors="replace").read()
m = re.search(r"近沿：.*?x=(\d+)", txt)
x_near = float(m.group(1)) if m else float("nan")
wall_far = x_near + 45.0
print("arm=%s  TCP=(%.1f, %.1f, %.1f)  手X=(%.2f,%.2f,%.2f)  瓶轴=(%.1f,%.1f,%.1f)" % (
    arm, tcp[0], tcp[1], tcp[2], xax[0], xax[1], xax[2], bottle[0], bottle[1], bottle[2]))
print("x_near=%.0f  wall_far=%.0f  TCP→壁=%.1f  瓶中心→壁=%.1f（r=%.0f）" % (
    x_near, wall_far, tcp[0] - wall_far, bottle[0] - r - wall_far, r))
