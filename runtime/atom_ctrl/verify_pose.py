# -*- coding: utf-8 -*-
"""动作段执行后核验（只读）：用保持器状态文件里的实测关节角做 FK，对照规划段终点，打印到位误差、TCP、手部最低点离桌净空。
用法：python verify_pose.py --plan ~/atom_ctrl/plans/trial_xxx/plan.json --seg pre->approach_side [--reverse]
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
os.chdir("/home/dobotpc2/atom_sorting")
from atom_skill.kinematics import AtomKinematics  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--plan", required=True)
ap.add_argument("--seg", required=True)
ap.add_argument("--reverse", action="store_true")
args = ap.parse_args()
P = json.load(open(args.plan))
seg = [s for s in P["segments"] if s["name"] == args.seg][0]
tgt = seg["q0_deg"] if args.reverse else seg["q1_deg"]
st = json.load(open("/tmp/atom_ctrl_hold.json"))
q_now = st["q_now_deg"]
waist = float(q_now[0])
cfg = yaml.safe_load(open("config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
ra = [float(v) for v in q_now[8:15]]
err = [abs(ra[k] - tgt[k]) for k in range(7)]
p = kin.fk_arm_pose("right_arm", ra, waist_q_deg=waist, use_tcp=True)
n = P["table"]["normal"]
d = P["table"]["d"]


def tz_at(x, y):
    return float((-d - n[0] * x - n[1] * y) / n[2])


hand_low = p[2] - P["params"]["HAND_DROP_MM"]
tz = tz_at(p[0], p[1])
print("段 %s%s 核验：保持器 %s  动作段 %s  高度 %s mm(锁定时 %s)  上肢使能 %s/17  告警 %s" % (
    args.seg, "(反向)" if args.reverse else "", st.get("phase"), (st.get("move") or {}).get("status"),
    st.get("hips_mm"), st.get("hips_hold0_mm"), st.get("upper_enabled"), st.get("alarms")))
print("  右臂实测(°)=%s" % [round(v, 2) for v in ra])
print("  目标    (°)=%s" % [round(v, 2) for v in tgt])
print("  到位误差 max %.2f°（关节%s）  腰 %.2f°  头 %s" % (max(err), ["s_pitch", "s_roll", "s_yaw", "elbow", "e_roll", "w_pitch", "w_roll"][int(np.argmax(err))],
                                                     waist, [round(v, 2) for v in q_now[15:17]]))
print("  实测 FK TCP=[%.1f, %.1f, %.1f] mm（规划 [%s]）  手部最低点 %.1f  桌面 %.1f  净空 %.1f mm" % (
    p[0], p[1], p[2], seg["tcp0"] if args.reverse else seg["tcp1"], hand_low, tz, hand_low - tz))
# 到位误差阈值 4°：比例控制托举存在重力稳态下垂（2026-12-03 真机实测 1.5~2.6°），4° 以上才算异常
bad = ((max(err) > 4.0) or st.get("phase") != "HOLD" or st.get("upper_enabled") != 17
       or any(a != "lift" for a in (st.get("alarms") or [])))
print("  结论：%s" % ("OK" if not bad else "[注意] 误差/状态异常，人工核对"))
sys.exit(1 if bad else 0)
