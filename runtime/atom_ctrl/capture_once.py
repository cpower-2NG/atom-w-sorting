# -*- coding: utf-8 -*-
"""采集一帧存盘"""
import sys, os
import numpy as np, cv2
sys.path.insert(0, "/home/dobotpc2/atom_sorting")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/scripts")
import pipeline as PL

tag = sys.argv[1] if len(sys.argv) > 1 else "live2"
img, d, intr = PL.grab_live_frame()
out = "/home/dobotpc2/pipeline_test/%s" % tag
os.makedirs(os.path.dirname(out), exist_ok=True)
cv2.imwrite(out + "_rgb.png", img)
np.save(out + "_depth_m.npy", d)
# 关键：保存采集瞬间的位姿，否则之后用实时位姿解析旧图会大幅偏差
import json
st = PL.read_live_pose()
json.dump({"waist_deg": st["waist_deg"], "head_deg": st["head_deg"],
           "hips_height_mm": st["hips_height_mm"], "fsm_id": st["fsm_id"],
           "left_arm_deg": st["left_arm_deg"], "right_arm_deg": st["right_arm_deg"]},
          open(out + "_pose.json", "w"), indent=2)
print("saved", out, "shape=", img.shape, "depth_valid=%.1f%%" % ((d > 0).mean() * 100))
print("pose: waist=%.2f head=[%.2f,%.2f]" % (st["waist_deg"], st["head_deg"][0], st["head_deg"][1]))
print("intr fx=%.2f fy=%.2f cx=%.2f cy=%.2f" % (intr.fx, intr.fy, intr.cx, intr.cy))
