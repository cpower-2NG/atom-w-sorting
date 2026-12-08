# -*- coding: utf-8 -*-
"""临时：候选链逐段护栏结果（区分桌面/自身）"""
import json, sys
import numpy as np, yaml
ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT); sys.path.insert(0, ROOT + "/atom_skill")
from atom_skill.guardrail import Guardrail, table_box_from_depth
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics
D = json.load(open("/home/dobotpc2/pipeline_test/cl_measure.json"))
P = json.load(open("/home/dobotpc2/pipeline_test/cl_plan.json"))
N = json.load(open("/home/dobotpc2/pipeline_test/natural_pose.json"))
W = json.load(open("/home/dobotpc2/pipeline_test/path_preapproach.json"))["waypoints"]
depth = np.load("/home/dobotpc2/pipeline_test/cl_depth_m.npy").astype(np.float32)
H, Wd = depth.shape
intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5, width=Wd, height=H, depth_scale=0.001)
calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))
pose = D["pose"]; T = calib.get_T_base_cam(pose["waist_deg"], pose["head_deg"][0], pose["head_deg"][1])
box = table_box_from_depth(depth, intr, T, down_mm=500.0)
gr = Guardrail(table_z_mm=-56.2, table_box=box, policy="warn")
left = pose["left_arm_deg"]; waist = P["waist"]; head = pose["head_deg"]
cur = pose["right_arm_deg"]; st = P["stages"]
seq = [("current", cur), ("natural", N["right"]), ("wp1_lift", W[1]), ("wp2_high", W[2]),
       ("pre_approach", st["pre_approach"]), ("approach_side", st["approach_side"]),
       ("grasp", st["grasp"]), ("lift", st["lift"])]
for i in range(len(seq) - 1):
    n0, q0 = seq[i]; n1, q1 = seq[i + 1]
    r = gr.check_arm_path("right_arm", [q0, q1], left, waist, head, steps_per_seg=25)
    w = r.get("worst") or {}
    print("  %-13s -> %-13s min=%s  %-38s ok=%s" % (
        n0, n1, ("%+.1f" % r["min_mm"]) if r.get("min_mm") is not None else "-",
        (" <-> ".join(w["pair"])) if w.get("pair") else "-", r.get("ok")))
