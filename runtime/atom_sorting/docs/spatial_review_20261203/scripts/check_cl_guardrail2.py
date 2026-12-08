# -*- coding: utf-8 -*-
"""临时：护栏检查的桌面高度敏感性 + 失败点手的位置"""
import json, sys
import numpy as np, yaml
ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT); sys.path.insert(0, ROOT + "/atom_skill")
from atom_skill.guardrail import Guardrail, table_box_from_depth
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics
from atom_skill.kinematics import AtomKinematics

P = json.load(open("/home/dobotpc2/pipeline_test/cl_plan.json"))
D = json.load(open("/home/dobotpc2/pipeline_test/cl_measure.json"))
depth = np.load("/home/dobotpc2/pipeline_test/cl_depth_m.npy").astype(np.float32)
H, W = depth.shape
intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5,
                        width=W, height=H, depth_scale=0.001)
calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))
pose = D["pose"]
T = calib.get_T_base_cam(pose["waist_deg"], pose["head_deg"][0], pose["head_deg"][1])
box = table_box_from_depth(depth, intr, T, down_mm=500.0)
box_flat = (box[0], box[1], box[2], box[3], -56.2, -556.2)
cfg = yaml.safe_load(open(ROOT + "/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
names = ["current", "pre_approach", "approach_side", "grasp", "lift"]
qs = [D["pose"]["right_arm_deg"]] + [P["stages"][n] for n in names[1:]]

def run(tag, tz, box_):
    gr = Guardrail(table_z_mm=tz, table_box=box_, policy="warn")
    r = gr.check_arm_path("right_arm", qs, D["pose"]["left_arm_deg"], P["waist"], P["head"],
                          steps_per_seg=20)
    w = r.get("worst") or {}
    print("  %-28s min=%s mm  %-34s ok=%s blocked=%s" % (
        tag, ("%+.1f" % r["min_mm"]) if r.get("min_mm") is not None else "-",
        (" <-> ".join(w["pair"])) if w.get("pair") else "-", r.get("ok"), r.get("blocked")))
    return r

print("== 桌面高度敏感性（current -> pre_approach 含所有段）==")
run("depth_box tz=-56.2", -56.2, box)
run("depth_box tz=-31.3", -31.3, box)
run("flat_box tz=-56.2", -56.2, box_flat)
run("flat_box tz=-31.3", -31.3, (-50., 1300., -700., 900., -31.3, -531.3))
run("no_box   tz=-56.2(默认箱)", -56.2, None)
run("no_box   tz=-31.3(默认箱)", -31.3, None)

print("\n== 失败点 t=0.55 的 FK（用 plan tz=-56.2）==")
qa, qb = np.array(qs[0]), np.array(qs[1])
for t in (0.0, 0.25, 0.4, 0.55, 0.7, 1.0):
    s = t * t * (3 - 2 * t)
    q = (qa + (qb - qa) * s).tolist()
    p = kin.fk_arm_pose("right_arm", q, waist_q_deg=P["waist"], use_tcp=True)
    print("  t=%.2f  TCP=[%7.1f %7.1f %7.1f]  TCP-(-56.2)=%6.1f  TCP-(-31.3)=%6.1f"
          % (t, p[0], p[1], p[2], p[2] + 56.2, p[2] + 31.3))
print("\n== 各阶段 TCP 高度 ==")
for n, q in zip(names, qs):
    p = kin.fk_arm_pose("right_arm", q, waist_q_deg=P["waist"], use_tcp=True)
    print("  %-14s TCP=[%7.1f %7.1f %7.1f]  桌(-56.2)上 %6.1f  桌(-31.3)上 %6.1f"
          % (n, p[0], p[1], p[2], p[2] + 56.2, p[2] + 31.3))
