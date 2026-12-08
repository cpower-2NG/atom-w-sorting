# -*- coding: utf-8 -*-
"""实时检测：现在瓶子和篮子到底在哪（只读，不动任何关节）

对比对象：plan_a.json 里硬编码的 BOTTLE = (406.2, -178.6, 68.6)
"""
import json, os, sys, time
import numpy as np

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
os.chdir("/home/dobotpc2/atom_sorting")

import pipeline as PL
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics

HARD_BOTTLE = (406.2, -178.6, 68.6)

print("=" * 78)
print("实时视觉检测（YOLO v3 + 手眼外参）")
print("=" * 78)

cfg, calib_dict, kin, calib, perc = PL.load_runtime()
print("  外参: %s  calibrated=%s" % (PL.CALIB_PATH, calib.calibrated))

t0 = time.time()
color, depth, intr, pose, meta = PL.grab_frame_with_pose(warmup=12)
print("  采集 %.1fs  漂移 %.3f°  tries=%d  %s"
      % (time.time() - t0, meta["drift_deg"], meta["tries"],
         "STABLE" if meta.get("stable") else "!! 不稳定"))

waist = pose["waist_deg"]
head = pose["head_deg"]
print("  拍帧位姿: 腰=%.2f°  头=[%.2f, %.2f]°" % (waist, head[0], head[1]))
print("  右臂: %s°" % [round(v, 1) for v in pose["right_arm_deg"]])

objs, plane = PL.detect_and_locate(color, depth, intr, calib, waist, head, conf=0.25)

print("\n  桌面平面: %s" % ("无" if plane is None else
      "法向=%s  z_base=%.1f" % ([round(v, 3) for v in plane.normal_cam], plane.z_base_mm)))

print("\n" + "=" * 78)
print("检测结果（基座系 waist_pitch_Link，mm）")
print("=" * 78)
print("  %-16s %5s  %-26s %-8s %s" % ("类别", "conf", "base_xyz_mm", "来源", "在篮内"))
print("  " + "-" * 76)

bottles = []
for o in sorted(objs, key=lambda x: -x["conf"]):
    b = o["base_xyz_mm"]
    bs = "[---, ---, ---]" if b is None else "[%7.1f %7.1f %7.1f]" % tuple(b)
    print("  %-16s %5.2f  %-26s %-8s %s"
          % (o["cls"], o["conf"], bs, o["depth_source"], o.get("in_basket")))
    if "bottle" in o["cls"] and b is not None and not o.get("in_basket"):
        bottles.append(o)

print("\n" + "=" * 78)
print("与硬编码坐标对比")
print("=" * 78)
print("  硬编码 BOTTLE = [%.1f, %.1f, %.1f]" % HARD_BOTTLE)

if not bottles:
    print("\n  !! 桌面上没有检测到待抓瓶子")
else:
    print("\n  桌面上待抓瓶子 %d 个：" % len(bottles))
    best = None
    for o in bottles:
        b = o["base_xyz_mm"]
        d = np.linalg.norm(np.array(b) - np.array(HARD_BOTTLE))
        print("    %-14s [%7.1f %7.1f %7.1f]  距硬编码 %.1f mm"
              % (o["cls"], b[0], b[1], b[2], d))
        if best is None:
            best = (o, d)
    o, d = best
    b = o["base_xyz_mm"]
    print("\n  最近的一个: %s  conf=%.2f" % (o["cls"], o["conf"]))
    print("    x 偏差 %+7.1f mm" % (b[0] - HARD_BOTTLE[0]))
    print("    y 偏差 %+7.1f mm" % (b[1] - HARD_BOTTLE[1]))
    print("    z 偏差 %+7.1f mm" % (b[2] - HARD_BOTTLE[2]))
    print("    距离偏差 %.1f mm" % d)
    if d > 20.0:
        print("\n  !! 偏差 %.0fmm > 20mm，硬编码坐标已失效，必须重新规划" % d)
    else:
        print("\n  偏差在 20mm 内，硬编码坐标仍可用")

json.dump({"pose": pose, "meta": {k: v for k, v in meta.items() if k != "pose_before"},
           "objects": objs,
           "plane_z": None if plane is None else plane.z_base_mm},
          open("/home/dobotpc2/pipeline_test/detect_now.json", "w"), indent=2)
np.save("/home/dobotpc2/pipeline_test/detect_now_rgb.npy", color)
print("\n  已保存 detect_now.json / detect_now_rgb.npy")
