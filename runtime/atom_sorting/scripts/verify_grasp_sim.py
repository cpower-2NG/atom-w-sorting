# -*- coding: utf-8 -*-
"""端到端仿真验证：实时采集 -> 检测定位 -> 规划 -> 关节轨迹仿真 -> 安全/合理性报告

全程只读：不使能、不下发任何指令。
"""
from __future__ import annotations
import json
import os
import sys
import time

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from atom_skill.kinematics import AtomKinematics
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, PerceptionPipeline
from atom_skill.collision_volume import CollisionVolume
import pipeline as PL
sys.path.insert(0, os.path.join(ROOT, "atom_skill"))
from trajectory_sim import simulate_target

CFG = os.path.join(ROOT, "config", "robot_config.yaml")
CAL = os.path.join(ROOT, "config", "calibration.yaml")


def main():
    img_path = sys.argv[1] if len(sys.argv) > 1 else "/home/dobotpc2/pipeline_test/live1_rgb.png"
    dep_path = sys.argv[2] if len(sys.argv) > 2 else "/home/dobotpc2/pipeline_test/live1_depth_m.npy"

    cfg = yaml.safe_load(open(CFG, encoding="utf-8"))
    calib_dict = yaml.safe_load(open(CAL, encoding="utf-8"))
    kin = AtomKinematics.from_config(cfg)
    calib = CameraExtrinsics(calib_dict)

    st = PL.read_live_pose()
    print("=" * 78)
    print("实时状态  FSM=%d | waist=%.2f° | head=[%.2f, %.2f]° | 高度=%.0fmm"
          % (st["fsm_id"], st["waist_deg"], st["head_deg"][0], st["head_deg"][1], st["hips_height_mm"]))
    print("左臂:", np.round(st["left_arm_deg"], 1).tolist())
    print("右臂:", np.round(st["right_arm_deg"], 1).tolist())

    import cv2
    img = cv2.imread(img_path)
    d = np.load(dep_path).astype(np.float32)
    H, W = img.shape[:2]
    s = W / 1280.0
    intr = CameraIntrinsics(
        fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s,
        cx=PL.K_D455["cx"] * s, cy=PL.K_D455["cy"] * s,
        width=W, height=H, depth_scale=0.001, serial="254122304597")

    objs, plane = PL.detect_and_locate(img, d, intr, calib, st["waist_deg"], st["head_deg"])
    tz = None if plane is None else plane.z_base_mm

    T_bc = calib.get_T_base_cam(st["waist_deg"], st["head_deg"][0], st["head_deg"][1])
    cvol = None
    try:
        cvol = CollisionVolume(cell_mm=10.0).build(d, intr, T_bc)
        cs = cvol.summary()
        print("\n防撞体积: %dx%d格 覆盖%.0f%% | 障碍%d格 最高%.0fmm"
              % (cs["grid"][1], cs["grid"][0], cs["coverage"]*100,
                 cs["obstacle_cells"], cs["max_obstacle_mm"] or 0))
    except Exception as e:
        print("防撞体积构建失败:", e)

    print("\n" + "=" * 78)
    print("抓取可行性 + 轨迹仿真")
    print("=" * 78)

    summary = []
    for o in objs:
        if "bottle" not in o["cls"] or o["base_xyz_mm"] is None or o.get("in_basket"):
            continue
        pl = PL.plan_grasp(kin, cfg, st, o, table_z_mm=tz, cvol=cvol)
        head = "%-14s conf=%.2f 基座%smm 臂=%-9s" % (
            o["cls"], o["conf"], o["base_xyz_mm"], pl.get("arm"))
        if not pl["ok"]:
            print("\n%s  >> 规划拒绝" % head)
            for v in pl.get("violations", [])[:3]:
                print("     %s" % v)
            summary.append({"cls": o["cls"], "ok": False,
                            "reason": (pl.get("violations") or ["未知"])[0]})
            continue
        print("\n%s  >> 规划通过" % head)
        segs = simulate_target(kin, cfg, cvol, st, pl, start_from_home=True)
        all_ok = True
        for r in segs:
            if r.get("is_precheck"):
                print("     %-13s %s 当前TCP=%s %s"
                      % (r["segment"], "OK" if r["ok"] else "越界", r["pose"], r["reason"]))
                continue
            if r.get("skipped"):
                print("     %-13s 跳过: %s" % (r["segment"], r["reason"]))
                all_ok = False
                continue
            if r.get("recovery"):
                rc = r["recovery"]
                ok_r = rc["end_ok"] and r["safety_violations"] == 0 and r["cvol_blocks"] == 0
                print("     %-13s %s %5.2fs Δq=%-6.1f° 终点=%s %s"
                      % (r["segment"], "OK " if ok_r else "BAD", r["duration_s"],
                         r["max_joint_delta_deg"],
                         "合规" if rc["end_ok"] else "仍越界", rc["end_msg"]))
                if not ok_r:
                    all_ok = False
                if r["safety_violations"]:
                    print("        过程中穿到桌面以下 %d 处: %s"
                          % (r["safety_violations"], r["safety_detail"]))
                continue
            flag = "OK " if (r["safety_violations"] == 0 and r["cvol_blocks"] == 0
                             and r["vel_ok"]) else "BAD"
            det = "" if r.get("detour_ratio") is None else " 绕行x%.2f" % r["detour_ratio"]
            print("     %-13s %s %5.2fs Δq=%-6.1f° vmax=%5.1f°/s amax=%6.1f°/s² Z[%.0f,%.0f]%s"
                  % (r["segment"], flag, r["duration_s"], r["max_joint_delta_deg"],
                     r["max_vel_deg_s"], r["max_acc_deg_s2"], r["z_range_mm"][0],
                     r["z_range_mm"][1], det))
            if r["safety_violations"]:
                print("        安全违规 %d 处: %s" % (r["safety_violations"], r["safety_detail"]))
                all_ok = False
            if r["cvol_blocks"]:
                print("        防撞拦截 %d 处: %s" % (r["cvol_blocks"], r["cvol_detail"]))
                all_ok = False
            if not r["vel_ok"]:
                print("        超速: %.1f > %.1f °/s" % (r["max_vel_deg_s"], 45.0))
                all_ok = False
        total_t = sum(r.get("duration_s", 0) for r in segs
                      if not r.get("skipped") and not r.get("is_precheck"))
        print("     合计运动时间 %.2fs  |  结论: %s" % (total_t, "安全通过" if all_ok else "存在问题"))
        summary.append({"cls": o["cls"], "arm": pl["arm"], "ok": all_ok,
                        "time_s": round(total_t, 2),
                        "joint_deltas": [r.get("max_joint_delta_deg") for r in segs
                                         if not r.get("skipped") and not r.get("is_precheck")]})

    print("\n" + "=" * 78)
    print("汇总")
    print("=" * 78)
    ok_n = sum(1 for x in summary if x["ok"])
    print("可安全抓取: %d / %d" % (ok_n, len(summary)))
    for x in summary:
        print("  %-14s %s %s" % (x["cls"], "OK  " if x["ok"] else "FAIL",
                                 x.get("reason", "%.2fs" % x.get("time_s", 0))))
    print("\n[全程只读] 未使能、未下发任何指令。")


if __name__ == "__main__":
    main()
