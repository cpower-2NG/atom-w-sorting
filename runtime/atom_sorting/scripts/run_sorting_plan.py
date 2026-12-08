# -*- coding: utf-8 -*-
"""分拣任务执行计划生成 + 仿真验证

流程
    采图/读图 -> YOLO 检测 -> 3D 定位 -> 按规则生成任务
              -> 抓取规划 + 投放规划 -> 全程轨迹仿真 -> 输出可执行计划 JSON

规则
    橙瓶 -> 红篮   绿瓶 -> 蓝篮   其它忽略

全程只读：不使能、不下发指令。
用法
    python run_sorting_plan.py                      # 用最近一次采集
    python run_sorting_plan.py --cam --out plan.json
    python run_sorting_plan.py --image x.png --depth x.npy
"""
from __future__ import annotations
import argparse
import json
import os
import sys
import time

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
sys.path.insert(0, os.path.join(ROOT, "atom_skill"))

from atom_skill.kinematics import AtomKinematics
from atom_skill.perception import (CameraIntrinsics, CameraExtrinsics,
                                   fit_table_plane_ransac, robust_bbox_3d_cam,
                                   tag_bottles_in_baskets, DetectedObject)
from atom_skill.collision_volume import CollisionVolume
from atom_skill.task_planner import (TaskPlanner, SORTING_RULES,
                                      sample_basket_candidates, choose_drop_point,
                                      check_grasp_width)
from trajectory_sim import simulate_target, TrajectorySim
import pipeline as PL

CFG = os.path.join(ROOT, "config", "robot_config.yaml")
CAL = os.path.join(ROOT, "config", "calibration.yaml")


def px_to_base(u, v, depth, intr, calib, waist, head):
    """像素 + 深度 -> 基座系 mm（用于取篮子四角）"""
    h, w = depth.shape
    u = int(np.clip(u, 0, w - 1)); v = int(np.clip(v, 0, h - 1))
    z = float(depth[v, u])
    if z <= 0.2 or z > 1.6:
        # 5x5 邻域兜底
        zs = depth[max(0, v-2):v+3, max(0, u-2):u+3]
        zs = zs[(zs > 0.2) & (zs < 1.6)]
        if len(zs) == 0:
            return None
        z = float(np.median(zs))
    p_cam = np.array([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z])
    return calib.cam_point_to_base_mm(p_cam, waist_q_deg=waist,
                                      head_yaw_deg=head[0], head_pitch_deg=head[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default="/home/dobotpc2/pipeline_test/live1_rgb.png")
    ap.add_argument("--depth", default="/home/dobotpc2/pipeline_test/live1_depth_m.npy")
    ap.add_argument("--cam", action="store_true", help="实时抓一帧")
    ap.add_argument("--out", default="/home/dobotpc2/pipeline_test/sorting_plan.json")
    ap.add_argument("--conf", type=float, default=0.30)
    ap.add_argument("--save", default=None)
    args = ap.parse_args()

    cfg = yaml.safe_load(open(CFG, encoding="utf-8"))
    calib_dict = yaml.safe_load(open(CAL, encoding="utf-8"))
    kin = AtomKinematics.from_config(cfg)
    calib = CameraExtrinsics(calib_dict)

    # 若图片旁边有 pose.json，用它（保证图像与位姿是同一次采集）
    pose_file = (args.image or "").replace("_rgb.png", "_pose.json")
    if not args.cam and pose_file.endswith("_pose.json") and os.path.exists(pose_file):
        st = json.load(open(pose_file))
        st.setdefault("fsm_id", -1)
        print("使用采集时位姿: %s" % pose_file)
    else:
        st = PL.read_live_pose()
    waist, head = st["waist_deg"], st["head_deg"]
    print("=" * 80)
    print("状态  FSM=%d | waist=%.2f° | head=[%.2f, %.2f]° | 高度=%.0fmm"
          % (st["fsm_id"], waist, head[0], head[1], st["hips_height_mm"]))

    import cv2
    if args.cam:
        img, d, intr = PL.grab_live_frame()
        if args.save:
            cv2.imwrite(args.save + "_rgb.png", img)
            np.save(args.save + "_depth_m.npy", d)
            print("已保存采集:", args.save)
    else:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit("读不到图像: " + args.image)
        d = np.load(args.depth).astype(np.float32) if args.depth.endswith(".npy") \
            else cv2.imread(args.depth, cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0
        H, W = img.shape[:2]
        s = W / 1280.0
        intr = CameraIntrinsics(fx=PL.K_D455["fx"]*s, fy=PL.K_D455["fy"]*s,
                                cx=PL.K_D455["cx"]*s, cy=PL.K_D455["cy"]*s,
                                width=W, height=H, depth_scale=0.001, serial="254122304597")

    # ---------------- 检测 + 3D ----------------
    objs, plane = PL.detect_and_locate(img, d, intr, calib, waist, head, conf=args.conf)
    tz, tz_src = PL.robust_table_z(calib, waist, head, d, intr, plane=plane, cvol=None)
    print("桌面高度(初算) %.1f mm  [%s]" % (tz if tz is not None else 0, tz_src))
    print("桌面基座高度: %s mm" % ("?" if tz is None else "%.1f" % tz))

    # 篮子候选落点：框内网格采样 + 只保留贴近桌面的点
    basket_candidates = {}
    for o in objs:
        if "basket" not in o["cls"]:
            continue
        cands = sample_basket_candidates(o["bbox"], d, intr, calib, waist, head, tz)
        basket_candidates[o["cls"]] = cands
        if len(cands):
            print("  %-12s 候选落点 %d 个  x[%.0f,%.0f] y[%.0f,%.0f]"
                  % (o["cls"], len(cands), cands[:,0].min(), cands[:,0].max(),
                     cands[:,1].min(), cands[:,1].max()))

    print("\n检测目标 %d 个:" % len(objs))
    for o in objs:
        tag = ""
        if o["cls"] in SORTING_RULES:
            tag = "  <- 需分拣 → %s" % SORTING_RULES[o["cls"]]
        elif "basket" in o["cls"]:
            tag = "  [篮子]"
        else:
            tag = "  (忽略)"
        print("  %-14s conf=%.2f 基座%s%s" % (o["cls"], o["conf"], o["base_xyz_mm"], tag))

    # ---------------- 防撞体积 + 桌面箱体 ----------------
    cvol = None
    table_box = None
    try:
        T_bc = calib.get_T_base_cam(waist, head[0], head[1])
        cvol = CollisionVolume(cell_mm=10.0).build(d, intr, T_bc)
        # 桌面实心箱体：z_top 才是可信的桌面基准（cvol 原点投影偏低 24.9mm）
        from atom_skill.guardrail import table_box_from_depth
        table_box = table_box_from_depth(d, intr, T_bc, down_mm=500.0)
        print("桌面箱体 x[%.1f, %.1f] y[%.1f, %.1f] z_top=%.1f z_bottom=%.1f"
              % table_box)
        tz, tz_src = PL.robust_table_z(calib, waist, head, d, intr, plane=plane,
                                       cvol=cvol, table_box=table_box)
        print("桌面高度(最终) %.1f mm  [%s]" % (tz, tz_src))
        cs = cvol.summary()
        print("\n防撞体积 %dx%d格 覆盖%.0f%% 障碍%d格 最高%.0fmm"
              % (cs["grid"][1], cs["grid"][0], cs["coverage"]*100,
                 cs["obstacle_cells"], cs["max_obstacle_mm"] or 0))
    except Exception as e:
        print("\n防撞体积/箱体构建失败: %s" % e)

    # ---------------- 任务规划 ----------------
    print("\n" + "=" * 80)
    print("任务规划（规则: %s）" % SORTING_RULES)
    print("=" * 80)
    tp = TaskPlanner(kin, cfg, cvol=cvol, table_z_mm=tz, table_box=table_box)
    plan = tp.build(objs, basket_candidates, st)

    print("篮子候选落点数: %s" % plan["basket_candidate_counts"])
    if not plan["basket_candidate_counts"]:
        print("!! 未识别到篮子，无法生成任务")

    print("\n共 %d 个任务:" % plan["summary"]["total"])
    for t in plan["tasks"]:
        print("\n  [任务 %d] %s -> %s  臂=%s  %s"
              % (t["idx"], t["cls"], t["dest"], t["arm"],
                 "OK" if t["ok"] else "FAIL: " + t["reason"]))
        print("    抓取点 %s mm   投放点 %s mm   策略: %s"
              % (t["pick_xyz"], t["drop_xyz"], t.get("strategy") or "-"))
        m = (t.get("place") or {}).get("drop_margin")
        if m:
            print("    投放余量: %.0f mm  %s" % (m["margin_mm"] or 0,
                  "OK" if m["ok"] else "!! " + m["reason"]))
        for phase in ("pick", "place"):
            ph = t[phase]
            for name, s in ph.get("stages", {}).items():
                if s.get("ok"):
                    print("    %-5s %-13s pose=%s  IK %.2fmm/%.2f°"
                          % (phase, name, s["pose"], s["pos_err_mm"], s["rot_err_deg"]))
                else:
                    print("    %-5s %-13s FAIL: %s" % (phase, name, s.get("reason")))
        for v in (t["pick"].get("violations") or []) + (t["place"].get("violations") or []):
            print("    !! %s" % v)
        # 手部动作 + 交织时序
        seq = t.get("sequence") or []
        if seq:
            print("\n    完整动作时序（含手部）:")
            tt = 0.0
            for i, a in enumerate(seq, 1):
                if a["type"] == "hand":
                    tt += a["duration_s"]
                    print("      %2d. [手]  %-9s %5.2fs  q6=%s"
                          % (i, a["action"], a["duration_s"],
                             [round(v, 2) for v in a["q6_rad"]]))
                    if a.get("note"):
                        print("           %s" % a["note"])
                else:
                    print("      %2d. [臂]  %-13s pose=%s" % (i, a["stage"], a["pose"]))
                    if a.get("note"):
                        print("           %s" % a["note"])
            print("      手部累计耗时 %.2fs（不含手臂运动）" % tt)
            gw = check_grasp_width()
            print("      夹持宽度校验: %s 预估 %.0fmm / 瓶径 %.0fmm %s"
                  % ("OK" if gw["ok"] else "!!", gw["estimated_width_mm"],
                     gw["bottle_diameter_mm"], gw["note"]))

    # ---------------- 轨迹仿真 ----------------
    print("\n" + "=" * 80)
    print("完整轨迹仿真（抓 -> 抬 -> 转场 -> 投 -> 撤）")
    print("=" * 80)
    sim_results = []
    for t in plan["tasks"]:
        if not t["ok"]:
            continue
        arm = t["arm"]
        key = "left_arm_deg" if arm == "left_arm" else "right_arm_deg"
        # 抓取目标自身需从防撞体积排除（它本身就是障碍但必须能到达）
        tbl = (t["pick"].get("target_base_mm") or t["pick_xyz"])
        excl_t = (float(tbl[0]), float(tbl[1]), 45.0) if tbl and len(tbl) >= 2 else None
        sim = TrajectorySim(kin, cvol=cvol, table_z_mm=tz,
                            margin_mm=float(cfg["robot"]["safety"].get("table_z_margin_mm", 25.0)),
                            exclude_xy=excl_t)
        q = list(st[key])
        # 若当前姿态越界，先回预备位
        p_cur = kin.fk_arm_pose(arm, q, waist_q_deg=waist, use_tcp=True)
        ok_cur, _ = kin.check_workspace(arm, p_cur, table_z_mm=tz, table_z_margin_mm=25.0)
        print("\n  [任务 %d] %s  (臂=%s)" % (t["idx"], t["cls"], arm))
        if not ok_cur:
            home = cfg.get("home_pose_deg", {}).get(
                "right_arm" if arm == "right_arm" else "left_arm")
            if home:
                r = sim.check_segment(arm, q, home, waist, "回预备位", is_recovery=True)
                rc = r["recovery"]
                print("    回预备位      %s %.2fs 终点%s"
                      % ("OK " if (rc["end_ok"] and r["safety_violations"] == 0) else "BAD",
                         r["duration_s"], "合规" if rc["end_ok"] else "仍越界"))
                q = list(home)

        total = 0.0
        all_ok = True
        for phase in ("pick", "place"):
            for name, s in t[phase]["stages"].items():
                if not s.get("ok") or not s.get("q_deg"):
                    continue
                r = sim.check_segment(arm, q, s["q_deg"], waist, "%s.%s" % (phase, name))
                good = (r["safety_violations"] == 0 and r["cvol_blocks"] == 0 and r["vel_ok"])
                total += r["duration_s"]
                print("    %-16s %s %5.2fs Δq=%5.1f° Z[%.0f,%.0f]%s"
                      % ("%s.%s" % (phase, name), "OK " if good else "BAD",
                         r["duration_s"], r["max_joint_delta_deg"],
                         r["z_range_mm"][0], r["z_range_mm"][1],
                         "" if r.get("detour_ratio") is None else " 绕行x%.2f" % r["detour_ratio"]))
                if not good:
                    all_ok = False
                    if r["safety_violations"]:
                        print("        安全: %s" % r["safety_detail"][:2])
                    if r["cvol_blocks"]:
                        print("        防撞: %s" % r["cvol_detail"][:2])
                q = s["q_deg"]
        print("    合计 %.2fs  |  %s" % (total, "安全通过" if all_ok else "存在问题"))
        sim_results.append({"idx": t["idx"], "cls": t["cls"], "ok": all_ok,
                            "time_s": round(total, 2)})

    # ---------------- 护栏校验（权威判据）----------------
    # Guardrail 用 hppfcl 算真实网格距离 + 实心桌面箱体，
    # 能拦住"手在桌下往前伸、在桌内升上来"这类高程图看不出的情况。
    print("\n" + "=" * 80)
    print("护栏校验（hppfcl 网格距离 + 实心桌面箱体）")
    print("=" * 80)
    guard_results = []
    if table_box is None:
        print("  !! 无桌面箱体，护栏桌面检查不可用")
    else:
        try:
            from atom_skill.guardrail import Guardrail
            gr = Guardrail(table_z_mm=float(table_box[4]), table_box=table_box, policy="warn")
            print("  桌面箱体 z_top=%.1f  policy=warn（桌面<10mm 仍硬拦）"
                  % table_box[4])
            for t in plan["tasks"]:
                if not t["ok"]:
                    continue
                arm = t["arm"]
                other = t["arm"] == "right_arm" and st["left_arm_deg"] or st["right_arm_deg"]
                other7 = list(st["left_arm_deg"]) if arm == "right_arm" else list(st["right_arm_deg"])
                print("\n  [任务 %d] %s (臂=%s)" % (t["idx"], t["cls"], arm))

                # 抓取段：从当前姿态串起 pre_approach/approach_side/descend/grasp/lift
                pick_stages = t["pick"]["stages"]
                cur_q = list(st["right_arm_deg"] if arm == "right_arm" else st["left_arm_deg"])
                r = gr.check_stages(arm, pick_stages, other7, waist, head,
                                    start_q7=cur_q, steps_per_seg=14)
                okp = bool(r.get("ok"))
                mn = r.get("min_mm")
                w = r.get("worst") or {}
                pair = " <-> ".join(w.get("pair", ["-", "-"])) if w.get("pair") else "-"
                print("    抓取段（含当前姿态直达）%s  最小 %s mm  %s"
                      % ("OK  " if okp else "BLOCK", "%.1f" % mn if mn is not None else "-", pair))
                if not okp:
                    fa = r.get("failed_at")
                    print("        失败点: %s" % (fa if fa else r.get("reason")))
                    if r.get("start_contact"):
                        print("        起点接触（已豁免）: %.1f mm" % r["start_contact"]["min_mm"])

                # 投放段
                place_stages = t["place"]["stages"]
                lift_q = pick_stages.get("lift", {}).get("q_deg")
                r2 = gr.check_stages(arm, place_stages, other7, waist, head,
                                     start_q7=lift_q, steps_per_seg=14)
                okq = bool(r2.get("ok"))
                mn2 = r2.get("min_mm")
                w2 = r2.get("worst") or {}
                pair2 = " <-> ".join(w2.get("pair", ["-", "-"])) if w2.get("pair") else "-"
                print("    投放段                %s  最小 %s mm  %s"
                      % ("OK  " if okq else "BLOCK", "%.1f" % mn2 if mn2 is not None else "-", pair2))
                if not okq:
                    print("        失败点: %s" % (r2.get("failed_at") or r2.get("reason")))

                guard_results.append({"idx": t["idx"], "pick_ok": okp,
                                      "place_ok": okq,
                                      "pick_min_mm": None if mn is None else round(mn, 1),
                                      "place_min_mm": None if mn2 is None else round(mn2, 1)})
        except Exception as e:
            import traceback
            print("  护栏初始化/校验失败: %s" % e)
            traceback.print_exc()

    # 护栏不通过则把任务标为不可执行（护栏是权威判据）
    for t in plan["tasks"]:
        g = next((x for x in guard_results if x["idx"] == t["idx"]), None)
        if g is not None and not (g["pick_ok"] and g["place_ok"]):
            t["ok"] = False
            t["reason"] = (t.get("reason", "") + " | 护栏未通过").strip(" |")

    # ---------------- 输出 ----------------
    plan["simulation"] = sim_results
    plan["state"] = {"waist_deg": round(waist, 2), "head_deg": [round(v, 2) for v in head],
                     "hips_height_mm": round(st["hips_height_mm"], 1), "fsm_id": st["fsm_id"]}
    plan["allow_motion"] = False
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(plan, f, ensure_ascii=False, indent=2)
    print("\n计划已保存: %s" % args.out)
    print("\n" + "=" * 80)
    ok_tasks = sum(1 for t in plan["tasks"] if t.get("ok"))
    print("可执行任务: %d / %d" % (ok_tasks, plan["summary"]["total"]))
    if guard_results:
        gok = sum(1 for g in guard_results if g["pick_ok"] and g["place_ok"])
        print("护栏通过: %d / %d" % (gok, len(guard_results)))
        for g in guard_results:
            print("  任务%d  抓取段 %s (%.1fmm)   投放段 %s (%.1fmm)"
                  % (g["idx"],
                     "OK" if g["pick_ok"] else "BLOCK", g["pick_min_mm"] or 0,
                     "OK" if g["place_ok"] else "BLOCK", g["place_min_mm"] or 0))
    print("[全程只读] 未使能、未下发任何指令。")


if __name__ == "__main__":
    main()
