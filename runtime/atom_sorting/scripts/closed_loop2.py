# -*- coding: utf-8 -*-
"""视觉抓取闭环 —— 阶段2：规划 + 全部安全校验（仍不下发指令）

输入 cl_measure.json（阶段1 的测量结果）
输出 抓取/投放的关节序列 + 逐项安全检查
"""
from __future__ import annotations
import json
import math
import os
import sys

import numpy as np

ALLOW_MOTION = False
OUT = "/home/dobotpc2/pipeline_test"

FINGER_LEN = 70.0
# TCP_BACK 决定"指尖越过瓶子远边缘多少"
#   tip_x = bx - TCP_BACK + FINGER_LEN
#   TCP_BACK=35 → 指尖正好落在远侧切点，余量 0.2mm（半径误差就会切进去）
#   TCP_BACK=25 → 指尖越过远边缘 10mm，横移最小距离 45mm，余量 10mm
TCP_BACK = 25.0
SIDE_OFFSET = 100.0
SIDE_LIFT = 30.0
PALM_HALF = 20.0
TABLE_MARGIN = 25.0
GRASP_ABOVE_TABLE = 75.0


def grasp_rpy(arm):
    return (0.0, 0.0, 0.0) if "right" in arm else (0.0, 0.0, 180.0)


def main():
    sys.path.insert(0, "/home/dobotpc2/atom_sorting")
    sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
    os.chdir("/home/dobotpc2/atom_sorting")

    import yaml
    from atom_skill.collision_volume import CollisionVolume
    from atom_skill.perception import CameraIntrinsics
    from ik_multiseed import solve_best, default_seeds
    import self_collision_check as SCC
    import pipeline as PL

    assert ALLOW_MOTION is False

    D = json.load(open(OUT + "/cl_measure.json"))
    cfg = yaml.safe_load(open("/home/dobotpc2/atom_sorting/config/robot_config.yaml",
                              encoding="utf-8"))
    cfg_r, calib_dict, kin, calib, perc = PL.load_runtime()

    pose = D["pose"]
    waist = float(pose["waist_deg"])
    head = [float(v) for v in pose["head_deg"]]
    left_now = [float(v) for v in pose["left_arm_deg"]]
    right_now = [float(v) for v in pose["right_arm_deg"]]
    tz = float(D["table_z"])

    print("=" * 80)
    print("视觉抓取闭环 —— 阶段2（规划 + 安全校验）")
    print("=" * 80)
    print("  腰=%.2f度  头=[%.2f, %.2f]度  桌面=%.1fmm" % (waist, head[0], head[1], tz))
    print("  右臂当前 = %s" % [round(v, 1) for v in right_now])

    # ---------- 选择目标 ----------
    RULES = {"orange_bottle": "red_basket", "green_bottle": "blue_basket"}
    cands = []
    for mm in D["measured"]:
        cls = mm["name"]
        if cls not in RULES:
            continue
        if mm["inlier_ratio"] < 0.25:
            continue
        if not (15.0 < mm["radius_mm"] < 55.0):
            continue
        if mm["reach_radius"] > 700.0:
            continue
        cands.append(mm)

    print("\n[1] 候选目标筛选（规则 + 拟合可信 + 可达）")
    if not cands:
        print("    !! 无可抓候选")
        return 2
    for mm in cands:
        print("    %-14s 轴心[%7.1f %7.1f] r=%.1f 内点%.0f%% 距原点%.0fmm -> %s"
              % (mm["name"], mm["axis_xy"][0], mm["axis_xy"][1], mm["radius_mm"],
                 mm["inlier_ratio"] * 100, mm["reach_radius"], RULES[mm["name"]]))
    tgt = cands[0]
    bx, by = tgt["axis_xy"]
    dest = RULES[tgt["name"]]
    print("\n    选定: %s -> %s" % (tgt["name"], dest))

    # ---------- 篮子 ----------
    basket = None
    for o in D["objects"]:
        if o["cls"] == dest and o["base_xyz_mm"] is not None:
            basket = o
            break
    if basket is None:
        print("    !! 未检测到 %s" % dest)
        return 2
    drop = [float(v) for v in basket["base_xyz_mm"]]
    print("    %s 中心 = [%.1f, %.1f, %.1f]" % (dest, drop[0], drop[1], drop[2]))

    # ---------- 防撞体积 ----------
    print("\n[2] 重建防撞体积")
    depth = np.load(OUT + "/cl_depth_m.npy")
    H, W = depth.shape
    T_bc = calib.get_T_base_cam(waist, head[0], head[1])
    intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5,
                            width=W, height=H, depth_scale=0.001)
    cvol = CollisionVolume(cell_mm=10.0).build(depth, intr, T_bc)
    print("    网格 %d x %d 格 (%.0fmm)  桌面基准 %.1fmm"
          % (cvol.hmap.shape[1], cvol.hmap.shape[0], cvol.cell, cvol.table_z_base_mm))

    # ---------- 抓取规划 ----------
    print("\n[3] 抓取规划")
    gz = tz + GRASP_ABOVE_TABLE
    rx, ry, rz = grasp_rpy("right_arm")
    grasp_x = bx - TCP_BACK
    side_y = by - SIDE_OFFSET
    r_bot = tgt["radius_mm"]
    print("    瓶轴 = [%.1f, %.1f]  r=%.1f  瓶顶 z=%.1f" % (bx, by, r_bot, tgt["z_high"]))
    print("    抓取高度 gz = %.1f (桌面 %+.0fmm)" % (gz, gz - tz))
    print("    TCP_BACK = %.0f -> TCP x = %.1f" % (TCP_BACK, grasp_x))
    print("    虎口中心 x = %.1f (瓶轴 %.1f, 偏差 %.1f)"
          % (grasp_x + TCP_BACK, bx, grasp_x + TCP_BACK - bx))
    print("    指尖 x = %.1f (距瓶轴 %.0f, 余量 %.0f)"
          % (grasp_x + FINGER_LEN, abs(grasp_x + FINGER_LEN - bx),
             abs(grasp_x + FINGER_LEN - bx) - r_bot))

    stages = {
        "pre_approach":  [grasp_x, side_y, gz + SIDE_LIFT],
        "approach_side": [grasp_x, by, gz],
        "grasp":         [grasp_x, by, gz],
        "lift":          [grasp_x, by, gz + 120.0],
    }

    lim = cfg["robot"]["safety"]["workspace_limits_mm"]["right_arm"]

    def in_box(p):
        return (lim["x"][0] <= p[0] <= lim["x"][1] and lim["y"][0] <= p[1] <= lim["y"][1]
                and lim["z"][0] <= p[2] <= lim["z"][1])

    qs, ok_all = {}, True
    seed = right_now
    for name, p3 in stages.items():
        p6 = [p3[0], p3[1], p3[2], rx, ry, rz]
        ik, _ = solve_best(kin, "right_arm", p6, default_seeds("right_arm", seed),
                           waist, position_only=False, pos_tol=1.5)
        if ik is None or not ik.success:
            print("    %-14s IK FAIL" % name)
            ok_all = False
            continue
        qq = [float(v) for v in ik.q_deg]
        qs[name] = qq
        p = kin.fk_arm_pose("right_arm", qq, waist_q_deg=waist, use_tcp=True)
        sc = SCC.check_pose(kin, waist, left_now, qq, head)
        # approach_side 与 grasp 同 XY，目标瓶自身不是障碍，三处都要排除
        excl = (bx, by, r_bot + 15.0) if name in ("approach_side", "grasp", "lift") else None
        blk, why = cvol.is_blocked(p[0], p[1], tcp_radius_mm=35.0,
                                   z_margin_mm=TABLE_MARGIN, exclude_xy=excl,
                                   frame="base", max_height_mm=p[2] - tz + 10.0)
        palm_clear = p[2] - PALM_HALF - tz
        inb = in_box(p)
        good = inb and (not blk) and sc["min_mm"] >= 20.0
        print("    %-14s IK%.2fmm TCP=[%6.1f %6.1f %6.1f] 掌心距桌%6.1f 盒内=%-5s 障=%-2s 自碰%.0f %s"
              % (name, ik.pos_err_mm, p[0], p[1], p[2], palm_clear, inb,
                 "有" if blk else "无", sc["min_mm"], "OK" if good else "FAIL"))
        if blk:
            print("       阻塞: %s" % why)
        if not good:
            ok_all = False
        seed = qq

    # ---------- 指尖轨迹 ----------
    print("\n[4] 指尖轨迹（approach_side 横移段）")
    if "pre_approach" in qs and "approach_side" in qs:
        qa, qb = qs["pre_approach"], qs["approach_side"]
        min_d = 1e9
        for k in range(11):
            t = k / 10.0
            s = t * t * (3 - 2 * t)
            qq = (np.array(qa) + (np.array(qb) - np.array(qa)) * s).tolist()
            T = kin.fk_arm_se3("right_arm", np.radians(qq),
                               waist_q_rad=np.radians(waist), use_tcp=True)
            tip = (T @ np.array([FINGER_LEN / 1000.0, 0, 0, 1.0]))[:3] * 1000
            d = float(np.hypot(tip[0] - bx, tip[1] - by))
            min_d = min(min_d, d)
            note = ""
            if d < r_bot:
                note = "  <<< 进瓶!"
            elif d < r_bot + 10:
                note = "  <贴近"
            print("    t=%.1f 指尖=[%6.0f %6.0f] 距瓶轴 %5.0f%s" % (t, tip[0], tip[1], d, note))
        print("    最小距离 %.0f (瓶半径 %.0f, 余量 %.0f)"
              % (min_d, r_bot, min_d - r_bot))
        if min_d < r_bot:
            ok_all = False

    # ---------- 路径自碰撞 ----------
    print("\n[5] 路径自碰撞")
    cur = right_now
    for name in ["pre_approach", "approach_side", "grasp", "lift"]:
        if name not in qs:
            continue
        worst, viol = SCC.check_path(kin, [cur, qs[name]], waist, head, left_now, 15)
        good = worst["min_mm"] >= 20.0 and len(viol) == 0
        print("    %-14s 最差%.0fmm %-6s 危险点%d %s"
              % (name, worst["min_mm"], worst["level"], len(viol), "OK" if good else "FAIL"))
        if not good:
            ok_all = False
        cur = qs[name]

    # ---------- 关节序列 ----------
    print("\n[6] 关节序列（右臂 7 轴，deg）")
    print("    当前          = %s" % [round(v, 1) for v in right_now])
    tot = 0.0
    cur = right_now
    for name in ["pre_approach", "approach_side", "grasp", "lift"]:
        if name not in qs:
            continue
        q = qs[name]
        d = float(np.max(np.abs(np.array(q) - np.array(cur))))
        tot += d
        print("    %-14s= %s  dmax=%.1f" % (name, [round(v, 1) for v in q], d))
        cur = q
    print("    累计 dmax %.1f度  (4deg/s 约 %.0f 秒)" % (tot, tot / 4 * 1.5))

    json.dump({"target": tgt, "dest": dest, "drop": drop, "gz": gz,
               "waist": waist, "head": head, "tz": tz,
               "stages": qs, "ok": ok_all},
              open(OUT + "/cl_plan.json", "w"), indent=2, ensure_ascii=False)
    print("\n    已保存 cl_plan.json")
    print("\n" + "=" * 80)
    print("  结论: %s" % ("OK 抓取段全部通过" if ok_all else "FAIL 存在问题"))
    print("=" * 80)
    return 0 if ok_all else 3


if __name__ == "__main__":
    sys.exit(main())
