# -*- coding: utf-8 -*-
"""视觉抓取闭环 —— 阶段3：放置规划 + 穿桌扫描（仍不下发指令）

投放点不用检测框中心，而是用 task_planner.sample_basket_candidates
在篮内采样落在桌面上的点，再挑选"尽量靠篮心且右臂够得到"的。

原因：红篮检测框中心 (696, -187) 距原点 720mm，右臂工作空间上限 620mm，
     用框中心必然不可达。篮子近侧内部是可达的。
"""
from __future__ import annotations
import json
import math
import os
import sys

import numpy as np

ALLOW_MOTION = False
OUT = "/home/dobotpc2/pipeline_test"

PALM_HALF = 20.0
TABLE_MARGIN = 25.0
LINK_R = 35.0
JOINT_R = 40.0
LINK_STEP = 0.02
HAND_AXIS = [0.0, 0.045, 0.090, 0.135, 0.177]
HAND_R = [40.0, 34.0, 28.0, 26.0, 24.0]
TORSO_Z = 0.1833
BASKET_EXCL_R = 220.0


def envelope_right(kin, waist, q7):
    from atom_skill.kinematics import rot_axis, make_se3, rot_z
    T = make_se3([0, 0, TORSO_Z], rot_z(np.radians(waist)))
    fr = [T.copy()]
    for i, (xyz, axis, lo, hi) in enumerate(kin._chain("right_arm")):
        T = T @ make_se3(xyz, rot_axis(axis, np.radians(q7[i])))
        fr.append(T.copy())
    pts = []
    for i in range(1, 8):
        p = fr[i][:3, 3] * 1000
        pts.append((p[0], p[1], p[2], JOINT_R, "j%d" % i))
    for i in range(1, 7):
        a, b = fr[i][:3, 3], fr[i + 1][:3, 3]
        L = float(np.linalg.norm(b - a))
        n = max(1, int(np.ceil(L / LINK_STEP)))
        for k in range(1, n):
            p = (a + (b - a) * (k / n)) * 1000
            pts.append((p[0], p[1], p[2], LINK_R, "L%d_%d" % (i, k)))
    Tw = fr[7]
    for j, (sd, r) in enumerate(zip(HAND_AXIS, HAND_R)):
        p = (Tw @ np.array([sd, 0, 0, 1.0]))[:3] * 1000
        pts.append((p[0], p[1], p[2], r, "hand%d" % j))
    return pts


def main():
    sys.path.insert(0, "/home/dobotpc2/atom_sorting")
    sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
    os.chdir("/home/dobotpc2/atom_sorting")

    import yaml
    from atom_skill.collision_volume import CollisionVolume
    from atom_skill.perception import CameraIntrinsics
    from ik_multiseed import solve_best, default_seeds
    from task_planner import sample_basket_candidates
    import self_collision_check as SCC
    import pipeline as PL

    assert ALLOW_MOTION is False

    P = json.load(open(OUT + "/cl_plan.json"))
    D = json.load(open(OUT + "/cl_measure.json"))
    cfg = yaml.safe_load(open("/home/dobotpc2/atom_sorting/config/robot_config.yaml",
                              encoding="utf-8"))
    cfg_r, calib_dict, kin, calib, perc = PL.load_runtime()

    waist = float(P["waist"])
    head = [float(v) for v in P["head"]]
    tz = float(P["tz"])
    left_now = [float(v) for v in D["pose"]["left_arm_deg"]]
    right_now = [float(v) for v in D["pose"]["right_arm_deg"]]
    qs = P["stages"]
    dest = P["dest"]

    print("=" * 80)
    print("视觉抓取闭环 —— 阶段3（放置 + 穿桌扫描）")
    print("=" * 80)
    print("  目标=%s  投放=%s  桌面=%.1fmm" % (P["target"]["name"], dest, tz))

    depth = np.load(OUT + "/cl_depth_m.npy")
    H, W = depth.shape
    T_bc = calib.get_T_base_cam(waist, head[0], head[1])
    intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5,
                            width=W, height=H, depth_scale=0.001)
    cvol = CollisionVolume(cell_mm=10.0).build(depth, intr, T_bc)

    # ---------- 篮内采样 ----------
    print("\n[1] 篮内落点采样")
    basket = None
    for o in D["objects"]:
        if o["cls"] == dest:
            basket = o
            break
    if basket is None:
        print("    !! 找不到 %s" % dest)
        return 2
    bbox = basket["bbox"]
    ctr = [float(v) for v in basket["base_xyz_mm"]]
    print("    %s 检测框=%s  框中心=[%.1f, %.1f, %.1f]" % (dest, bbox, ctr[0], ctr[1], ctr[2]))

    cands = sample_basket_candidates(bbox, depth, intr, calib, waist, head,
                                     table_z_mm=tz, inset_frac=0.22, grid=9)
    print("    篮内落点候选 %d 个" % len(cands))
    if len(cands) == 0:
        print("    !! 无候选点")
        return 2
    cx_all = float(np.median(cands[:, 0]))
    cy_all = float(np.median(cands[:, 1]))
    rx_all = float(np.percentile(cands[:, 0], 90))
    print("    候选范围 x[%.0f, %.0f] y[%.0f, %.0f]  几何中位[%.0f, %.0f]"
          % (cands[:, 0].min(), cands[:, 0].max(),
             cands[:, 1].min(), cands[:, 1].max(), cx_all, cy_all))

    lim = cfg["robot"]["safety"]["workspace_limits_mm"]["right_arm"]

    def in_box(p):
        return (lim["x"][0] <= p[0] <= lim["x"][1] and lim["y"][0] <= p[1] <= lim["y"][1]
                and lim["z"][0] <= p[2] <= lim["z"][1])

    # 按"离篮内几何中心近"排序，试 IK，取第一个能解的
    order = np.argsort(np.linalg.norm(cands[:, :2] - np.array([cx_all, cy_all]), axis=1))
    release_heights = list(range(240, 89, -10))
    chosen = None
    for oi in order:
        pt = cands[oi]
        dx, dy = float(pt[0]), float(pt[1])
        if not (lim["x"][0] + 10 <= dx <= lim["x"][1] - 10):
            continue
        if not (lim["y"][0] + 10 <= dy <= lim["y"][1] - 10):
            continue
        zh_ok = None
        for zh in release_heights:
            pose = [dx, dy, tz + zh, 0.0, 0.0, 0.0]
            ik, _ = solve_best(kin, "right_arm", pose, default_seeds("right_arm", qs["lift"]),
                               waist, position_only=True)
            if ik is not None and ik.pos_err_mm <= 5.0:
                zh_ok = zh
            elif zh_ok is not None:
                break
        if zh_ok is not None:
            chosen = (dx, dy, zh_ok)
            dcen = float(np.hypot(dx - cx_all, dy - cy_all))
            print("    选中落点 [%.1f, %.1f]  释放高度 %.0fmm  离篮心 %.0fmm"
                  % (dx, dy, zh_ok, dcen))
            break
    if chosen is None:
        print("    !! 篮内没有右臂可达的落点")
        return 2
    dx, dy, chosen_zh = chosen
    drop = [dx, dy, tz + chosen_zh]

    # ---------- 投放分段 ----------
    print("\n[2] 投放规划")
    excl = (dx, dy, BASKET_EXCL_R)
    drop_z = tz + chosen_zh
    hover_z = drop_z + 90.0
    transit_z = max(tz + 300.0, hover_z)
    print("    释放 z=%.1f (桌面上 %.0f)  悬停 z=%.1f  转场 z=%.1f"
          % (drop_z, chosen_zh, hover_z, transit_z))

    pstages = {
        "transit_high": [dx, dy, transit_z],
        "hover_basket": [dx, dy, hover_z],
        "drop":         [dx, dy, drop_z],
        "retreat":      [dx, dy, hover_z],
    }
    pq, pok = {}, True
    seed = qs["lift"]
    for name, p3 in pstages.items():
        p6 = [p3[0], p3[1], p3[2], 0.0, 0.0, 0.0]
        ik, _ = solve_best(kin, "right_arm", p6, default_seeds("right_arm", seed),
                           waist, position_only=True)
        if ik is None or not ik.success or ik.pos_err_mm > 5.0:
            print("    %-14s IK FAIL (%s)" % (name, "无解" if ik is None else ik.message))
            pok = False
            continue
        qq = [float(v) for v in ik.q_deg]
        pq[name] = qq
        p = kin.fk_arm_pose("right_arm", qq, waist_q_deg=waist, use_tcp=True)
        sc = SCC.check_pose(kin, waist, left_now, qq, head)
        blk, why = cvol.is_blocked(p[0], p[1], tcp_radius_mm=35.0,
                                   z_margin_mm=TABLE_MARGIN, exclude_xy=excl,
                                   frame="base", max_height_mm=p[2] - tz + 10.0)
        good = in_box(p) and (not blk) and sc["min_mm"] >= 20.0
        print("    %-14s IK%.2fmm TCP=[%6.1f %6.1f %6.1f] 盒内=%-5s 障=%-2s 自碰%.0f %s"
              % (name, ik.pos_err_mm, p[0], p[1], p[2], in_box(p),
                 "有" if blk else "无", sc["min_mm"], "OK" if good else "FAIL"))
        if blk:
            print("       阻塞: %s" % why)
        if not good:
            pok = False
        seed = qq

    # ---------- 穿桌扫描 ----------
    print("\n[3] 穿桌扫描（包络球 vs 桌面占地）")
    obs = cvol.obstacles()
    ii, jj = np.nonzero(obs)
    if len(ii) > 0:
        lx = cvol.x0 + (jj + 0.5) * cvol.cell
        ly = cvol.y0 + (ii + 0.5) * cvol.cell
        px = cvol.local_to_base(np.c_[lx, ly, np.zeros(len(lx))])
        TX0, TX1 = float(px[:, 0].min()) - 60.0, float(px[:, 0].max()) + 60.0
        TY0, TY1 = float(px[:, 1].min()) - 60.0, float(px[:, 1].max()) + 60.0
    else:
        TX0, TX1, TY0, TY1 = -1e9, 1e9, -1e9, 1e9
    print("    桌面占地(含外扩60) x[%.0f, %.0f] y[%.0f, %.0f]  z=%.1f"
          % (TX0, TX1, TY0, TY1, tz))

    seq = [("current", right_now)]
    for n in ["pre_approach", "approach_side", "grasp", "lift"]:
        if n in qs:
            seq.append((n, qs[n]))
    for n in ["transit_high", "hover_basket", "drop", "retreat"]:
        if n in pq:
            seq.append((n, pq[n]))

    sweep_ok = True
    for k in range(1, len(seq)):
        n0, q0 = seq[k - 1]
        n1, q1 = seq[k]
        viol, min_clear, lowest = 0, 1e9, 1e9
        for s in range(0, 81):
            t = s / 80.0
            sh = t * t * (3 - 2 * t)
            q = (np.array(q0) + (np.array(q1) - np.array(q0)) * sh).tolist()
            for (x, y, z, r, tag) in envelope_right(kin, waist, q):
                lowest = min(lowest, z - r)
                if TX0 <= x <= TX1 and TY0 <= y <= TY1:
                    cl = (z - r) - (tz + TABLE_MARGIN)
                    min_clear = min(min_clear, cl)
                    if cl < 0:
                        viol += 1
        cs = "%.0fmm" % min_clear if min_clear < 1e8 else "未进桌内"
        print("    %-14s -> %-14s 桌内净空 %-9s 最低球底 %6.0f 穿桌点 %d %s"
              % (n0, n1, cs, lowest, viol, "OK" if viol == 0 else "FAIL"))
        if viol > 0:
            sweep_ok = False

    # ---------- 汇总 ----------
    print("\n[4] 完整关节序列（右臂 7 轴，deg）")
    tot, cur_ = 0.0, right_now
    for n, q in seq[1:]:
        d = float(np.max(np.abs(np.array(q) - np.array(cur_))))
        tot += d
        print("    %-15s %-50s dmax=%.1f" % (n, [round(v, 1) for v in q], d))
        cur_ = q
    print("    累计 %.1f度  (4deg/s 约 %.0f 秒)" % (tot, tot / 4 * 1.5))

    allok = bool(P.get("ok")) and pok and sweep_ok
    json.dump({"pick": {k: qs[k] for k in qs}, "place": {k: pq[k] for k in pq},
               "waist": waist, "head": head, "tz": tz, "drop": drop, "dest": dest,
               "drop_z": drop_z, "drop_center_xy": [cx_all, cy_all], "ok": allok},
              open(OUT + "/cl_full.json", "w"), indent=2, ensure_ascii=False)
    print("\n    已保存 cl_full.json")
    print("\n" + "=" * 80)
    print("  抓取段 %s | 投放段 %s | 穿桌扫描 %s"
          % ("OK" if P.get("ok") else "FAIL",
             "OK" if pok else "FAIL", "OK" if sweep_ok else "FAIL"))
    print("=" * 80)
    return 0 if allok else 3


if __name__ == "__main__":
    sys.exit(main())
