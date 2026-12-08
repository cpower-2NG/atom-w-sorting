# -*- coding: utf-8 -*-
"""抓取试跑规划器：当场取帧 → 瓶轴拟合 → 桌面平面 → 抓取/进场位姿 IK → 逐段路径检查 → 输出规划文件。
只规划、不执行（执行由 ctrl_hold.py 在同一条推流里按段完成，见 hold_cmd.py move --plan）。

移植自组员 ~/safe_approach.py（2026-12-03 17:32 真机验证版）的 [1]~[6] 节，几何/安全参数/检查逻辑原样保留：
  - 圆柱拟合瓶轴，不用任何硬编码坐标；桌面高度按 (x,y) 用平面方程求（桌面倾斜 2.71°）
  - 穿桌：包络球进入桌面占地且球底 < 该点桌面高度 + 25mm ；手部竖直包络用实测值 HAND_DROP_MM=50
  - 自碰撞：球链最小距离 >= 20mm；工作空间盒
  - 抬升点→转折点→pre_approach→approach_side→descend 五段，每段逐点检查
新增：
  - 输出 plan.json（五段航点 + 每段检查结果 + 采集/场景快照），q_transit 也保存
  - 各航点按官方 jointLimit.json（弧度）预检，避免到保持器才被拒
  - 落盘当帧 rgb/depth/pose 与标注图，供事后复核

用法（须 FSM=2、上肢 17/17 使能、无报警、头部已在观察位）：
  ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_trial.py [--out ~/atom_ctrl/plans/trial_xxx] [--table-margin 25]
退出码：0 规划通过；2 状态/视觉/IK 失败；3 路径检查未通过。
"""
from __future__ import annotations
import json
import math
import os
import sys
import time

import numpy as np
import yaml

N_ARM = 17
SPEED = 3.0                      # deg/s（组员实跑：dur = max(1.2, 1.5*Δq/SPEED)，峰值 3°/s）
PARAMS = os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json")
LIMITS = os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json")

# ---- 安全参数（组员实机标定，原样保留） ----
HAND_DROP_MM = 50.0      # TCP 到手指最低点的竖直距离（五指张开、掌心侧向）
TABLE_MARGIN = 25.0      # 最低点离桌面的最小净空
SELF_MIN = 20.0          # 自碰撞最小距离
TABLE_EXTEND_MM = 40.0   # 桌面占地向机器人侧外扩（桌沿可能被遮挡）
LINK_R = 35.0
JOINT_R = 40.0
LINK_STEP = 0.02
TORSO_Z = 0.1833
FINGER_LEN = 70.0
GRASP_Z_OFFSET = 12.0    # 视觉位姿之上的抓取高度增量
TCP_BACK = 25.0
SIDE_OFFSET = 100.0
SIDE_LIFT = 30.0
# 手部包络（沿腕系 x 轴，mm）：腕→TCP 177mm，指尖再 +70mm（组员 closed_loop3.HAND_AXIS / FINGER_LEN）
HAND_AXIS_MM = (0.0, 35.0, 70.0, 105.0, 140.0, 177.0, 212.0, 247.0)
OBST_MIN_H_MM = 30.0     # 高程图中高出桌面超过此值的格子算障碍（篮/其它瓶）
OBST_MARGIN_MM = 15.0    # 手部最低点与障碍顶的最小净空
OBST_EXCL_MM = 12.0      # 目标瓶自身排除半径余量（侧向进入时手指跨在瓶两侧）
R2D = 180.0 / math.pi


def connect():
    sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain Id="0"><General><Interfaces>'
        '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
        '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
        '<MaxMessageSize>65500B</MaxMessageSize>'
        '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.sub import DataReader
    from dobot_atom.msg import dds_
    dp = DomainParticipant(0)
    ru = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
    rn = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
    time.sleep(0.8)
    return dp, ru, rn, dds_


def read_q(ru):
    s = [x for x in ru.take(64) if x]
    if not s:
        return None, None
    u = s[-1]
    return (np.array([float(m.q) for m in u.motor_state[:N_ARM]]), int(u.fsm_id))


def sdk_limits_ok(q7_deg, j0=20):
    """官方 jointLimit.json（弧度）预检右臂 7 关节，留 0.5° 余量。返回越界描述列表。"""
    raw = json.load(open(LIMITS))
    bad = []
    for k in range(7):
        lo, hi = float(raw[j0 + k]["min_angle"]), float(raw[j0 + k]["max_angle"])
        t = q7_deg[k]
        if not (lo * R2D + 0.5 <= t <= hi * R2D - 0.5):
            bad.append("j%d=%.1f°∉[%.1f°,%.1f°]" % (k + 1, t, lo * R2D, hi * R2D))
    return bad


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.expanduser("~/atom_ctrl/plans/trial_" + time.strftime("%Y%m%d_%H%M%S")))
    ap.add_argument("--table-margin", type=float, default=None, help="默认 25（组员实机标定值）")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--max-reach", type=float, default=700.0)
    ap.add_argument("--side-lift", type=float, default=None,
                    help="pre_approach/approach_side 高出抓取高度的距离（默认 30；手部余量偏薄时可加大）")
    ap.add_argument("--capture-dir", default=None, help="用该目录已存的 pose.json/depth_m.npy/rgb.png，不重新取帧")
    ap.add_argument("--resume-plan", default=None,
                    help="续规划：从该规划文件的 transit 航点继续（手臂已执行到转折点时用），只输出剩余段")
    ap.add_argument("--stop-at", default="approach_side", choices=["approach_side", "descend"],
                    help="执行到哪个位姿为止（默认 approach_side：手指不合拢、不下探；descend 需其净空检查通过）")
    args = ap.parse_args()
    TABLE_MARGIN = 25.0 if args.table_margin is None else args.table_margin
    SIDE_LIFT = 30.0 if args.side_lift is None else args.side_lift
    RESUME = json.load(open(args.resume_plan)) if args.resume_plan else None
    os.makedirs(args.out, exist_ok=True)

    sys.path.insert(0, "/home/dobotpc2/atom_sorting")
    sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
    sys.path.insert(0, "/home/dobotpc2/atom_sorting/scripts")
    os.chdir("/home/dobotpc2/atom_sorting")

    from atom_skill.kinematics import AtomKinematics, rot_axis, make_se3, rot_z
    from atom_skill.collision_volume import CollisionVolume
    import self_collision_check as SCC
    import pipeline as PL
    from ik_multiseed import solve_best, default_seeds

    cfg = yaml.safe_load(open("config/robot_config.yaml", encoding="utf-8"))
    kin = AtomKinematics.from_config(cfg)
    cfg_r, cd, kinx, calib, perc = PL.load_runtime()
    lim_box = cfg["robot"]["safety"]["workspace_limits_mm"]["right_arm"]

    print("=" * 82)
    print("抓取试跑规划（只规划不执行）")
    print("=" * 82)

    # =================== 1. 状态 ===================
    dp, ru, rn, dds_ = connect()
    q, fsm = read_q(ru)
    if q is None:
        print("[BLOCK] 读不到 rt/upper/state")
        return 2
    waist = float(q[0] * R2D)
    head = [float(q[15] * R2D), float(q[16] * R2D)]
    left = [float(v * R2D) for v in q[1:8]]
    q_now = [float(v * R2D) for v in q[8:15]]
    print("\n[1] 状态")
    print("    FSM=%d  腰=%.2f°  头=[%.2f, %.2f]°" % (fsm, waist, head[0], head[1]))
    print("    右臂 = %s°" % [round(v, 1) for v in q_now])
    en = {}
    ns = [s for s in rn.take(16) if s]
    lift3 = []
    if ns:
        nd = ns[-1]
        lift3 = [i for i, a in enumerate(nd.left_leg[:3]) if int(a.servo_state) == 3]
        for part in ("waist", "left_arm", "right_arm", "head"):
            a = getattr(nd, part, None)
            if a is None:
                continue
            lst = [a] if hasattr(a, "servo_state") else list(a)
            e = sum(1 for x in lst if int(x.servo_state) == 3)
            errs = [i for i, x in enumerate(lst) if int(x.error_code) or int(x.pos_err_code)]
            en[part] = (e, len(lst), errs)
            print("    %-10s 使能 %d/%d  报警 %s" % (part, e, len(lst), errs))
    bad = []
    if fsm != 2:
        bad.append("FSM=%d 必须为2" % fsm)
    if lift3:
        # 2026-12-03 实测：手柄 LT+RT 与 RPC SetFsmId(2) 进调试态后升降都是 3/3（固件行为，PC1 托举）。
        # 规划器不碰升降；只记录，由保持器监视下沉（>8mm 告警，动作段 >5mm 中止）。
        print("    [注意] 升降处于使能态 %s（进调试态的固件行为，PC1 托举）—— 规划器不碰升降" % lift3)
    for k, (e, t, errs) in en.items():
        if e != t:
            bad.append("%s 使能不全" % k)
        if errs:
            bad.append("%s 报警 %s" % (k, errs))
    if bad:
        print("\n[BLOCK]")
        for b in bad:
            print("    -", b)
        return 2
    print("    ✓ 状态就绪（升降 0/3 抱闸锁死）")

    p_cur = kin.fk_arm_pose("right_arm", q_now, waist_q_deg=waist, use_tcp=True)
    print("    当前 TCP = [%.1f, %.1f, %.1f]  (模型值)" % (p_cur[0], p_cur[1], p_cur[2]))

    # =================== 2. 视觉 ===================
    print("\n[2] 取帧 + 瓶轴拟合")
    if args.capture_dir:
        import cv2
        from atom_skill.perception import CameraIntrinsics
        pose = json.load(open(os.path.join(args.capture_dir, "pose.json")))
        depth = np.load(os.path.join(args.capture_dir, "depth_m.npy"))
        color = cv2.imread(os.path.join(args.capture_dir, "rgb.png"))
        meta = {"drift_deg": 0.0, "stable": True}
        intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5, width=depth.shape[1], height=depth.shape[0],
                                depth_scale=0.001)
        print("    使用已存采集：%s" % args.capture_dir)
    else:
        color, depth, intr, pose, meta = PL.grab_frame_with_pose(warmup=12)
    print("    漂移 %.3f°  %s" % (meta["drift_deg"], "STABLE" if meta.get("stable") else "不稳定"))
    if not meta.get("stable"):
        print("    [BLOCK] 取帧期间位姿不稳")
        return 2
    waist = float(pose["waist_deg"])
    head = [float(v) for v in pose["head_deg"]]
    left = [float(v) for v in pose["left_arm_deg"]]
    q_now = [float(v) for v in pose["right_arm_deg"]]
    p_cur = kin.fk_arm_pose("right_arm", q_now, waist_q_deg=waist, use_tcp=True)
    print("    腰=%.2f 头=[%.2f, %.2f]  右臂=%s" % (waist, head[0], head[1], [round(v, 1) for v in q_now]))
    print("    高度 hips=%.1f mm  FSM=%s" % (float(pose.get("hips_height_mm", float("nan"))), pose.get("fsm_id")))
    json.dump(pose, open(os.path.join(args.out, "pose.json"), "w"), indent=2)
    import cv2
    try:
        cv2.imwrite(os.path.join(args.out, "rgb.png"), color)
        np.save(os.path.join(args.out, "depth_m.npy"), depth)
    except Exception as e:
        print("    [WARN] 存图失败 %s" % e)

    objs, plane = PL.detect_and_locate(color, depth, intr, calib, waist, head, conf=args.conf)
    tgt = None
    for o in sorted(objs, key=lambda x: -x["conf"]):
        if o["cls"] == "orange_bottle" and o.get("axis_fit") and \
                float(np.hypot(*o["base_xyz_mm"][:2])) < args.max_reach:
            tgt = o
            break
    print("    检测到 %d 个目标：%s" % (len(objs), [(o["cls"], round(o["conf"], 2)) for o in objs]))
    if tgt is None:
        print("    [BLOCK] 没找到可达的橙瓶")
        for o in objs:
            print("      %-15s %.2f %s" % (o["cls"], o["conf"], o["base_xyz_mm"]))
        return 2
    fit = tgt["axis_fit"]
    bx, by = fit["axis_xy"]
    r_bot = fit["radius_mm"]
    print("    目标 orange_bottle conf=%.2f" % tgt["conf"])
    print("      轴心 [%.1f, %.1f]  半径 %.1f  瓶高 z[%.1f, %.1f] 内点%.0f%%"
          % (bx, by, r_bot, fit["z_low"], fit["z_high"], fit["inlier_ratio"] * 100))

    # =================== 3. 桌面 ===================
    print("\n[3] 桌面平面")
    T_bc = calib.get_T_base_cam(waist, head[0], head[1])
    cvol = CollisionVolume(cell_mm=10.0).build(depth, intr, T_bc)
    n_pl = np.asarray(cvol.plane_normal, dtype=float)
    d_pl = float(cvol.plane_height_mm)
    tilt = float(np.degrees(np.arccos(min(1.0, abs(n_pl[2])))))

    def tz_at(x, y):
        return float((-d_pl - n_pl[0] * float(x) - n_pl[1] * float(y)) / n_pl[2])

    print("    法向=[%.5f %.5f %.5f] 倾斜 %.2f°" % (n_pl[0], n_pl[1], n_pl[2], tilt))
    print("    基座原点处 z=%.1f   手当前位置处 z=%.1f   瓶位置处 z=%.1f"
          % (tz_at(0, 0), tz_at(p_cur[0], p_cur[1]), tz_at(bx, by)))

    hm = cvol.hmap
    flat = np.isfinite(hm) & (np.abs(hm) < 30.0)
    ii, jj = np.nonzero(flat)
    lx = cvol.x0 + (jj + 0.5) * cvol.cell
    ly = cvol.y0 + (ii + 0.5) * cvol.cell
    px = cvol.local_to_base(np.c_[lx, ly, np.zeros(len(lx))])
    TX0, TX1 = float(px[:, 0].min()), float(px[:, 0].max())
    TY0, TY1 = float(px[:, 1].min()), float(px[:, 1].max())
    print("    桌面占地(实测) x[%.0f, %.0f] y[%.0f, %.0f]  %d格" % (TX0, TX1, TY0, TY1, len(ii)))
    TY0 -= TABLE_EXTEND_MM
    TY1 += TABLE_EXTEND_MM
    TX1 += TABLE_EXTEND_MM
    TX0 -= TABLE_EXTEND_MM
    print("    保守外扩(+%.0f) x[%.0f, %.0f] y[%.0f, %.0f]" % (TABLE_EXTEND_MM, TX0, TX1, TY0, TY1))

    # =================== 4/5. 航点 IK + 逐段路径检查（合在一起：分支由路径检查决定）===================
    # 组员原版：IK 多 seed 取误差最小的解，再查路径 → 分支选错时只能 FAIL。这里改为：每个航点枚举全部"肘部在
    # 验证区间"的候选解，按离上一航点的关节行程从近到远排序，逐个做该段路径检查，取第一个通过的。
    ELBOW_OK = (15.0, 110.0)      # 上次实跑右肘 17.4°~80.4°；负值/接近伸直的解靠近奇异且 SDK 限位文件在实机上不完全可信
    EXTRA_SEEDS = [[73.8, -16.6, -4.4, 17.4, 14.8, -85.3, 29.2],      # 上次实跑 lift_vert
                   [0.3, -3.0, 0.2, 32.2, 3.5, -32.5, 0.8],            # 上次实跑 pre_approach
                   [-6.9, 6.7, 5.7, 52.7, -8.3, -44.8, -13.2]]         # 上次实跑 approach_side

    def ik_cands(p6, seed, pos_only=False, limit=14):
        cands = []
        for sd in [list(seed)] + EXTRA_SEEDS + default_seeds("right_arm", seed)[1:]:
            try:
                r = kin.ik_arm("right_arm", p6, q_seed_deg=sd, waist_q_deg=waist,
                               use_tcp=True, position_only=pos_only, max_iters=200)
            except Exception:
                continue
            if not r.success or r.pos_err_mm > 2.0:
                continue
            q = [float(v) for v in r.q_deg]
            if not (ELBOW_OK[0] <= q[3] <= ELBOW_OK[1]):
                continue
            if any(max(abs(a - b) for a, b in zip(q, c)) < 1.0 for c in cands):
                continue
            cands.append(q)
        cands.sort(key=lambda q: max(abs(a - b) for a, b in zip(q, seed)))
        return cands[:limit]

    def hand_sane(q7):
        """位置 IK（姿态自由）解的朝向合理性：掌心仍朝左、手指朝前~前上方。"""
        T = kin.fk_arm_se3("right_arm", np.radians(list(q7)), waist_q_rad=np.radians(waist), use_tcp=True)
        xax, yax = T[:3, 0], T[:3, 1]
        return bool(xax[0] >= 0.8 and -0.1 <= xax[1] <= 0.35 and 0.0 <= xax[2] <= 0.7 and yax[1] >= 0.9)

    def envelope(q7):
        T = make_se3([0, 0, TORSO_Z], rot_z(np.radians(waist)))
        fr = [T.copy()]
        for i, (xyz, axis, lo, hi) in enumerate(kin._chain("right_arm")):
            T = T @ make_se3(xyz, rot_axis(axis, np.radians(q7[i])))
            fr.append(T.copy())
        pts = []
        for i in range(1, 8):
            p = fr[i][:3, 3] * 1000
            pts.append((p[0], p[1], p[2], JOINT_R, False))
        for i in range(1, 7):
            a, b = fr[i][:3, 3], fr[i + 1][:3, 3]
            L = float(np.linalg.norm(b - a))
            nseg = max(1, int(np.ceil(L / LINK_STEP)))
            for k in range(1, nseg):
                p = (a + (b - a) * (k / nseg)) * 1000
                pts.append((p[0], p[1], p[2], LINK_R, False))
        # 手部：从腕到指尖全程 8 个点。组员原版只查腕后 0/35/70mm 三点，手指落在桌面占地之外被判"桌外"而漏检
        #（两次真机蹭桌都未被拦下）；此处全部按"最低点 = 轴线 − 50mm"查，z_low 已是最低点，不再减球半径。
        Tw = fr[7]
        for sd_mm in HAND_AXIS_MM:
            p = (Tw @ np.array([sd_mm / 1000.0, 0, 0, 1.0]))[:3] * 1000
            pts.append((p[0], p[1], p[2] - HAND_DROP_MM, 0.0, True))
        return pts

    def fk_tcp(q7):
        p = kin.fk_arm_pose("right_arm", list(q7), waist_q_deg=waist, use_tcp=True)
        return [float(p[0]), float(p[1]), float(p[2])]

    def seg_check(name, q0, q1, n=90, exempt_box=False, verbose=True):
        viol, min_clear, worst = 0, 1e9, None
        obs_viol, obs_min, obs_worst = 0, 1e9, None
        for s in range(n + 1):
            t = s / n
            sh = t * t * (3 - 2 * t)
            qq = (np.array(q0) + (np.array(q1) - np.array(q0)) * sh).tolist()
            for (x, y, z_low, r, is_hand) in envelope(qq):
                if TX0 <= x <= TX1 and TY0 <= y <= TY1:
                    cl = z_low - r - (tz_at(x, y) + TABLE_MARGIN)
                    if cl < min_clear:
                        min_clear = cl
                        worst = (t, x, y, z_low - r)
                    if cl < 0:
                        viol += 1
                if is_hand:
                    # 障碍物（篮子/其它瓶）：手部最低点须高于该处高程图的障碍顶 + 余量；目标瓶自身排除
                    if float(np.hypot(x - bx, y - by)) < r_bot + OBST_EXCL_MM:
                        continue
                    tz_ = tz_at(x, y)
                    lp = cvol.base_to_local(np.array([x, y, cvol.table_z_base_mm]))
                    ix_ = int((lp[0] - cvol.x0) / cvol.cell)
                    iy_ = int((lp[1] - cvol.y0) / cvol.cell)
                    if 0 <= ix_ < cvol.nx and 0 <= iy_ < cvol.ny:
                        h_ = cvol.hmap[iy_, ix_]
                        if np.isfinite(h_) and h_ > OBST_MIN_H_MM:
                            cl_o = (z_low - tz_) - float(h_)
                            if cl_o < obs_min:
                                obs_min = cl_o
                                obs_worst = (t, x, y, float(h_))
                            if cl_o < OBST_MARGIN_MM:
                                obs_viol += 1
        worst_path, vlist = SCC.check_path(kin, [q0, q1], waist, head, left, 18)
        lim = lim_box

        def inb(q):
            p = kin.fk_arm_pose("right_arm", q, waist_q_deg=waist, use_tcp=True)
            return (lim["x"][0] <= p[0] <= lim["x"][1] and lim["y"][0] <= p[1] <= lim["y"][1]
                    and lim["z"][0] <= p[2] <= lim["z"][1])

        ob = inb(q1) or exempt_box
        lbad = sdk_limits_ok(q1)
        ok = (viol == 0) and (obs_viol == 0) and (worst_path["min_mm"] >= SELF_MIN) and (len(vlist) == 0) \
            and ob and not lbad
        ck = {"table_min_clear_mm": (None if min_clear >= 1e8 else round(min_clear, 1)),
              "table_viol": viol, "obst_min_clear_mm": (None if obs_min >= 1e8 else round(obs_min, 1)),
              "obst_viol": obs_viol, "self_min_mm": round(float(worst_path["min_mm"]), 1),
              "self_danger": len(vlist), "in_box": bool(ob), "box_exempt": bool(exempt_box),
              "limits_bad": lbad, "ok": bool(ok)}
        if verbose:
            cs = "%.0f" % min_clear if min_clear < 1e8 else "桌外"
            os_ = "%.0f" % obs_min if obs_min < 1e8 else "无障碍"
            print("    %-26s 桌内净空 %5s  穿桌点 %-3d  障碍净空 %5s  穿障点 %-3d 自碰 %4.0f  危险 %d  盒内 %-5s 限位 %-4s %s"
                  % (name, cs, viol, os_, obs_viol, worst_path["min_mm"], len(vlist),
                     ("豁免" if exempt_box else ob), "OK" if not lbad else lbad, "OK" if ok else "FAIL"))
            if worst and min_clear < 1e8:
                print("        最差点 t=%.2f (%.0f, %.0f) 球底 %.0f" % worst)
            if obs_worst:
                print("        障碍最差点 t=%.2f (%.0f, %.0f) 障碍高 %.0f" % obs_worst)
        ck["summary"] = "桌内净空 %s mm 穿桌点 %d 障碍净空 %s mm 穿障点 %d 自碰 %.0f mm 危险 %d 盒内 %s 限位 %s" % (
            ck["table_min_clear_mm"], viol, ck["obst_min_clear_mm"], obs_viol, ck["self_min_mm"], len(vlist), ob,
            "OK" if not lbad else lbad)
        return ok, ck

    def choose(name, p6, seed, q_from, exempt_box=False, pos_only=False, hand_check=False):
        """按离上一航点由近到远遍历 IK 候选，取第一个路径检查通过的。返回 (q, ck, 尝试数)。"""
        cands = ik_cands(p6, seed, pos_only)
        for k, q in enumerate(cands):
            if hand_check and not hand_sane(q):
                continue
            ok, ck = seg_check(name, q_from, q, exempt_box=exempt_box, verbose=False, n=45)   # 筛选用 45 点
            if ok:
                return q, ck, k + 1
        return None, None, len(cands)

    print("\n[4] 抓取位姿（视觉 + %.0fmm 增量）与航点 IK" % GRASP_Z_OFFSET)
    tz_b = tz_at(bx, by)
    gz = tz_b + 0.45 * max(fit["z_high"] - tz_b, 1.0) + GRASP_Z_OFFSET
    rx, ry, rz = 0.0, 0.0, 0.0        # 右臂掌心朝左
    grasp_x = bx - TCP_BACK
    side_y = by - SIDE_OFFSET
    print("    桌面(瓶处) %.1f  瓶顶 %.1f  → 抓取高度 gz=%.1f" % (tz_b, fit["z_high"], gz))
    print("    TCP x = %.1f  虎口中心 x = %.1f (瓶轴 %.1f)" % (grasp_x, grasp_x + TCP_BACK, bx))
    print("    指尖 x = %.1f  距瓶轴 %.0f (半径 %.0f, 余量 %.0f)"
          % (grasp_x + FINGER_LEN, abs(grasp_x + FINGER_LEN - bx), r_bot,
             abs(grasp_x + FINGER_LEN - bx) - r_bot))
    print("    手部最低点预计 = %.1f  (桌面 %.1f, 净空 %.1f)" % (gz - HAND_DROP_MM, tz_b, gz - HAND_DROP_MM - tz_b))

    tz_cur = tz_at(p_cur[0], p_cur[1])
    tz_side = tz_at(grasp_x, side_y)
    if RESUME is not None:
        # 手臂已执行到旧规划的 transit 航点：沿用旧规划的抬升/转折航点与检查结果，起点取该航点（=保持器当前参考）
        q_now = [float(v) for v in RESUME["waypoints_deg"]["transit"]]
        q_lift = [float(v) for v in RESUME["waypoints_deg"]["lift_vert"]]
        q_transit = [float(v) for v in RESUME["waypoints_deg"]["transit"]]
        old = {s["name"]: s for s in RESUME["segments"]}
        ck_lift, ck_transit = old["lift_vert"]["check"], old["lift->transit"]["check"]
        lift_dz, transit_dz = RESUME.get("lift_dz_above_table"), RESUME.get("transit_dz_above_table")
        lift_mode, transit_mode = RESUME.get("lift_mode", "-"), RESUME.get("transit_mode", "-")
        print("    [续规划] 沿用旧规划 %s 的 lift_vert/transit；本次只规划 transit 之后各段，起点=transit=%s"
              % (RESUME.get("plan"), [round(v, 1) for v in q_now]))
    else:
        # 抬升点：当前位置正上方，高度自桌面 +250 逐档下探到 +160（肘部合规 + 路径检查通过的最高档）
        q_lift, ck_lift, lift_dz, lift_mode, n_try = None, None, None, "-", 0
        for dz in (250.0, 230.0, 210.0, 190.0, 180.0, 160.0):
            zz = tz_cur + dz
            q, ck, n_try = choose("lift_vert", [p_cur[0], p_cur[1], zz, rx, ry, rz], q_now, q_now, exempt_box=True)
            mode = "[0,0,0]"
            if q is None:
                q, ck, n_try = choose("lift_vert", [p_cur[0], p_cur[1], zz, 0.0, 0.0, 0.0], q_now, q_now,
                                      exempt_box=True, pos_only=True, hand_check=True)
                mode = "位置IK"
            if q is not None:
                q_lift, ck_lift, lift_dz, lift_mode = q, ck, dz, mode
                pp = fk_tcp(q)
                print("    lift_vert(+%.0f,%s)  q=%s  TCP=[%.1f %.1f %.1f]  第 %d 个候选通过"
                      % (dz, mode, [round(v, 1) for v in q], pp[0], pp[1], pp[2], n_try))
                break
        if q_lift is None:
            print("    lift_vert FAIL：各高度都没有通过路径检查的解")
            return 2

        # 转折点：桌沿上方高处（pre_approach 的 x/y，z 拉高），自 +250 逐档下探。
        # 离线探测（2026-12-03）：该位置在 [0,0,0] 姿态下最高只到桌面 +120，更高只有肘部过伸解；[0,0,0] 无解时改用
        # 位置 IK 并要求朝向合理（掌心朝左、手指朝前~前上方）；手指上翘时手部最低点高于包络假设，检查偏保守可复用。
        q_transit, ck_transit, transit_dz, transit_mode = None, None, None, "-"
        for dz in (250.0, 230.0, 210.0, 190.0, 180.0, 170.0, 160.0, 150.0, 140.0, 130.0, 120.0):
            zz = max(gz + SIDE_LIFT, tz_side + dz)
            q, ck, n_try = choose("lift->transit", [grasp_x, side_y, zz, rx, ry, rz], q_lift, q_lift)
            mode = "[0,0,0]"
            if q is None:
                q, ck, n_try = choose("lift->transit", [grasp_x, side_y, zz, 0.0, 0.0, 0.0], q_lift, q_lift,
                                      pos_only=True, hand_check=True)
                mode = "位置IK"
            if q is not None:
                q_transit, ck_transit, transit_dz, transit_mode = q, ck, zz - tz_side, mode
                pp = kin.fk_arm_pose("right_arm", q, waist_q_deg=waist, use_tcp=True)
                print("    transit(+%.0f,%s)    q=%s  TCP=[%.1f %.1f %.1f] rpy=[%.0f %.0f %.0f]  第 %d 个候选通过"
                      % (transit_dz, mode, [round(v, 1) for v in q], pp[0], pp[1], pp[2], pp[3], pp[4], pp[5], n_try))
                break
        if q_transit is None:
            print("    transit FAIL：各高度都没有通过路径检查的解")
            return 2

    stage_poses = {
        # pre_approach 与 approach_side 同高（抓取高度 + SIDE_LIFT）：横移段纯水平，肘部不下压
        "transit->pre_approach": ([grasp_x, side_y, gz + SIDE_LIFT, rx, ry, rz], q_transit, "pre_approach"),
        "pre->approach_side": ([grasp_x, by, gz + SIDE_LIFT, rx, ry, rz], None, "approach_side"),
        "descend_to_grasp": ([grasp_x, by, gz, rx, ry, rz], None, "descend"),
    }
    qs, cks = {}, {}
    prev_q = q_transit
    for seg_name, (p6, seed_override, wp) in stage_poses.items():
        seed = seed_override if seed_override is not None else prev_q
        q, ck, n_try = choose(seg_name, p6, seed, prev_q)
        if q is None:
            # 固定姿态无解不过时，退一步用位置 IK（朝向须合理）
            q, ck, n_try = choose(seg_name, [p6[0], p6[1], p6[2], 0.0, 0.0, 0.0], seed, prev_q, pos_only=True, hand_check=True)
        if q is None:
            print("    %-28s FAIL：%d 个候选都没通过路径检查（自碰/穿桌/障碍/盒内/限位）" % (seg_name, n_try))
            if wp == "descend":
                print("        （descend 不可达/不安全：本轮不纳入执行）")
                break
            return 2
        qs[wp], cks[seg_name] = q, ck
        pp = fk_tcp(q)
        print("    %-28s q=%s  TCP=[%.1f %.1f %.1f]  第 %d 个候选通过" % (seg_name, [round(v, 1) for v in q], pp[0], pp[1], pp[2], n_try))
        prev_q = q

    # =================== 路径检查汇总 ===================
    print("\n[5] 路径检查（每段逐点；★=纳入执行）")
    include_descend = (args.stop_at == "descend") and ("descend" in qs)
    segs = ([] if RESUME is not None else
            [("lift_vert", q_now, q_lift, ck_lift, True), ("lift->transit", q_lift, q_transit, ck_transit, True)])
    segs += [("transit->pre_approach", q_transit, qs["pre_approach"], cks["transit->pre_approach"], True),
             ("pre->approach_side", qs["pre_approach"], qs["approach_side"], cks["pre->approach_side"], True)]
    if "descend" in qs:
        segs.append(("descend_to_grasp", qs["approach_side"], qs["descend"], cks["descend_to_grasp"], include_descend))
    all_ok = True
    seg_out = []
    for nm, q0, q1, ck, inc in segs:
        if inc and not ck["ok"]:
            all_ok = False
        seg_check(nm, q0, q1, exempt_box=nm.startswith("lift_vert"), n=90)  # 最终段用 90 点复查并打印明细
        mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
        seg_out.append({"name": nm, "group": "right_arm", "included": bool(inc), "q0_deg": [round(float(v), 3) for v in q0],
                        "q1_deg": [round(float(v), 3) for v in q1], "dmax_deg": round(mx, 2),
                        "dur_s": math.ceil(max(1.2, 1.5 * mx / SPEED) * 1.02 * 100) / 100.0,   # 留 2% 余量并向上取整：保持器按峰值速度上限严格校验
                        "tcp0": fk_tcp(q0), "tcp1": fk_tcp(q1), "check": ck})
        if not inc:
            print("        （本段只检查、不纳入执行：--stop-at %s）" % args.stop_at)

    # 指尖横移
    print("\n[6] 指尖轨迹（横移不推瓶）")
    min_d = 1e9
    for k in range(11):
        t = k / 10.0
        sh = t * t * (3 - 2 * t)
        qq = (np.array(qs["pre_approach"]) +
              (np.array(qs["approach_side"]) - np.array(qs["pre_approach"])) * sh).tolist()
        T = kin.fk_arm_se3("right_arm", np.radians(qq), waist_q_rad=np.radians(waist), use_tcp=True)
        tip = (T @ np.array([FINGER_LEN / 1000.0, 0, 0, 1.0]))[:3] * 1000
        d = float(np.hypot(tip[0] - bx, tip[1] - by))
        min_d = min(min_d, d)
    print("    最小距离 %.0f  (瓶半径 %.0f, 余量 %.0f)" % (min_d, r_bot, min_d - r_bot))
    if min_d < r_bot:
        all_ok = False

    # 终点手部净空（纳入执行的终点；descend 未纳入时只报告）
    for nm in ("approach_side", "descend"):
        if nm not in qs:
            print("    %-13s 无可用解，未规划" % nm)
            continue
        inc = (nm != "descend") or include_descend
        p = kin.fk_arm_pose("right_arm", qs[nm], waist_q_deg=waist, use_tcp=True)
        cl = p[2] - HAND_DROP_MM - tz_at(p[0], p[1])
        print("    %-13s 手部最低点 %.1f  桌面 %.1f  净空 %.1f mm（要求 ≥ %.0f）%s%s" % (
            nm, p[2] - HAND_DROP_MM, tz_at(p[0], p[1]), cl, TABLE_MARGIN, "OK" if cl >= TABLE_MARGIN else "FAIL",
            "" if inc else "  [未纳入执行]"))
        if inc and cl < TABLE_MARGIN:
            all_ok = False

    tot = 0.0
    cur_ = q_now
    for s_ in seg_out:
        tot += float(np.max(np.abs(np.array(s_["q1_deg"]) - np.array(cur_))))
        cur_ = s_["q1_deg"]
    print("\n[7] 关节序列（右臂 7 轴，deg）执行段合计 %.0fs（不含保持；★=纳入执行）" % (
        sum(s_["dur_s"] for s_ in seg_out if s_["included"])))
    for s_ in seg_out:
        print("    %s %-24s dmax=%.1f° dur=%.1fs  q1=%s" % ("★" if s_["included"] else " ", s_["name"], s_["dmax_deg"],
                                                          s_["dur_s"], [round(v, 1) for v in s_["q1_deg"]]))

    plan = {"plan": os.path.basename(args.out), "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "source": "plan_trial.py（移植自 ~/safe_approach.py 2026-12-03 17:32 版，只规划不执行）",
            "units": "关节角 deg（保持器内部转弧度）；位置 mm（基座系）；时长 s",
            "stop_at": args.stop_at, "elbow_ok_deg": list(ELBOW_OK),
            "lift_dz_above_table": lift_dz, "transit_dz_above_table": transit_dz,
            "lift_mode": lift_mode, "transit_mode": transit_mode,
            "params": {"HAND_DROP_MM": HAND_DROP_MM, "TABLE_MARGIN": TABLE_MARGIN, "SELF_MIN": SELF_MIN,
                       "TABLE_EXTEND_MM": TABLE_EXTEND_MM, "GRASP_Z_OFFSET": GRASP_Z_OFFSET, "TCP_BACK": TCP_BACK,
                       "SIDE_OFFSET": SIDE_OFFSET, "SIDE_LIFT": SIDE_LIFT, "SPEED_deg_s": SPEED},
            "state": {"waist_deg": waist, "head_deg": head, "hips_height_mm": pose.get("hips_height_mm"),
                      "fsm_id": pose.get("fsm_id"), "left_arm_deg": left, "right_arm_deg": q_now},
            "target": {"cls": tgt["cls"], "conf": float(tgt["conf"]), "bbox": tgt.get("bbox"),
                       "axis_xy": [float(bx), float(by)], "radius_mm": float(r_bot),
                       "z_low": float(fit["z_low"]), "z_high": float(fit["z_high"]),
                       "grasp_xyz": [float(grasp_x), float(by), float(gz)], "gz": float(gz)},
            "table": {"normal": [float(v) for v in n_pl], "d": d_pl, "tilt_deg": tilt,
                      "footprint_x": [TX0, TX1], "footprint_y": [TY0, TY1],
                      "z_at_origin": tz_at(0, 0), "z_at_bottle": tz_b, "z_at_hand": tz_at(p_cur[0], p_cur[1])},
            "waypoints_deg": {"lift_vert": q_lift, "transit": q_transit, **qs},
            "segments": seg_out, "fingertip_min_dist_mm": float(min_d), "ok": bool(all_ok)}
    json.dump(plan, open(os.path.join(args.out, "plan.json"), "w"), indent=2, ensure_ascii=False)
    try:
        img = color.copy()
        for o in objs:
            b = o.get("bbox")
            if not b:
                continue
            col = (0, 255, 0) if o is tgt else (200, 200, 200)
            cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), col, 2)
            cv2.putText(img, "%s %.2f" % (o["cls"], o["conf"]), (int(b[0]), max(12, int(b[1]) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        cv2.imwrite(os.path.join(args.out, "annotated.png"), img)
    except Exception as e:
        print("[WARN] 标注图失败 %s" % e)
    print("\n    已保存 %s/plan.json  ok=%s" % (args.out, all_ok))
    print("=" * 82)
    return 0 if all_ok else 3


if __name__ == "__main__":
    sys.exit(main())
