# -*- coding: utf-8 -*-
"""左臂镜像层自检（纯逻辑，只读；不连机器人、不接 DDS）。

1) 镜像公式：S 对合、rpy 映射 (rx,ry,rz)→(−rx,ry,−rz)、hand_frame_grasp 的 Y 号；
2) 运动学（环境里有 atom_sorting 时）：FK 镜像恒等式 FK(left,S∘q,−w) = M·FK(right,q,w)·M，
   IK 镜像往返（由右臂位姿镜像出的左臂位姿，左臂 IK 解的真实位姿误差）；
3) 给 --plan task_plan.json 时：计划必须 arm=left、全部段 group=left_arm、
   每个段的目标关节在左臂标称限位内（回位点允许被夹）、tcp0/tcp1 与左臂 FK 一致、
   waypoint_tcp 与对应关节解 FK 一致。

用法：
  python -I -X utf8 test_left_arm_pure.py [--plan <task_plan.json>]
退出码 0 = 全过。
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))


def _pick(env, *cands):
    v = os.environ.get(env)
    if v:
        return v
    for c in cands:
        if os.path.isdir(c):
            return c
    return cands[0]


HOLDER = _pick("HOLDER_DIR", os.path.join(WS, "work", "ctrl_1920"), os.path.expanduser("~/atom_ctrl"))
sys.path.insert(0, HOLDER)                                        # hold_cmd → ctrl_hold（task_run 的依赖）
ATOM_ROOT = _pick("ATOM_ROOT", os.path.join(WS, "atom_sorting"), os.path.expanduser("~/atom_sorting"))
SDK_CFG = _pick("ATOM_SDK_CFG", os.path.join(WS, "work", "grasp_integration", "offline_env", "ref"),
                os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config"))
S_MIRROR = np.array([1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
M_MIRROR = np.diag([1.0, -1.0, 1.0])

_fail = []
_nchk = [0]


def chk(name, ok, detail=""):
    _nchk[0] += 1
    print("  %s %-46s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok:
        _fail.append(name)


def rpy2R(rx, ry, rz):
    rx, ry, rz = [math.radians(v) for v in (rx, ry, rz)]
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    Rz = np.array([[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def R2rpy(R):
    sy = -float(np.clip(R[2, 0], -1.0, 1.0))
    ry = math.asin(sy)
    cy = math.cos(ry)
    if abs(cy) > 1e-9:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        rz = 0.0
    return np.degrees([rx, ry, rz])


def mpose_mirror(p6):
    return [float(p6[0]), -float(p6[1]), float(p6[2]), -float(p6[3]), float(p6[4]), -float(p6[5])]


def main():
    plan_path = None
    argv = sys.argv[1:]
    i = 0
    while i < len(argv):
        if argv[i] == "--plan" and i + 1 < len(argv):
            plan_path = argv[i + 1]
            i += 2
        else:
            i += 1

    print("== 1. 镜像公式 ==")
    chk("S 是对合（S∘S=I）", np.allclose(S_MIRROR * S_MIRROR, 1.0))
    rng = np.random.default_rng(3)
    worst_rpy = 0.0
    for _ in range(8):
        rpy = rng.uniform([-40, -40, -60], [40, 40, 60])
        R2 = M_MIRROR @ rpy2R(*rpy) @ M_MIRROR
        rpy_m = R2rpy(R2)
        worst_rpy = max(worst_rpy, float(np.max(np.abs(rpy_m - np.array([-rpy[0], rpy[1], -rpy[2]])))))
    chk("rpy 镜像 (rx,ry,rz)→(−rx,ry,−rz)", worst_rpy < 1e-6, "最大差 %.2e°" % worst_rpy)

    sys.path.insert(0, HERE)
    from task_run import hand_frame_grasp
    worst_hf = 0.0
    for _ in range(8):
        bx, by, wx, wy, psi = rng.uniform([200, -300, 100, -400, -20], [600, 300, 400, 400, 20])
        x1, y1 = hand_frame_grasp(bx, by, wx, wy, psi)
        x2, y2 = hand_frame_grasp(bx, -by, wx, -wy, -psi)      # 镜像世界里的同一套几何
        worst_hf = max(worst_hf, abs(x2 - x1), abs(y2 + y1))
    chk("hand_frame_grasp：镜像只反 Y_w", worst_hf < 1e-9, "最大差 %.2e mm" % worst_hf)

    print("== 2. 运动学镜像（需要 atom_sorting）==")
    kin = None
    if os.path.isdir(os.path.join(ATOM_ROOT, "atom_skill")):
        try:
            sys.path.insert(0, ATOM_ROOT)
            sys.path.insert(0, os.path.join(ATOM_ROOT, "atom_skill"))
            import yaml
            from atom_skill.kinematics import (AtomKinematics, pose6d_mm_deg_to_se3,
                                               se3_to_pose6d_mm_deg)
            cfg = yaml.safe_load(open(os.path.join(ATOM_ROOT, "config", "robot_config.yaml"), encoding="utf-8"))
            kin = AtomKinematics.from_config(cfg)
        except Exception as ex:
            print("  [SKIP] 运动学加载失败：%s: %s" % (type(ex).__name__, ex))
    else:
        print("  [SKIP] 没有 %s（设 ATOM_ROOT 指到 atom_sorting）" % ATOM_ROOT)

    if kin is not None:
        worst_fk = 0.0
        for _ in range(5):
            q = rng.uniform(-35, 35, 7)
            w = rng.uniform(-25, 25)
            Tr = kin.fk_arm_se3("right_arm", np.radians(q), waist_q_rad=math.radians(w), use_tcp=True)
            Tl = kin.fk_arm_se3("left_arm", np.radians(S_MIRROR * q), waist_q_rad=math.radians(-w), use_tcp=True)
            T_expect = np.eye(4)
            T_expect[:3, :3] = M_MIRROR @ Tr[:3, :3] @ M_MIRROR
            T_expect[:3, 3] = M_MIRROR @ Tr[:3, 3]
            worst_fk = max(worst_fk, float(np.linalg.norm(Tl[:3, 3] - T_expect[:3, 3])) * 1000.0,
                           float(np.linalg.norm(Tl[:3, :3] - T_expect[:3, :3])))
        chk("FK(left,S∘q,−w) = M·FK(right,q,w)·M", worst_fk < 1e-6, "最大差 %.2e（mm/矩阵元）" % worst_fk)

        worst_ik = 0.0
        ok_ik = True
        for _ in range(3):
            q = rng.uniform([-20, -10, -20, 20, -20, -20, -20], [20, 10, 20, 60, 20, 20, 20])
            w = float(rng.uniform(-10, 10))
            Tr = kin.fk_arm_se3("right_arm", np.radians(q), waist_q_rad=math.radians(w), use_tcp=True)
            Tm = np.eye(4)
            Tm[:3, :3] = M_MIRROR @ Tr[:3, :3] @ M_MIRROR
            Tm[:3, 3] = M_MIRROR @ Tr[:3, 3]
            p6 = se3_to_pose6d_mm_deg(Tm)
            r = kin.ik_arm("left_arm", p6, q_seed_deg=[float(v) for v in S_MIRROR * q],
                           waist_q_deg=-w, use_tcp=True, max_iters=300)
            if not getattr(r, "success", False):
                ok_ik = False
                continue
            Tl = kin.fk_arm_se3("left_arm", np.radians(r.q_deg), waist_q_rad=math.radians(-w), use_tcp=True)
            worst_ik = max(worst_ik, float(np.linalg.norm(Tl[:3, 3] - Tm[:3, 3])) * 1000.0,
                           math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Tl[:3, :3].T @ Tm[:3, :3]) - 1) / 2)))) * 20.0)
        chk("IK 镜像往返（左臂解回镜像位姿）", ok_ik and worst_ik < 3.0, "最大差 %.2f（mm 或 20×deg）" % worst_ik)

    if plan_path:
        print("== 3. 计划文件（%s）==" % os.path.basename(plan_path))
        P = json.load(open(plan_path, encoding="utf-8"))
        chk("计划 arm=left", P.get("arm") == "left", "arm=%r" % P.get("arm"))
        segs = P.get("segments") or []
        chk("全部段 group=left_arm", all(s.get("group") == "left_arm" for s in segs), "%d 段" % len(segs))
        # 左臂标称限位（jointLimit.json 下标 13..19，与 ctrl_hold.load_limits 的 12+j 一致）
        lim_path = os.path.join(SDK_CFG, "jointLimit.json")
        if os.path.exists(lim_path):
            raw = json.load(open(lim_path))
            pairs = [(math.degrees(float(raw[13 + k]["min_angle"])), math.degrees(float(raw[13 + k]["max_angle"])))
                     for k in range(7)]
            worst_out, worst_which = 0.0, ""
            for s in segs:
                for tag in ("q1_deg",):
                    for k, v in enumerate(s[tag]):
                        lo, hi = pairs[k]
                        over = max(lo - v, v - hi)
                        if over > worst_out:
                            worst_out, worst_which = over, "%s[%d]=%.1f°∉[%.0f,%.0f]" % (s["name"], k + 1, v, lo, hi)
            chk("每个段的目标都在左臂限位内", worst_out <= 0.0, worst_which or "全部在限位内")
            # ---- 2026-12-05 新增：偏置分臂语义 / 准备位停位 / 无零长段 ----
            g = P.get("geometry") or {}
            off = g.get("grasp_offset") or [0.0, 0.0, 0.0]
            offp = g.get("grasp_offset_plan") or [0.0, 0.0, 0.0]
            if P.get("arm") == "left":
                chk("左臂偏置：真实世界值 → 规划帧 dy 取反",
                    abs(offp[0] - off[0]) < 1e-9 and abs(offp[1] + off[1]) < 1e-9 and abs(offp[2] - off[2]) < 1e-9,
                    "真实 %s → 规划 %s" % ([round(v, 1) for v in off], [round(v, 1) for v in offp]))
            elif any(abs(v) > 1e-9 for v in off):
                chk("右臂偏置：真实世界值原样应用", all(abs(a - b) < 1e-9 for a, b in zip(off, offp)),
                    "%s → %s" % ([round(v, 1) for v in off], [round(v, 1) for v in offp]))
            wps_ = P.get("waypoints_deg") or {}
            if wps_.get("park_mode") == "ready":
                phr = [p for p in (P.get("phases") or []) if p.get("segments")]
                last = phr[-1]["segments"][-1] if phr else None
                last_seg = next((s for s in segs if s["name"] == last), None)
                pq = wps_.get("park_q") or []
                chk("准备位停位：最后一段终点 = park_q",
                    last_seg is not None and len(pq) == 7 and
                    max(abs(a - float(b)) for a, b in zip(last_seg["q1_deg"], pq)) < 0.01,
                    "末段 %s" % last)
            if g.get("high_start"):
                chk("高位起步：计划里没有 lift_vert 段",
                    not any(s["name"].startswith("lift_vert") for s in segs))
            chk("没有零行程段（保持器会拒收）", all(float(s.get("dmax_deg") or 0) >= 0.05 for s in segs))
            # 首段起点允许小幅越界（实机软限位≠标称），但不应超过 10°
            s0 = (P.get("phases") or [{}])[0]
            first = next((s for s in segs if s["name"] in (s0.get("segments") or [])), segs[0] if segs else None)
            if first:
                over0 = max(max(pairs[k][0] - v, v - pairs[k][1]) for k, v in enumerate(first["q0_deg"]))
                chk("首段起点越界 ≤10°（实机—标称不一致）", over0 <= 10.0, "%.1f°" % max(0.0, over0))
        if kin is not None:
            st = P.get("state") or {}
            waist = float(st.get("waist_deg", 0.0))
            wp = P.get("waypoint_tcp") or {}
            name2q = {}

            def seg_q(prefix):
                hits = [s for s in segs if s["name"].startswith(prefix)]
                return hits[-1]["q1_deg"] if hits else None
            name2q["pre_approach"] = (seg_q("transit->pre_approach") or seg_q("pre_hover_low->pre_approach"))
            name2q["grasp"] = seg_q("pre->grasp")
            wps = P.get("waypoints_deg") or {}
            for k in ("lift_short", "rise", "transit_high", "hover"):
                if isinstance(wps.get(k), list) and len(wps[k]) == 7:
                    name2q[k] = wps[k]
            worst_wp, worst_k = 0.0, ""
            for k, q in name2q.items():
                if k not in wp or q is None:
                    continue
                T = kin.fk_arm_se3("left_arm", np.radians(q), waist_q_rad=math.radians(waist), use_tcp=True)
                p = se3_to_pose6d_mm_deg(T)
                e = float(np.max(np.abs(np.array(p) - np.array(wp[k]))))
                if e > worst_wp:
                    worst_wp, worst_k = e, k
            chk("waypoint_tcp 与左臂 FK 一致", worst_wp < 0.2, "最大差 %.3f（%s；mm/deg）" % (worst_wp, worst_k))
            worst_tcp, worst_seg = 0.0, ""
            for s in segs:
                for tag, q in (("tcp0", s["q0_deg"]), ("tcp1", s["q1_deg"])):
                    T = kin.fk_arm_se3("left_arm", np.radians(q), waist_q_rad=math.radians(waist), use_tcp=True)
                    p = se3_to_pose6d_mm_deg(T)[:3]
                    e = float(np.max(np.abs(p - np.array(s[tag]))))
                    if e > worst_tcp:
                        worst_tcp, worst_seg = e, "%s.%s" % (s["name"], tag)
            chk("段 tcp0/tcp1 与左臂 FK 一致", worst_tcp < 0.2, "最大差 %.3f mm（%s）" % (worst_tcp, worst_seg))

    print("\n合计 %d 项，失败 %d" % (_nchk[0], len(_fail)))
    if _fail:
        for n in _fail:
            print("  失败：%s" % n)
    return 1 if _fail else 0


if __name__ == "__main__":
    sys.exit(main())
