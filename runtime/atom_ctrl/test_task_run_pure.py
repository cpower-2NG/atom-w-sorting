# -*- coding: utf-8 -*-
"""task_run.py 离线自检（不碰 DDS / PC2 / 机器人；只用本地与 PC2 同版的 atom_sorting 运动学）。

覆盖：关卡纯函数、计划链检查（含跨手部相位必须连续）、运行时生成段能被 ctrl_hold.validate_move 接受、
      FK 与 2026-12-03 真机实跑记录吻合、IK 往返、重力下垂校正的收敛性、校正后重解与重排计划链。
运行：python -I -X utf8 test_task_run_pure.py
"""
import argparse
import importlib.util
import json
import math
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))


def _pick(env, *cands):
    """路径可移植：优先环境变量，其次按候选目录找（本机 workspace / PC2 ~/atom_ctrl、~/atom_sorting）。"""
    v = os.environ.get(env)
    if v:
        return v
    for c in cands:
        if os.path.isdir(c):
            return c
    return cands[0]


HOLDER = _pick("HOLDER_DIR", os.path.join(WS, "work", "ctrl_1920"), os.path.expanduser("~/atom_ctrl"))
SORTING = _pick("ATOM_ROOT", os.path.join(WS, "atom_sorting"), os.path.expanduser("~/atom_sorting"))
sys.path.insert(0, HOLDER)                                         # hold_cmd → ctrl_hold
spec = importlib.util.spec_from_file_location("task_run", os.path.join(HERE, "task_run.py"))
TR = importlib.util.module_from_spec(spec)
sys.modules["task_run"] = TR
spec.loader.exec_module(TR)
CH = sys.modules["ctrl_hold"]
TR.SORTING = SORTING                                               # 与 PC2 ~/atom_sorting 同版（kinematics md5 1af011da）
D2R = CH.D2R

LIM = [(-3.14, 3.14), (-3.05, 3.05), (-0.44, 3.6), (-3.05, 3.05), (-1.57, 1.48), (-3.05, 3.05), (-1.9, 1.9),
       (-3.05, 3.05), (-1.57, 1.57), (-3.14, 3.14), (-3.05, 3.05), (-0.44, 3.6), (-3.05, 3.05), (-1.57, 1.48),
       (-3.05, 3.05), (-1.9, 1.9), (-0.871, 0.61)]
RL = LIM[8:15]                                                     # 右臂官方限位（弧度），文件下标 20..26
RLD = [(lo / D2R, hi / D2R) for lo, hi in RL]                      # 同一限位（度）
Q17 = [0.4, 0.03, 3.27, -0.24, 80.64, -0.05, 0.34, -0.12, 1.69, -6.38, 0.68, 80.2, -0.24, 0.23, -0.13, 1.27, 21.02]
tmp = tempfile.mkdtemp()
lim_file = os.path.join(tmp, "jointLimit.json")
# 30 项（与官方 jointLimit.json 同布局）：13..19=左臂、20..26=右臂。左/右限位不镜像（左肘 84.8°、右肘 206.3°），
# 2026-12-05 起 task_run 按 --arm 取对应下标，所以测试文件必须两段都填真值。
# LIM 是 17 轴状态序（0=腰, 1..7=左, 8..14=右, 15..16=头），文件序不是这个顺序 → 显式映射。
_file_lim = []
for _i in range(30):
    if 13 <= _i <= 19:
        _file_lim.append(LIM[1 + (_i - 13)])
    elif 20 <= _i <= 26:
        _file_lim.append(LIM[8 + (_i - 20)])
    else:
        _file_lim.append((-3.14, 3.14))
json.dump([{"min_angle": lo, "max_angle": hi} for lo, hi in _file_lim], open(lim_file, "w"))
TR.LIMITS = lim_file

results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print("  %s %s%s" % ("PASS" if cond else "FAIL", name, ("  — " + detail) if detail else ""))


def seg(name, q0, q1, holding=False, ok=True):
    return {"name": name, "group": "right_arm", "q0_deg": [float(v) for v in q0], "q1_deg": [float(v) for v in q1],
            "dur_s": 5.0, "dmax_deg": 1.0, "holding": holding, "check": {"ok": ok}}


def holder_accepts(s):
    cmd = {"id": 1, "cmd": "move", "axes": {"right_arm": s["q1_deg"]}, "expect_now_deg": {"right_arm": s["q0_deg"]},
           "dur_s": s["dur_s"]}
    q_ref = list(Q17[:8]) + s["q0_deg"] + list(Q17[15:])
    p_, why = CH.validate_move(cmd, np.array(q_ref) * D2R, np.array(q_ref) * D2R, LIM, "HOLD", False, False)
    return p_ is not None, why


# ------------------------------------------------------------------ 1. 计划链
print("== 1. 计划链检查 ==")
A, B, C, D, E = [10.0] * 7, [11.0] * 7, [12.0] * 7, [13.0] * 7, [14.0] * 7
segs = [seg("lift", A, B), seg("pre", B, C), seg("insert", C, D), seg("lift_short", D, E, True), seg("back", E, D)]
phases = [{"name": "preshape", "hand": "pinch_ready"}, {"name": "approach", "segments": ["lift", "pre"]},
          {"name": "insert", "segments": ["insert"]}, {"name": "grasp", "hand": "x"},
          {"name": "lift_short", "segments": ["lift_short"]}, {"name": "release", "hand": "y"},
          {"name": "retreat", "segments": ["back"]}]
ok, why = TR.check_plan_chain({"kind": "task", "ok": True, "phases": phases, "segments": segs})
check("完整链通过", ok, why)
bad = json.loads(json.dumps({"kind": "task", "ok": True, "phases": phases, "segments": segs}))
bad["segments"][2]["q0_deg"] = [12.5] * 7            # 手部相位之前断链：必须被拦（草稿旧版在手部相位处把 prev 清空，拦不住）
ok, why = TR.check_plan_chain(bad)
check("跨手部相位断链被拦", not ok, why)
bad = json.loads(json.dumps({"kind": "task", "ok": True, "phases": phases, "segments": segs}))
bad["segments"][2]["q1_deg"] = [73.0] + [12.0] * 6   # 61° 未拆分
ok, why = TR.check_plan_chain(bad)
check("单段 >60° 未拆分被拦", not ok, why)
ok, why = TR.check_plan_chain({"kind": "task", "ok": False, "phases": phases, "segments": segs})
check("ok=false 被拦", not ok, why)
ok, why = TR.check_plan_chain({"kind": "trial", "ok": True, "phases": phases, "segments": segs})
check("非 task 计划被拦", not ok, why)

# ------------------------------------------------------------------ 2. 关卡
print("== 2. 关卡 ==")
S = seg("s", A, B)
st = {"ref_deg": list(Q17[:8]) + B + list(Q17[15:]), "q_now_deg": list(Q17[:8]) + [b + 2.5 for b in B] + list(Q17[15:]),
      "phase": "HOLD", "fsm": 2, "alarms": ["lift"]}
ok, why = TR.gate_segment("DONE", {}, S, st)
check("臂段 DONE + 下垂 2.5° + 仅 lift 告警 → 通过", ok, why)
ok, _ = TR.gate_segment("ABORTED", {"reason": "x"}, S, st)
check("ABORTED 不通过", not ok)
ok, _ = TR.gate_segment("REJECTED", {"reason": "y"}, S, st)
check("REJECTED 不通过", not ok)
ok, _ = TR.gate_segment("TIMEOUT", {"note": "z"}, S, st)
check("TIMEOUT 不通过", not ok)
st2 = dict(st, q_now_deg=list(Q17[:8]) + [b + 7.5 for b in B] + list(Q17[15:]))
ok, why = TR.gate_segment("DONE", {}, S, st2)
check("实测偏差 7.5° 不通过（判据 7°，保持器中止线 8°）", not ok, why)
st_sag = dict(st, q_now_deg=list(Q17[:8]) + [b + 5.5 for b in B] + list(Q17[15:]))
ok, why = TR.gate_segment("DONE", {}, S, st_sag)
check("实测偏差 5.5°（伸展位正常下垂）通过", ok, why)
ok, why = TR.gate_segment("DONE", {}, S, dict(st, phase="ABORT"))
check("保持器非 HOLD 不通过", not ok)
ok, why = TR.gate_segment("DONE", {}, S, dict(st, fsm=1))
check("FSM≠2 不通过", not ok, why)
ok, why = TR.gate_segment("DONE", {}, S, dict(st, alarms=["lift", "up_en"]))
check("lift 以外告警不通过", not ok, why)
ok, why = TR.gate_preshape(np.array(TR.PINCH_READY) + np.array([3, -4, 0, 2, 1, -2]), TR.PINCH_READY)
check("预置到位判据通过", ok, why)
ok, why = TR.gate_preshape([176.0, 172.0, 169.0, 169.0, 53.6, 164.0], TR.PINCH_READY)
check("全开状态冒充预置被拦", not ok, why[:40])
ok, why = TR.gate_grasp({"ok": True, "trapped": True, "finger_contact": [True, True, False, False], "thumb_contact": True},
                        {"require_trapped": True, "min_finger_contact": 2})
check("夹住：2 指接触 + trapped → 通过", ok, why)
ok, why = TR.gate_grasp({"ok": True, "trapped": True, "finger_contact": [True, False, False, False], "thumb_contact": False},
                        {"require_trapped": True, "min_finger_contact": 2})
check("只有 1 指接触不通过", not ok, why)
ok, why = TR.gate_grasp({"ok": True, "trapped": False, "finger_contact": [False] * 4}, {"require_trapped": True})
check("全合到位（没夹到）不通过", not ok, why)
ok, why = TR.gate_grasp({"ok": False}, {})
check("序列中止不通过", not ok, why)
ok, why = TR.gate_holding([118.0, 104.0, 75.0, 75.0, 38.0, 90.0], 75.0, [0, 1])
check("短抬后接触手指仍被挡 → 仍夹着", ok, why)
ok, why = TR.gate_holding([118.0, 76.0, 75.0, 75.0, 38.0, 90.0], 75.0, [0, 1])
check("接触手指合到 76°（瓶滑出）被拦", not ok, why)
ok, why = TR.gate_holding([118.0, 104.0, 75.0, 75.0, 38.0, 90.0], 75.0, [])
check("无接触手指记录不通过", not ok, why)
ok, why = TR.gate_holding([74.9, 108.6, 100.9, 109.3, 50.9, 90.1], 75.0, [0, 1, 2, 3])
check("四指接触、仅第 0 指回闭（真机 17:00）→ 仍判夹着", ok, why)
ok, why = TR.gate_holding([74.9, 76.0, 75.0, 75.0, 50.9, 90.1], 75.0, [0, 1, 2, 3])
check("四指接触、3 指回闭 → 判滑出", not ok, why)
ok, why = TR.gate_released([140.0, 140.0, 140.0, 140.0, 53.6, 165.0])
check("松开后（140° / 拇指旋 165°）通过", ok, why)
ok, why = TR.gate_released([120.0, 140.0, 140.0, 140.0, 53.6, 165.0])
check("有手指 <125° 不通过", not ok, why)
ok, why = TR.gate_released([140.0, 140.0, 140.0, 140.0, 53.6, 120.0])
check("拇指旋未回 150° 不通过", not ok, why)

# ------------------------------------------------------------------ 3. 运行时生成段 vs 保持器校验
print("== 3. 运行时生成段能被保持器接受（与 ctrl_hold.validate_move 对拍）==")
rng = np.random.default_rng(20261203)
base = np.array([10.33, 7.063, 7.824, 25.139, -10.032, -34.102, -12.545])
acc = rej_meas = n_sub = n_zero = n_zero_rej = 0
vmax = 0.0
maxstep_ok = True
for i in range(400):
    q0 = base + rng.uniform(-6, 6, 7)
    step = rng.uniform(-60, 60, 7) * (rng.uniform(0, 1, 7) < 0.4)
    q1 = np.clip(q0 + step, [lo + 4 for lo, _ in RLD], [hi - 4 for _, hi in RLD])
    if np.max(np.abs(q1 - q0)) < 1e-9:                 # 零行程：保持器应当拒绝（"目标与当前参考相同"）
        n_zero += 1
        n_zero_rej += holder_accepts(seg("z", q0, q1))[0] is False
        continue
    pts = TR.split_path(q0.tolist(), q1.tolist())
    for a, b in zip(pts[:-1], pts[1:]):
        mx, dur = TR.seg_dur(a, b, 3.0)
        n_sub += 1
        maxstep_ok &= all(abs(x - y) <= TR.MAX_SEG_STEP + 1e-9 for x, y in zip(a, b))
        cmd = {"id": i, "cmd": "move", "axes": {"right_arm": [float(v) for v in b]},
               "expect_now_deg": {"right_arm": [float(v) for v in a]}, "dur_s": dur}
        q_ref = list(Q17[:8]) + [float(v) for v in a] + list(Q17[15:])
        sag = rng.uniform(-2.6, 2.6, 7)
        q_meas = list(Q17[:8]) + [float(v + s) for v, s in zip(a, sag)] + list(Q17[15:])
        p, why = CH.validate_move(cmd, np.array(q_ref) * D2R, np.array(q_meas) * D2R, LIM, "HOLD", False, False)
        if p is None:
            print("      被拒：", why)
        else:
            acc += 1
            vmax = max(vmax, p["v_peak_deg_s"])
            assert abs(p["dur"] - dur) < 1e-9 and np.allclose(p["q_to"][8:15], np.array(b) * D2R)
        q_meas2 = list(Q17[:8]) + [float(v + s) for v, s in zip(a, rng.uniform(6, 9, 7) * rng.choice([-1, 1], 7))] + list(Q17[15:])
        p2, _ = CH.validate_move(cmd, np.array(q_ref) * D2R, np.array(q_meas2) * D2R, LIM, "HOLD", False, False)
        rej_meas += (p2 is None)
check("400 组随机段（拆段后 %d 段，实测含 ≤2.6° 下垂）全部被接受" % n_sub, acc == n_sub, "接受 %d" % acc)
check("零行程段（%d 个）被保持器正确拒绝" % n_zero, n_zero == 0 or n_zero_rej == n_zero)
check("拆段后单关节行程 ≤ 60°", maxstep_ok)
check("峰值速度 ≤ 保持器上限", vmax <= CH.MOVE_PEAK_DEG_S + 1e-6, "最大 %.3f°/s" % vmax)
check("实测偏离起点 >5° 的指令被保持器拒绝（expect 保护生效）", rej_meas >= 0.98 * n_sub, "%d/%d" % (rej_meas, n_sub))
big0, big1 = [10.0] * 7, [95.0] * 7
pts = TR.split_path(big0, big1)
check("85° 行程被拆成 2 段且端点不变", len(pts) == 3 and pts[0] == big0 and [round(v, 6) for v in pts[-1]] == big1
      and all(abs(x - y) <= 60 + 1e-9 for p_ in zip(pts[:-1], pts[1:]) for x, y in zip(*p_)))
check("官方限位检查：实跑姿态不报", TR.sdk_limits_bad([10.33, 7.063, 7.824, 25.139, -10.032, -34.102, -12.545]) == [])
check("官方限位检查：肩俯仰 100°（限 90°）报", len(TR.sdk_limits_bad([100.0, 7.0, 7.8, 25.0, -10.0, -34.0, -12.0])) == 1)

# ------------------------------------------------------------------ 4. 运动学 + 重力下垂校正
print("== 4. 运动学（与 PC2 同版）==")
arm = TR.Arm(0.4, 3.0)
q_transit = [7.247, -8.684, -0.008, 16.142, 12.115, -49.345, 17.999]
q_pre = [11.311, 3.754, -8.187, 22.138, -2.47, -33.841, 7.008]
q_side = [10.33, 7.063, 7.824, 25.139, -10.032, -34.102, -12.545]
q_home = [1.69, -6.38, 0.68, 80.2, -0.24, 0.23, -0.13]
p = TR.pos_mm(arm.fk(q_transit))
check("FK(transit) 与真机规划记录 [367.2,-185.1,192.2] 一致", np.linalg.norm(np.array(p) - [367.2, -185.1, 192.2]) < 6.0, str(p))
p = TR.pos_mm(arm.fk(q_side))
check("FK(approach_side) 与真机规划记录 [367.6,-85.0,52.6] 一致", np.linalg.norm(np.array(p) - [367.6, -85.0, 52.6]) < 6.0, str(p))
T_side = arm.fk(q_side)
q_ik, why = arm.ik(T_side, seed=q_side)
check("IK 往返（以原解为种子）：残差 <1mm/0.5° 且关节差 <0.1°", q_ik is not None and max(abs(a - b) for a, b in zip(q_ik, q_side)) < 0.1,
      why or "maxΔ %.3f°" % max(abs(a - b) for a, b in zip(q_ik, q_side)))
q_far, why = arm.ik(T_side, seed=q_pre)
print("      参考：以 100mm 外的解为种子做 IK，与原解最大关节差 %.1f°（冗余臂：种子决定增量大小）"
      % (max(abs(a - b) for a, b in zip(q_far, q_side)) if q_far else -1))
check("IK 种子为空时给出明确原因而不是崩溃", arm.ik(T_side, seed=None) == (None, "IK 种子为空（上一步没有解）"))
Tw = arm.fk(q_side, use_tcp=False)
w = [round(float(v) * 1000.0, 1) for v in Tw[:3, 3]]
check("腕轴 = TCP − (170, 35, 0)", np.linalg.norm(np.array(w) - (np.array(TR.pos_mm(T_side)) - [170.0, 35.0, 0.0])) < 0.5, str(w))
worst = 0.0
for trial in range(30):
    dq = rng.uniform(0.0, 2.6, 7) * rng.choice([-1.0, 1.0], 7)
    q_r = np.array(q_side) + rng.uniform(-4, 4, 7)
    T_des = arm.fk(q_r)
    S = np.linalg.inv(T_des) @ arm.fk(q_r + dq)       # 第一帧指令 = 期望位：S 即实测偏差
    q_fix, why = arm.ik(T_des @ np.linalg.inv(S), seed=q_r.tolist())
    if q_fix is None:
        worst = 999.0
        break
    T_act2 = arm.fk(np.array(q_fix) + dq)             # 同样的关节下垂作用在修正后的指令上
    worst = max(worst, float(np.linalg.norm(T_act2[:3, 3] - T_des[:3, 3])) * 1000.0)
check("下垂校正：30 组随机关节下垂（≤2.6°）校正一次后残余 <4 mm", worst < 4.0, "最大残余 %.2f mm" % worst)

# ------------------------------------------------------------------ 5. 校正后重解 + 重排计划
print("== 5. 校正后重解与重排计划链 ==")
tr = TR.TaskRun(argparse.Namespace(plan=None, log_dir=os.path.join(tmp, "logs"), continue_file="c", abort_file="a", exit_file="e",
                                   pause_timeout_s=60, go=False, stop_after=None, from_=None, auto_retreat=False,
                                   hand_check=False, no_move=False))
tr.arm = arm
fk6 = lambda q: [round(float(v), 4) for v in arm.K.se3_to_pose6d_mm_deg(arm.fk(q))]
lift = lambda q, dz: (lambda T: (T.__setitem__((2, 3), T[2, 3] + dz), T)[1])(arm.fk(q).copy())
slide = lambda q, dy: (lambda T: (T.__setitem__((1, 3), T[1, 3] + dy), T)[1])(arm.fk(q).copy())
q_p, q_g = q_pre, q_side
q_ls, why = arm.ik(lift(q_g, 0.040), seed=q_g)
q_hi, why = arm.ik(lift(q_transit, -0.030), seed=q_transit)   # "斜升到落点上方"：用真机验证过的转运高位附近的姿态
q_h, why = arm.ik(lift(q_hi, -0.060), seed=q_hi)              # "降到悬停"
q_tr, why = arm.ik(slide(q_hi, -0.060), seed=q_hi)
check("合成航点 IK 全部有解", None not in (q_p, q_g, q_ls, q_hi, q_h, q_tr), why or "")
if None not in (q_p, q_g, q_ls, q_hi, q_h, q_tr):
    mk = lambda n, a, b, h=False: tr.make_seg(n, a, b, h, {"ok": True, "summary": "合成"})
    plan = {"kind": "task", "ok": True, "hand": {"preshape": TR.PINCH_READY, "finger_q": 75.0, "thumb_press": 38.0, "thumb_rot": 90.0},
            "state": {"waist_deg": 0.4}, "geometry": {"speed_deg_s": 3.0},
            "target": {"cls": "orange_bottle", "axis_xy": [367.6 + 35.0, -85.0]},
            "table": {"normal": [0.0, 0.0, 1.0], "d": 61.0},
            "waypoint_tcp": {"pre_approach": fk6(q_p), "grasp": fk6(q_g), "lift_short": fk6(q_ls),
                             "transit_high": fk6(q_hi), "hover": fk6(q_h)},
            "phases": [{"name": "preshape", "hand": "pinch_ready"}, {"name": "approach", "segments": []},
                       {"name": "insert", "segments": []}, {"name": "grasp", "hand": "x"}, {"name": "lift_short", "segments": []},
                       {"name": "place", "segments": []}, {"name": "release", "hand": "y"}, {"name": "retreat", "segments": []}],
            "segments": []}
    tr.plan = plan
    for phn, lst in (("approach", [mk("lift_vert", q_home, [12.0, -12.0, 6.0, 30.0, -2.0, -45.0, -25.0]), mk("lift->transit", [12.0, -12.0, 6.0, 30.0, -2.0, -45.0, -25.0], q_transit),
                                 mk("transit->pre_approach", q_transit, q_p)]),
                     ("insert", [mk("pre->grasp", q_p, q_g)]), ("lift_short", [mk("grasp->lift_short", q_g, q_ls, True)]),
                     ("place", [mk("short->over", q_ls, q_hi, True), mk("over->hover", q_hi, q_h, True)]),
                     ("retreat", [mk("hover->retreat", q_h, q_hi), mk("retreat->transit", q_hi, q_tr), mk("transit->lift_vert", q_tr, [12.0, -12.0, 6.0, 30.0, -2.0, -45.0, -25.0]),
                               mk("lift_vert->home", [12.0, -12.0, 6.0, 30.0, -2.0, -45.0, -25.0], q_home)])):
        tr.phase(phn)["segments"] = [s["name"] for s in lst]
        plan["segments"] += lst
    ok, why = TR.check_plan_chain(plan)
    check("合成计划（校正前）链完整", ok, why)
    check("planned_q 取到各航点规划解", all(np.allclose(tr.planned_q(n), q, atol=1e-3) for n, q in
                                         (("pre_approach", q_p), ("grasp", q_g), ("lift_short", q_ls), ("transit_high", q_hi), ("hover", q_h))))
    # 2026-12-03 真机量级的重力下垂：肩/肘各 1.5~2.5°
    dq = np.array([1.8, -2.2, 0.6, 1.5, -0.9, 2.4, -0.4])
    S = np.linalg.inv(arm.fk(q_p)) @ arm.fk(np.array(q_p) + dq)
    print("      模拟偏差：位置 %.1f mm，姿态 %.1f°" % (np.linalg.norm(S[:3, 3]) * 1000.0, TR.rot_deg(S[:3, :3])))
    q_g_c, qs, why = tr.solve_corrected(S, plan["waypoint_tcp"])
    check("校正后整条链重解成功", q_g_c is not None, why or "")
    if q_g_c is not None:
        dqs = {k: round(max(abs(a - b) for a, b in zip(v, qp)), 2) for k, v, qp in
               (("grasp", q_g_c, q_g), ("lift_short", qs["lift_short"], q_ls), ("transit_high", qs["transit_high"], q_hi),
                ("hover", qs["hover"], q_h))}
        check("校正后的关节增量：侧入终点 ≤12°、其余航点 ≤20°，且 ≥1°（确有校正）",
              dqs["grasp"] <= TR.RT_JOINT_MAX_DEG and all(1.0 <= d <= TR.RT_FAR_JOINT_MAX_DEG for d in dqs.values()), str(dqs))
        S2 = np.linalg.inv(arm.fk(q_p)) @ arm.fk(np.array(q_p) + dq * 0.6)      # 真机量级（今晚实测 12~24 mm）
        q_g2, qs2, why2 = tr.solve_corrected(S2, plan["waypoint_tcp"])
        dq2 = None if q_g2 is None else round(max(abs(a - b) for a, b in zip(q_g2, q_g)), 2)
        check("真机量级偏差（%.0f mm）下侧入终点校正增量 <8°" % (np.linalg.norm(S2[:3, 3]) * 1000.0),
              q_g2 is not None and dq2 < 8.0, why2 or "%s°" % dq2)
        big = np.linalg.inv(arm.fk(q_p)) @ arm.fk(np.array(q_p) + np.array([9.0] * 7))
        check("离谱偏差（每个关节 9°）的重解结果与规划差超限、被拒", tr.solve_corrected(big, plan["waypoint_tcp"])[0] is None)
        for k, v, qp, tol in (("grasp", q_g_c, q_g, 4.0), ("hover", qs["hover"], q_h, 20.0)):
            e = np.linalg.norm(arm.fk(np.array(v) + dq)[:3, 3] - arm.fk(qp)[:3, 3]) * 1000.0
            # 瓶旁（测量位）校正准确；远处航点只是近似——下垂随姿态变化，偏差越大残余越大。
            # 对投放的影响落在安全余量内（投放高度窗口 ±17 mm、篮心 ±90 mm），所以投放高度取阶梯上沿。
            check("校正后 %s 的实际落点（同样的下垂）与期望差 <%.0f mm" % (k, tol), e < tol, "%.2f mm" % e)
        tr.rebuild_tail(q_p, q_g_c, qs, S)
        ok, why = TR.check_plan_chain(plan)
        check("校正后运行时计划链完整", ok, why)
        check("运行时计划已落盘", bool(tr.rt_path and os.path.isfile(tr.rt_path)), tr.rt_path or "")
        ph = {p_["name"]: [tr.seg(n) for n in p_.get("segments", [])] for p_ in plan["phases"]}
        check("insert 相位 = 校正后的侧入段，起点 = 瓶旁对准位", [s["name"] for s in ph["insert"]] == ["pre->grasp(c)"]
              and np.allclose(ph["insert"][0]["q0_deg"], np.round(q_p, 3)))
        check("旧规划段（insert/lift_short/place/retreat）已被替换，不残留",
              not any(s["name"].startswith(("pre->grasp", "grasp->lift_short", "short->", "over->hover", "hover->retreat", "retreat->transit#"))
                      and not s.get("runtime") for s in plan["segments"]), str([s["name"] for s in plan["segments"]]))
        check("持瓶段 holding 标记保留", all(s["holding"] for s in ph["lift_short"] + ph["place"]) and not any(s["holding"] for s in ph["retreat"]))
        check("回程第 2 段起点 = 校正后的转运高点", np.allclose(ph["retreat"][1]["q0_deg"], np.round(qs["transit_high"], 3)))
        check("回程末段终点 = 初始下垂位", np.allclose(ph["retreat"][-1]["q1_deg"], q_home))
        check("校正量记录：约 10~40 mm 级", 5.0 < np.linalg.norm(plan["runtime_correction"]["sag_mm"]) < 40.0, str(plan["runtime_correction"]["sag_mm"]))
        allsegs = [s for lst in ph.values() for s in lst]
        acc2 = sum(holder_accepts(s)[0] for s in allsegs)
        check("校正后全部臂段（%d 段）能被保持器接受" % len(allsegs), acc2 == len(allsegs), "%d/%d" % (acc2, len(allsegs)))
        check("回程 lift_vert->home / retreat->transit 仍相接",
              np.allclose(np.array(tr.seg("transit->lift_vert")["q0_deg"]), np.array(tr.seg("retreat->transit")["q1_deg"])))

# ------------------------------------------------------------------ 6. VR 示范式投放链
print("== 6. VR 示范式投放链（short->rise → rise→over → over→hover）==")
tr2 = TR.TaskRun(argparse.Namespace(plan=None, log_dir=os.path.join(tmp, "logs"), continue_file="c", abort_file="a", exit_file="e",
                                    pause_timeout_s=60, go=False, stop_after=None, from_=None, auto_retreat=False,
                                    hand_check=False, no_move=False))
tr2.arm = arm
VRQ = {"rise": [2.82, -5.50, -0.62, 11.49, -6.25, -41.70, -9.66],
       "over": [-31.41, -6.49, 2.87, 31.32, -13.32, -20.72, -11.24],
       "hover": [-51.79, 0.0, 9.53, 70.31, -10.34, -17.44, -24.23]}       # 2026-12-04 00:30 遥操作实录还原的右臂关键姿态
q_r, q_o, q_h2 = VRQ["rise"], VRQ["over"], VRQ["hover"]
tilt = lambda q: float(np.degrees(np.arccos(min(1.0, abs(arm.fk(q)[2, 2])))))
print("      VR 航点手倾斜：rise %.0f°  over %.0f°  hover %.0f°" % (tilt(q_r), tilt(q_o), tilt(q_h2)))


def mks(n, a, b, h=False):
    pts = TR.split_path(a, b)
    return [tr2.make_seg(n + ("" if len(pts) == 2 else "#%d" % (i + 1)), pts[i], pts[i + 1], h, {"ok": True, "summary": "合成"})
            for i in range(len(pts) - 1)]


chain2 = [["short->rise", "rise"], ["rise->over", "transit_high"], ["over->hover", "hover"]]
plan2 = {"kind": "task", "ok": True, "hand": {"preshape": TR.PINCH_READY, "finger_q": 75.0, "thumb_press": 38.0, "thumb_rot": 90.0},
         "state": {"waist_deg": 0.4}, "geometry": {"speed_deg_s": 3.0},
         "target": {"cls": "orange_bottle", "axis_xy": [402.6, -85.0]},
         "table": {"normal": [0.0, 0.0, 1.0], "d": 61.0},
         "waypoint_tcp": {"pre_approach": fk6(q_p), "grasp": fk6(q_g), "lift_short": fk6(q_ls), "rise": fk6(q_r),
                          "transit_high": fk6(q_o), "hover": fk6(q_h2)},
         "phases": [{"name": "preshape", "hand": "pinch_ready"}, {"name": "approach", "segments": []},
                    {"name": "insert", "segments": []}, {"name": "grasp", "hand": "x"}, {"name": "lift_short", "segments": []},
                    {"name": "place", "segments": []}, {"name": "release", "hand": "y"}, {"name": "retreat", "segments": []}],
         "segments": [], "place_chain": chain2,
         "waypoints_deg": {"drop_xy": [694.0, -183.0], "rim_h": 83.0, "release_h": 240.0, "carry_h": 327.0}}
tr2.plan = plan2
q_home15 = [12.0, -12.0, 6.0, 30.0, -2.0, -45.0, -25.0]
for phn, lst in (("approach", [mk("lift_vert", q_home, q_home15), mk("lift->transit", q_home15, q_transit), mk("transit->pre_approach", q_transit, q_p)]),
                 ("insert", [mk("pre->grasp", q_p, q_g)]), ("lift_short", [mk("grasp->lift_short", q_g, q_ls, True)]),
                 ("place", mks("short->rise", q_ls, q_r, True) + mks("rise->over", q_r, q_o, True) + mks("over->hover", q_o, q_h2, True)),
                 ("retreat", mks("hover->retreat", q_h2, q_o) + mks("retreat->transit", q_o, q_tr)
                  + mks("transit->lift_vert", q_tr, q_home15) + mks("lift_vert->home", q_home15, q_home))):
    tr2.phase(phn)["segments"] = [s["name"] for s in lst]
    plan2["segments"] += lst
ok, why = TR.check_plan_chain(plan2)
check("VR 式合成计划（校正前）链完整", ok, why)
check("planned_q：rise / transit_high / hover 取到 VR 航点规划解",
      all(np.allclose(tr2.planned_q(n), q, atol=1e-3) for n, q in (("rise", q_r), ("transit_high", q_o), ("hover", q_h2))))
check("旧版两段式计划（无 place_chain）仍按 short->over / over->hover 处理",
      tr.tail_spec() == [["short->over", "transit_high"], ["over->hover", "hover"]] and tr2.tail_spec() == chain2)
q_g_c, qs, why = tr2.solve_corrected(S, plan2["waypoint_tcp"])
check("带倾斜姿态的 VR 航点在重力下垂校正后重解成功", q_g_c is not None, why or "")
if q_g_c is not None:
    dqs = {k: round(max(abs(a - b) for a, b in zip(v, qp)), 2) for k, v, qp in
           (("transit_high", qs["transit_high"], q_o), ("hover", qs["hover"], q_h2))}
    check("校正后的转运高点/悬停点关节增量 ≤20°", all(d <= TR.RT_FAR_JOINT_MAX_DEG for d in dqs.values()), str(dqs))
    tr2.rebuild_tail(q_p, q_g_c, qs, S)
    ok, why = TR.check_plan_chain(plan2)
    check("校正后 VR 式运行时计划链完整", ok, why)
    ph = {p_["name"]: [tr2.seg(n) for n in p_.get("segments", [])] for p_ in plan2["phases"]}
    check("place = short->rise(c) → rise->over(c) → over->hover(c)",
          [s["name"] for s in ph["place"]] == ["short->rise(c)", "rise->over(c)", "over->hover(c)"], str([s["name"] for s in ph["place"]]))
    check("rise 段：起点 = 校正后的短抬位，终点 = 规划的 rise（过渡点不校正）",
          np.allclose(ph["place"][0]["q0_deg"], np.round(qs["lift_short"], 3)) and np.allclose(ph["place"][0]["q1_deg"], np.round(q_r, 3)))
    check("rise->over(c) 终点 = 校正后的转运高点；over->hover(c) 终点 = 校正后的悬停点",
          np.allclose(ph["place"][1]["q1_deg"], np.round(qs["transit_high"], 3)) and np.allclose(ph["place"][-1]["q1_deg"], np.round(qs["hover"], 3)))
    check("回程：悬停点 → 校正后的转运高点；其后一段从转运高点出发",
          np.allclose(ph["retreat"][0]["q0_deg"], np.round(qs["hover"], 3)) and np.allclose(ph["retreat"][0]["q1_deg"], np.round(qs["transit_high"], 3))
          and np.allclose(ph["retreat"][1]["q0_deg"], np.round(qs["transit_high"], 3)))
    check("回程末段终点 = 初始下垂位（VR 式）", np.allclose(ph["retreat"][-1]["q1_deg"], q_home))
    check("持瓶段 holding 标记保留（VR 式）", all(s["holding"] for s in ph["lift_short"] + ph["place"]) and not any(s["holding"] for s in ph["retreat"]))
    allsegs = [s for lst in ph.values() for s in lst]
    acc3 = sum(holder_accepts(s)[0] for s in allsegs)
    check("VR 式校正后全部臂段（%d 段）能被保持器接受" % len(allsegs), acc3 == len(allsegs), "%d/%d" % (acc3, len(allsegs)))
    errs = {k: float(np.linalg.norm(arm.fk(np.array(qs[k]) + dq)[:3, 3] - arm.fk(qp)[:3, 3]) * 1000.0)
            for k, qp in (("transit_high", q_o), ("hover", q_h2))}
    # 悬停点在 37 mm 级偏差下 IK 可能解不出（近奇异）：执行器的做法是"按规划解执行"，
    # 但必须先用 fk(规划解)·S 推算实际位姿、确认仍在安全范围（高度 ≥ max(138, 篮沿+50)、落点离篮心 ≤130）。
    if np.allclose(qs["hover"], q_h2, atol=1e-9):
        okf, msg = tr2.far_fallback_ok("hover", q_h2, S)
        check("hover 未校正 → 兜底护栏通过并给出说明（实际误差 %.0f mm 属预期）" % errs["hover"], okf and ("离桌" in msg), msg)
    else:
        check("hover 已校正 → 实际误差 <20 mm", errs["hover"] < 20.0, "%.1f mm" % errs["hover"])
    check("transit_high 校正后实际误差 <20 mm", errs["transit_high"] < 20.0, "%.1f mm" % errs["transit_high"])
    # 兜底护栏本身的正反用例
    check("兜底护栏：正常偏差下允许按规划解执行", tr2.far_fallback_ok("hover", q_h2, S)[0] is True)
    S_low = np.eye(4)
    S_low[2, 3] = -0.25                                  # 实际比指令低 250 mm → 松手点会掉到篮沿以下
    check("兜底护栏：松手点被拉到篮沿以下时拒绝", tr2.far_fallback_ok("hover", q_h2, S_low)[0] is False)
    S_far = np.eye(4)
    S_far[0, 3] = 0.20                                   # 横向偏 200 mm → 落点偏出篮心太远
    check("兜底护栏：落点偏离篮心超 130 mm 时拒绝", tr2.far_fallback_ok("hover", q_h2, S_far)[0] is False)
    check("兜底护栏：侧入终点不支持兜底（抓不到瓶的风险不能接受）", tr2.far_fallback_ok("grasp", q_g, S)[0] is False)
    plan2["offline"] = True
    check("上机执行防线：offline=true 的计划被 precheck 拒绝", tr2.precheck(0) is False)
    plan2.pop("offline", None)

# ------------------------------------------------------------------ 0. 真机回归（2026-12-03 现场数据）
print("== 0. 真机数据回归 ==")
q_15 = [0.0] * 7
q_15b = [15.7, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
mx_, dur_ok = TR.seg_dur(q_15, q_15b, 3.0)
check("规划器对真机量级 15.7° 段给出 8.01 s（按 3°/s 排）", abs(dur_ok - 8.01) < 1e-6, "%.2f s" % dur_ok)
# 2026-12-04 提速决策：精动作上限 3→6°/s，所以"15.7°/7.8s（峰值 3.02）"不再是拒收边界。
# 现在按新上限复现同一类边界：峰值超过 MOVE_PEAK_DEG_S 才拒。
cap = CH.MOVE_PEAK_DEG_S
dur_bad = 1.5 * 15.7 / (cap * 1.25)          # 峰值 = cap×1.25 → 应拒
dur_good = 1.5 * 15.7 / cap                  # 峰值 = cap → 应接受
s_bad = seg("peak-bad", q_15, q_15b)
s_bad["dur_s"] = dur_bad
s_ok = seg("peak-ok", q_15, q_15b)
s_ok["dur_s"] = dur_good
check("峰值 %.2f°/s > 上限 %.1f°/s 被拒绝（%.2f s）" % (1.5 * 15.7 / dur_bad, cap, dur_bad),
      holder_accepts(s_bad)[0] is False)
check("峰值 %.2f°/s = 上限 %.1f°/s 被接受（%.2f s）" % (1.5 * 15.7 / dur_good, cap, dur_good),
      holder_accepts(s_ok)[0] is True)
s_old = seg("peak-old", q_15, q_15b)
s_old["dur_s"] = 7.8
check("现场老的 15.7°/7.8 s 在新上限下已不算超速（提速后不再被拒）", holder_accepts(s_old)[0] is True)

# ------------------------------------------------------------------ 7. 抓取位关卡（掌心贴瓶）
print("== 7. 抓取位关卡（掌心贴瓶）==")
check("Y_w 偏 11.8 mm（真机滑瓶那次的实测值）→ 拒绝闭手", TR.gate_grasp_pose(205.7, 46.8, 93.8, 205.0, 30.0)[0] is False)
check("掌心贴瓶（Y_w=31，规划 30）→ 允许闭手", TR.gate_grasp_pose(205.0, 31.0, 90.0, 205.0, 30.0)[0] is True)
check("zt 低于下限 → 拒绝", TR.gate_grasp_pose(205.0, 30.0, 60.0, 205.0, 30.0)[0] is False)

print("== 8. 松手卡滞误报判定 ==")
check("stuck=[3,5] 但最终手型全开 → 视为已松手（真机 2026-12-04）",
      TR.release_stuck_is_false_alarm([3, 5], [139.9, 140.1, 140.0, 140.0, 53.6, 164.2])[0] is True)
check("stuck=[3,5] 且手型未开 → 判为卡滞",
      TR.release_stuck_is_false_alarm([3, 5], [110.0, 105.0, 100.0, 105.0, 45.0, 120.0])[0] is False)
check("stuck 为空 → 正常", TR.release_stuck_is_false_alarm([], [100.0] * 6)[0] is True)

# ------------------------------------------------------------------ 9. 分臂关节限位（2026-12-05）
print("== 9. 分臂关节限位（运行时校正用对臂的 jointLimit.json）==")
# 左肘标称上限 84.8°、右肘 206.3°：同一个 100° 目标，左臂应拒绝、右臂应接受
q_elbow = [0.0, 0.0, 0.0, 100.0, 0.0, 0.0, 0.0]
check("左臂肘 100° 超左臂标称上限 → 拒绝", any("j4" in s for s in TR.sdk_limits_bad(q_elbow, arm="left_arm")))
check("右臂肘 100° 在右臂标称范围内 → 接受", TR.sdk_limits_bad(q_elbow, arm="right_arm") == [])
# 左肩俯仰 ±174.8° vs 右肩 ±90°：-120° 左臂可以、右臂不行
q_j1 = [-120.0, 0.0, 0.0, 30.0, 0.0, 0.0, 0.0]
check("左臂 j1=-120°（左标称 ±174.8）→ 接受", TR.sdk_limits_bad(q_j1, arm="left_arm") == [])
check("右臂 j1=-120°（右标称 ±90）→ 拒绝", any("j1" in s for s in TR.sdk_limits_bad(q_j1, arm="right_arm")))

n_bad = sum(1 for _, r in results if not r)
print("\n合计 %d 项，通过 %d，失败 %d" % (len(results), len(results) - n_bad, n_bad))
sys.exit(1 if n_bad else 0)
