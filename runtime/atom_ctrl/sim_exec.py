# -*- coding: utf-8 -*-
"""执行器离线全程演练（不碰机器人、不接 DDS）：载入一份 task_plan.json，用"参考 + 重力下垂"的保持器模型代替真实保持器，
沿 task_run.py 的真实代码路径走完 approach → insert（实测偏差→对准→重解→侧入）→ 其后的臂相位，核对：
每个关卡、运行时计划链、全部臂段能被 ctrl_hold.validate_move 接受、侧入后按实测关节 FK 的抓取位落在 pinch 窗口内。

用法：python -I -X utf8 sim_exec.py <task_plan.json> [--sag 0,1.2,0.4,1.8,-0.3,2.1,0.5]
"""
import argparse
import importlib.util
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(WS, "work", "ctrl_1920"))
spec = importlib.util.spec_from_file_location("task_run", os.path.join(HERE, "task_run.py"))
TR = importlib.util.module_from_spec(spec)
sys.modules["task_run"] = TR
spec.loader.exec_module(TR)
CH = sys.modules["ctrl_hold"]
TR.SORTING = os.path.join(WS, "atom_sorting")
REF = os.path.join(HERE, "offline_env", "ref")
TR.LIMITS = os.path.join(REF, "jointLimit.json")
CH.LIMITS, CH.PARAMS = TR.LIMITS, os.path.join(REF, "atomW_controlParams.json")
lim = CH.load_limits()
D2R = CH.D2R

ap = argparse.ArgumentParser()
ap.add_argument("plan")
ap.add_argument("--sag", default="0,1.2,0.4,1.8,-0.3,2.1,0.5", help="模拟的重力下垂（右臂 7 关节，度，实测=参考+下垂）")
args = ap.parse_args()
sag = np.array([float(v) for v in args.sag.split(",")])

P = json.load(open(args.plan))
P.pop("offline", None)                                   # 演练用：离线计划的"禁止上机"标记在此不适用
ARM = P.get("arm", "right")
ARM_NAME = "left_arm" if ARM == "left" else "right_arm"
IDX0 = 1 if ARM == "left" else 8
YSIGN = -1.0 if ARM == "left" else 1.0
print("计划 %s  ok=%s  臂=%s  相位 %s" % (args.plan, P.get("ok"), ARM, [p["name"] for p in P["phases"]]))
print("模拟重力下垂(°) %s  → 腕处约 %.0f mm" % (list(sag), abs(float(sag[1]) * 6.0 + float(sag[3]) * 4.0)))


class SimHold(object):
    """保持器模型：参考 + 稳态下垂 = 实测；arm_move 走真实的 validate_move。
    起始时刻（相当于保持器刚锁定 FSM=2）参考=实测、无下垂差——真机就是这样，否则任何 >5° 的模拟下垂
    都会在第一条指令前被 validate_move 的"实测与参考偏差 ≤5°"误拦（那是模拟器假象，不是计划问题）。
    之后每完成一段，实测 = 新参考 + 下垂（比例控制的稳态偏差）。"""

    def __init__(self, plan):
        st = plan["state"]
        self.ref = np.array([st["waist_deg"]] + list(st["left_arm_deg"]) + list(st["right_arm_deg"]) + list(st["head_deg"]), float)
        self.plan = plan
        self.moves = []
        self.rejected = []
        self.sagged = False

    def q_now(self):
        q = self.ref.copy()
        if self.sagged:
            q[IDX0:IDX0 + 7] += sag
        return q

    def state(self):
        return {"phase": "HOLD", "fsm": 2, "upper_enabled": 17, "alarms": ["lift"], "rate_hz": 100.0, "updated": time.time(),
                "hips_mm": (self.plan.get("state") or {}).get("hips_height_mm"), "pid": 1,
                "ref_deg": self.ref.tolist(), "q_now_deg": self.q_now().tolist()}

    def arm_move(self, seg):
        cmd = {"id": len(self.moves) + 1, "cmd": "move", "axes": {ARM_NAME: [float(v) for v in seg["q1_deg"]]},
               "expect_now_deg": {ARM_NAME: [float(v) for v in seg["q0_deg"]]}, "dur_s": float(seg["dur_s"])}
        if seg.get("motion_class"):
            cmd["motion_class"] = str(seg["motion_class"])     # 与 task_run.arm_move 一致：档位原样转发
        p, why = CH.validate_move(cmd, self.ref * D2R, self.q_now() * D2R, lim, "HOLD", False, False)
        if p is None:
            self.rejected.append((seg["name"], why))
            return False, "段 %s REJECTED：%s" % (seg["name"], why), self.state()
        self.ref = np.array(p["q_to"], float) / D2R
        self.sagged = True
        self.moves.append(seg["name"])
        time.sleep(float(seg["dur_s"]) * 0.0)            # 不真等；时长只做记录
        return True, "段 %s 到位" % seg["name"], self.state()


tr = TR.TaskRun(argparse.Namespace(plan=None, log_dir=os.path.join(HERE, "offline_env", "sim_logs"), continue_file="c",
                                   abort_file="a", exit_file="e", pause_timeout_s=60, go=True, stop_after=None, from_=None,
                                   auto_retreat=False, hand_check=False, no_move=False, arm=ARM))
tr.plan = P
tr.arm = TR.Arm(P["state"]["waist_deg"], P["geometry"]["speed_deg_s"], ARM_NAME)
sim = SimHold(P)
tr.hold_state = sim.state
tr.arm_move = sim.arm_move
ok, why = TR.check_plan_chain(P)
print("计划链：%s" % why)
t0 = time.time()
done = True
for ph in P["phases"]:
    nm = ph["name"]
    if nm in ("preshape", "grasp", "release"):
        print("  （手部相位 %s：本演练不含手，跳过）" % nm)
        continue
    print("--- 相位 %s ---" % nm)
    done = TR.TaskRun.do_insert(tr, ph) if nm == "insert" else TR.TaskRun.do_segments(tr, ph["segments"])
    if not done:
        print("相位 %s 失败" % nm)
        break
print("演练 %s，用时 %.0fs，执行臂段 %d 个，被保持器拒绝 %d 个" % ("完成" if done else "中止", time.time() - t0, len(sim.moves), len(sim.rejected)))
if sim.rejected:
    for n, w in sim.rejected:
        print("   拒绝：%s %s" % (n, w))

# ---- 核对 ----
segs = {s["name"]: s for s in P["segments"]}
ph = {p["name"]: [segs[n] for n in p.get("segments", [])] for p in P["phases"]}
ok, why = TR.check_plan_chain(P)
print("运行时计划链：%s" % why)
allsegs = [s for lst in ph.values() for s in lst]
acc = 0
for s in allsegs:
    cmd = {"id": 1, "cmd": "move", "axes": {ARM_NAME: s["q1_deg"]}, "expect_now_deg": {ARM_NAME: s["q0_deg"]}, "dur_s": s["dur_s"]}
    if s.get("motion_class"):
        cmd["motion_class"] = str(s["motion_class"])
    q17 = np.zeros(17)
    q17[0] = P["state"]["waist_deg"]
    q17[1:8] = P["state"]["left_arm_deg"]
    q17[IDX0:IDX0 + 7] = s["q0_deg"]
    q17[15:17] = P["state"]["head_deg"]
    sag17 = np.zeros(17)
    sag17[IDX0:IDX0 + 7] = sag
    p_, w_ = CH.validate_move(cmd, q17 * D2R, (q17 + sag17) * D2R, lim, "HOLD", False, False)
    acc += p_ is not None
    if p_ is None:
        print("   校验不过：%s %s" % (s["name"], w_))
print("全部臂段 %d 段通过保持器校验 %d 段" % (len(allsegs), acc))
print("段清单：")
for s in allsegs:
    print("   %s %-24s dmax=%5.1f° dur=%5.1fs TCP→%s %s" % ("瓶" if s["holding"] else " ", s["name"], s["dmax_deg"], s["dur_s"],
                                                        [round(v, 1) for v in s["tcp1"][:3]], "（运行时校正）" if s.get("runtime") else ""))
# 侧入后按实测关节的抓取位（腕轴 W 系）
ins = ph.get("insert") or []
if ins:
    q_m = np.array(ins[-1]["q1_deg"]) + sag
    Tw = tr.arm.fk(q_m, use_tcp=False)
    wx, wy, wz = [float(v) * 1000.0 for v in Tw[:3, 3]]
    bx, by = P["target"]["axis_xy"]
    n, d = P["table"]["normal"], P["table"]["d"]
    tz = (-float(d) - n[0] * wx - n[1] * wy) / n[2]
    psi = float((P.get("geometry") or {}).get("approach_yaw_deg") or 0.0)
    xw_act, yw_act = TR.hand_frame_grasp(bx, by, wx, wy, psi)
    yw_act = YSIGN * yw_act          # 左臂镜像：换算回右臂约定再比计划值（与 task_run 一致）
    print("侧入后按实测关节 FK：X_w=%.1f（窗口 185~235）  Y_w=%.1f（代码窗口 8~55；仿真验证过 25~55）  zt=%.1f（65~105）"
          "  ψ=%.0f°" % (xw_act, yw_act, wz - tz, psi))
    Tc = tr.arm.se3(P["waypoint_tcp"]["grasp"])         # 规划期望 TCP 位姿（取整到 0.1 µm/0.0001°）
    Tm = tr.arm.fk(q_m)                                 # 实测 TCP（同样的下垂作用在校正后的指令上）
    e = float(np.linalg.norm(Tm[:3, 3] - Tc[:3, 3]) * 1000.0)
    print("侧入后实测 TCP vs 规划期望 TCP：%0.1f mm（姿态差 %.2f°）" % (e, TR.rot_deg(Tm[:3, :3].T @ Tc[:3, :3])))
if P.get("runtime_correction"):
    print("运行时校正量：%s" % P["runtime_correction"])
bad = (not done) or (not ok) or acc != len(allsegs) or bool(sim.rejected)
print("\n结论：%s" % ("执行器在模拟保持器上走完全程" if not bad else "有问题"))
sys.exit(1 if bad else 0)
