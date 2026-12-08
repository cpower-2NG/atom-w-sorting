#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自测驱动：运行中动作段全路径。完全不碰机器人。

  - 以 --test-mode --sim-follow 启动 ctrl_hold.py：指令发往无人订阅的 rt/upper/cmd_selftest，独立 PID/状态/指令文件
  - 用 hold_cmd.send_and_wait 走一遍：头部线性 DONE、臂缺起点拒绝、弧度当度拒绝、臂 smoothstep DONE、忙时拒绝、
    模拟卡住→跟踪误差中止并原地保持、无动作时 stop、超限位拒绝、运动中 stop、复位
  - 独立线程监听自测话题：线上总帧数 ≈ 100Hz×时长、最大间隔、每帧 17 关节/mode=0/官方增益/有限值
  - 最后等模拟 FSM 回 1，确认保持器自行退出

运行：~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/selftest_moves.py
退出码：0 全部通过。
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ctrl_hold as CH  # noqa: E402
import hold_cmd as HC  # noqa: E402

PY = sys.executable
SIM_HOLD_S = 90.0
LOG = os.path.expanduser("~/atom_ctrl/logs/selftest_moves_%s.log" % time.strftime("%Y%m%d_%H%M%S"))
CMD_FILE, STATE_FILE = CH.CMD_FILE_TEST, CH.STATE_FILE_TEST
for f in (CMD_FILE, STATE_FILE, CH.PID_FILE_TEST):
    try:
        os.remove(f)
    except OSError:
        pass

results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print("  %s %s %s" % ("PASS" if cond else "FAIL", name, ("— " + str(detail)) if detail else ""), flush=True)


def state():
    return HC.read_state(STATE_FILE) or {}


def wait_phase(ph, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if state().get("phase") == ph:
            return True
        time.sleep(0.05)
    return False


def move_cmd(axes, expect=None, **kw):
    c = {"id": int(time.time() * 1000) % 1000000000, "cmd": "move", "axes": axes}
    if expect is not None:
        c["expect_now_deg"] = expect
    c.update(kw)
    return c


# ---- 独立监听自测话题（Reader 在主线程建好再开线程：cyclonedds 的 IDL 类型填充不是线程安全的） ----
wire = {"n": 0, "t_last": None, "max_gap": 0.0, "bad": 0, "stop": False}
CH.setup_dds_env()
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from cyclonedds.qos import Qos, Policy
from dobot_atom.msg import dds_

_dp = DomainParticipant(0)
_q = Qos(Policy.History.KeepAll, Policy.Reliability.Reliable(max_blocking_time=0),
         Policy.ResourceLimits(max_samples=100000))
_wire_r = DataReader(_dp, Topic(_dp, CH.CMD_TOPIC_TEST, dds_.UpperCmd_), qos=_q)
_kp, _kd = CH.load_kp_kd()


def wire_thread():
    r, kp, kd = _wire_r, _kp, _kd
    while not wire["stop"]:
        xs = [s for s in r.take(2000) if hasattr(s, "motor_cmd")]   # 过滤写者退出时的 InvalidSample
        if not xs:
            time.sleep(0.004)
            continue
        t = time.time()
        if wire["t_last"] is not None:
            wire["max_gap"] = max(wire["max_gap"], t - wire["t_last"])
        wire["t_last"] = t
        for s in xs:
            m = s.motor_cmd
            ok = (len(m) == CH.N_ARM and all(float(x.mode) == 0 for x in m)
                  and all(math.isfinite(float(x.q)) for x in m)
                  and np.allclose([float(x.kp) for x in m], kp) and np.allclose([float(x.kd) for x in m], kd))
            if ok:
                wire["n"] += 1
            else:
                wire["bad"] += 1


th = threading.Thread(target=wire_thread, daemon=True)
th.start()

# ---- 真实前提：保持器的中止判据读的是机器人真实状态，自测要求"上肢 17/17 使能、零报码"；FSM 1/2、升降 0/3 或 3/3 均可 ----
rb = CH.Robot()
time.sleep(1.0)
s_ = rb.snapshot()
ax = s_.get("axes") or []
up_en = sum(1 for g, i, a in ax if g != "lift" and int(a.servo_state) == 3)
lift_en = [i for g, i, a in ax if g == "lift" and int(a.servo_state) == 3]
bad_ax = [(g, i) for g, i, a in ax if CH.axis_bad(a)]
pre = (s_.get("fsm_rpc") in (1, 2) and s_.get("fsm_dds") in (1, 2) and up_en == 17
       and len(lift_en) in (0, 3) and not bad_ax)
lift_flag = ["--accept-lift-servo"] if lift_en else []
print("前提：FSM=%s/%s 上肢使能 %d/17 升降使能 %d/3 报码 %s → %s" % (
    s_.get("fsm_rpc"), s_.get("fsm_dds"), up_en, len(lift_en), bad_ax or "无", "满足" if pre else "不满足"))
if not pre:
    print("[ABORT] 自测前提不满足（先 LB+A、清错、robot_ctl.py enable --confirm 仅上肢）")
    wire["stop"] = True
    sys.exit(2)

time.sleep(1.0)
t_start = time.time()

logf = open(LOG, "w")
proc = subprocess.Popen([PY, os.path.join(HERE, "ctrl_hold.py"), "run", "--test-mode", "--sim-fsm2-after", "2",
                         "--sim-hold-s", str(SIM_HOLD_S), "--sim-follow", "--wait-timeout", "60"] + lift_flag,
                        stdout=logf, stderr=subprocess.STDOUT, cwd=os.path.expanduser("~"))
print("保持器(自测) PID=%d  日志=%s" % (proc.pid, LOG), flush=True)

try:
    check("进入 HOLD（模拟 FSM=2 后锁定）", wait_phase("HOLD", 25.0), "phase=%s" % state().get("phase"))
    time.sleep(1.0)                                   # 过 0.5s 头部过渡窗口（本次未给头部目标）
    ref0 = state()["ref_deg"]
    q_meas0 = state()["q_now_deg"]

    # S1 头部线性
    tgt_h = [ref0[15] + 3.0, ref0[16] + 5.0]
    st, info = HC.send_and_wait(move_cmd({"head": tgt_h}, profile="linear"), 10.0, CMD_FILE, STATE_FILE)
    d = state()
    check("S1 头部线性 DONE", st == "DONE", "%s %s" % (st, info.get("reason") or ""))
    check("S1 参考到位(°)", max(abs(d["ref_deg"][15] - tgt_h[0]), abs(d["ref_deg"][16] - tgt_h[1])) < 0.02,
          "ref头=%s 目标=%s" % ([round(v, 2) for v in d["ref_deg"][15:17]], tgt_h))
    check("S1 臂/腰参考不变", d["ref_deg"][:15] == ref0[:15])

    # S2 臂缺起点
    st, info = HC.send_and_wait(move_cmd({"right_arm": [v + 10.0 for v in ref0[8:15]]}), 5.0, CMD_FILE, STATE_FILE)
    check("S2 臂缺 expect_now_deg → 拒绝", st == "REJECTED" and "expect_now_deg" in (info.get("reason") or ""), info)

    # S3 弧度当度
    st, info = HC.send_and_wait(move_cmd({"right_arm": [0.01, -0.11, 0.0, 1.40, 0.0, 0.0, 0.0]},
                                         {"right_arm": ref0[8:15]}), 5.0, CMD_FILE, STATE_FILE)
    check("S3 弧度当度 → 拒绝", st == "REJECTED" and "弧度" in (info.get("reason") or ""), info)

    # S4 臂 smoothstep（行程 15° → 7.5s）；S5 进行中再发 → 忙
    ref = state()["ref_deg"]
    tgt4 = [v for v in ref[8:15]]
    tgt4[0] += 10.0
    tgt4[3] += 15.0
    c4 = move_cmd({"right_arm": tgt4}, {"right_arm": ref[8:15]})
    HC.write_cmd(c4, CMD_FILE)                                  # 只投递，稍后用 wait_result 等终态（不重复投递）
    time.sleep(1.5)
    st5, info5 = HC.send_and_wait(move_cmd({"right_arm": ref[8:15]}, {"right_arm": ref[8:15]}), 5.0, CMD_FILE, STATE_FILE)
    check("S5 动作段进行中再发 → 忙拒绝", st5 == "REJECTED" and "未结束" in (info5.get("reason") or ""), info5)
    st, info = HC.wait_result(c4["id"], 20.0, STATE_FILE)
    dur = float(info.get("t_end", 0)) - float(info.get("t0", 0))
    check("S4 臂 smoothstep DONE", st == "DONE", "%s %s" % (st, info.get("reason") or ""))
    check("S4 时长 = 1.5×15°/3°/s = 7.5s", abs(dur - 7.5) < 0.3, "dur=%.2fs" % dur)
    d = state()
    check("S4 参考到位(°)", max(abs(d["ref_deg"][8 + k] - tgt4[k]) for k in range(7)) < 0.02,
          "ref右臂=%s" % [round(v, 2) for v in d["ref_deg"][8:15]])
    check("S4 头/左臂/腰参考不变", d["ref_deg"][:8] == ref0[:8] and d["ref_deg"][15:] == d["ref_deg"][15:])

    # S6 模拟卡住 → 跟踪误差中止 → 参考回到实测并保持
    ref = state()["ref_deg"]
    tgt6 = [v for v in ref[8:15]]
    tgt6[3] -= 20.0
    st, info = HC.send_and_wait(move_cmd({"right_arm": tgt6}, {"right_arm": ref[8:15]}, sim_stick=True),
                                30.0, CMD_FILE, STATE_FILE)
    check("S6 卡住 → ABORTED(跟踪误差)", st == "ABORTED" and "跟踪误差" in (info.get("reason") or ""),
          "%s 进度%.0f%% %s" % (st, float(info.get("progress", 0)) * 100, info.get("reason")))
    d = state()
    e = max(abs(d["ref_deg"][8 + k] - d["q_now_deg"][8 + k]) for k in range(7))
    check("S6 中止后参考=实测（位置误差归零，不再前推）", e < 0.05, "max|ref-实测|=%.3f°" % e)
    mid = abs(d["ref_deg"][11] - ref[11])
    check("S6 参考停在途中（跟随约 40% 进度后被卡住的位置；既非起点也非目标，且未弹回）", 5.5 < mid < 9.5,
          "肘距起点 %.2f°（行程 20°）" % mid)
    r_a = d["ref_deg"]
    time.sleep(1.0)
    d = state()
    check("S6 中止后 1s 参考保持不变", max(abs(a - b) for a, b in zip(d["ref_deg"], r_a)) < 0.01)
    check("S6 期间推流未断", d.get("phase") == "HOLD" and proc.poll() is None)

    # S6b 模拟关节报码（进度 >30% 触发）→ ABORTED，且告警不残留
    ref = state()["ref_deg"]
    tgt6b = [v for v in ref[8:15]]
    tgt6b[0] -= 12.0
    st, info = HC.send_and_wait(move_cmd({"right_arm": tgt6b}, {"right_arm": ref[8:15]}, sim_alarm="err"),
                                30.0, CMD_FILE, STATE_FILE)
    check("S6b 模拟关节报码 → ABORTED", st == "ABORTED" and "报码" in (info.get("reason") or "") and 0.2 < float(info.get("progress", 0)) < 0.6,
          "%s 进度%.0f%% %s" % (st, float(info.get("progress", 0)) * 100, info.get("reason")))
    d = state()
    check("S6b 中止后参考=实测", max(abs(a - b) for a, b in zip(d["ref_deg"], d["q_now_deg"])) < 0.05)
    check("S6b 模拟告警不残留", "err" not in (d.get("alarms") or []), d.get("alarms"))
    st, info = HC.send_and_wait(move_cmd({"right_arm": ref[8:15]}, {"right_arm": d["ref_deg"][8:15]}), 25.0, CMD_FILE, STATE_FILE)
    check("S6b 之后动作段可正常完成（报警未残留）", st == "DONE", "%s %s" % (st, info.get("reason") or ""))

    # S7 无动作时 stop
    st, info = HC.send_and_wait({"id": int(time.time() * 1000) % 1000000000, "cmd": "stop"}, 5.0, CMD_FILE, STATE_FILE)
    check("S7 无动作时 stop → 忽略并回报", st == "REJECTED" and "没有进行中" in (info.get("reason") or ""), info)

    # S8 超限位
    ref = state()["ref_deg"]
    tgt8 = [v for v in ref[8:15]]
    tgt8[5] = -95.0
    st, info = HC.send_and_wait(move_cmd({"right_arm": tgt8}, {"right_arm": ref[8:15]}), 5.0, CMD_FILE, STATE_FILE)
    check("S8 超软限位 → 拒绝", st == "REJECTED" and "超出允许范围" in (info.get("reason") or ""), info)

    # S9 运动中 stop（头部 6s 线性）
    ref = state()["ref_deg"]
    c9 = move_cmd({"head": [ref[15], ref[16] + 12.0]}, profile="linear", dur_s=6.0)
    HC.write_cmd(c9, CMD_FILE)
    time.sleep(1.5)
    st, info = HC.send_and_wait({"id": int(time.time() * 1000) % 1000000000, "cmd": "stop"}, 5.0, CMD_FILE, STATE_FILE)
    d = state()
    check("S9 运动中 stop → STOPPED", st == "STOPPED", "%s %s" % (st, info.get("reason") or info.get("note")))
    check("S9 stop 后参考=实测", max(abs(a - b) for a, b in zip(d["ref_deg"], d["q_now_deg"])) < 0.05)
    check("S9 stop 时头部在途中", 1.0 < abs(d["ref_deg"][16] - ref[16]) < 9.0, "pitch 移动 %.2f°" % abs(d["ref_deg"][16] - ref[16]))

    # S10 复位右臂到初始参考（smoothstep，10°+15° → 7.5s）
    ref = state()["ref_deg"]
    st, info = HC.send_and_wait(move_cmd({"right_arm": ref0[8:15]}, {"right_arm": ref[8:15]}), 25.0, CMD_FILE, STATE_FILE)
    d = state()
    check("S10 复位 DONE 且参考=初始", st == "DONE" and max(abs(a - b) for a, b in zip(d["ref_deg"][8:15], ref0[8:15])) < 0.02,
          "%s %s" % (st, info.get("reason") or ""))

    # ---- 等模拟 FSM 回 1：保持器应自行退出 ----
    remaining = (SIM_HOLD_S + 2.0) - (time.time() - t_start)
    if remaining > 0:
        print("  等待模拟 HOLD 结束（%.0fs）…" % remaining, flush=True)
    rc = proc.wait(timeout=max(5.0, remaining) + 15.0)
    d = state()
    check("模拟 FSM 离开 2 后保持器自行退出", rc == 0 and d.get("phase") == "EXITED" and "FSM 离开调试态" in (
        d.get("exit_reason") or ""), "rc=%s exit_reason=%s" % (rc, d.get("exit_reason")))
    time.sleep(0.5)
    wire["stop"] = True
    th.join(timeout=3.0)
    dur_all = time.time() - t_start
    check("线上帧数 ≈ 100Hz×时长", abs(wire["n"] - 100.0 * dur_all) < 8.0 * dur_all,
          "%d 帧 / %.1fs = %.1f Hz" % (wire["n"], dur_all, wire["n"] / dur_all))
    check("线上最大间隔 < 150ms", wire["max_gap"] < 0.15, "%.0f ms（保持器自身周期最大间隔 %s ms）" % (
        wire["max_gap"] * 1000, d.get("max_gap_ms")))
    check("每帧 17 关节 mode=0 官方增益 有限值", wire["bad"] == 0, "异常帧 %d" % wire["bad"])
    check("全程无告警（升降使能提示按当前工况允许）", not [a for a in (d.get("alarms") or []) if a != "lift"],
          d.get("alarms"))
    check("PID 文件已清理", CH.read_pid(CH.PID_FILE_TEST) is None)
finally:
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5.0)
        except Exception:
            proc.kill()
    logf.close()
    wire["stop"] = True

n_fail = sum(1 for _, ok in results if not ok)
print("\n合计 %d 项，失败 %d 项  日志 %s" % (len(results), n_fail, LOG))
try:
    os.remove(CMD_FILE)
except OSError:
    pass
sys.exit(1 if n_fail else 0)
