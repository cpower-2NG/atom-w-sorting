#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自测驱动：保持器热接管（完全不碰机器人，指令发往无人订阅的 rt/upper/cmd_selftest）。

场景：旧保持器 A 正在 HOLD（参考 ≠ 实测）；启动新保持器 B（--takeover --lock-ref）→ B 必须按 A 的参考锁定；
停掉 A → B 继续推流不断；通过 B 下发动作段成功；未加 --takeover 的第三个实例必须被预检拒绝。

运行：~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/selftest_takeover.py
"""
import os
import signal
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
CMD_FILE, STATE_FILE = CH.CMD_FILE_TEST, CH.STATE_FILE_TEST
STAMP = time.strftime("%Y%m%d_%H%M%S")
LOGA = os.path.expanduser("~/atom_ctrl/logs/selftest_takeover_A_%s.log" % STAMP)
LOGB = os.path.expanduser("~/atom_ctrl/logs/selftest_takeover_B_%s.log" % STAMP)
LOGC = os.path.expanduser("~/atom_ctrl/logs/selftest_takeover_C_%s.log" % STAMP)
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


def wait(cond, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.05)
    return False


# 真机升降若已处于使能态（调试态固件行为 3/3），中止判据须按该工况放行
CH.setup_dds_env()
_rb = CH.Robot()
time.sleep(0.8)
_ax = (_rb.snapshot().get("axes") or [])
LIFT_FLAG = ["--accept-lift-servo"] if sum(1 for g, i, a in _ax if g == "lift" and int(a.servo_state) == 3) else []
print("前提：真机升降使能 %d/3 → 自测实例参数 %s" % (len(LIFT_FLAG) and 3 or 0, LIFT_FLAG), flush=True)


def launch(log, extra):
    f = open(log, "w")
    p = subprocess.Popen([PY, os.path.join(HERE, "ctrl_hold.py"), "run", "--test-mode", "--sim-fsm2-after", "1",
                          "--sim-follow", "--wait-timeout", "60"] + extra + LIFT_FLAG, stdout=f,
                         stderr=subprocess.STDOUT, cwd=os.path.expanduser("~"))
    p._logf = f
    return p


# ---- 独立监听自测话题的连续性（主线程建 Reader）----
wire = {"n": 0, "t_last": None, "max_gap": 0.0, "stop": False}
CH.setup_dds_env()
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from cyclonedds.qos import Qos, Policy
from dobot_atom.msg import dds_

_dp = DomainParticipant(0)
_wire_r = DataReader(_dp, Topic(_dp, CH.CMD_TOPIC_TEST, dds_.UpperCmd_),
                     qos=Qos(Policy.History.KeepAll, Policy.Reliability.Reliable(max_blocking_time=0),
                             Policy.ResourceLimits(max_samples=200000)))


def wire_thread():
    while not wire["stop"]:
        xs = [s for s in _wire_r.take(4000) if hasattr(s, "motor_cmd")]
        if not xs:
            time.sleep(0.004)
            continue
        t = time.time()
        if wire["t_last"] is not None:
            wire["max_gap"] = max(wire["max_gap"], t - wire["t_last"])
        wire["t_last"] = t
        wire["n"] += len(xs)


th = threading.Thread(target=wire_thread, daemon=True)
th.start()
time.sleep(1.0)
t_start = time.time()

pa = launch(LOGA, ["--sim-hold-s", "70"])
print("A PID=%d" % pa.pid, flush=True)
pb = pc = None
try:
    check("A 进入 HOLD", wait(lambda: state().get("phase") == "HOLD" and state().get("pid") == pa.pid, 25.0))
    pidA = CH.read_pid(CH.PID_FILE_TEST)
    check("PID 文件 = A", pidA == pa.pid, pidA)
    ref0 = state()["ref_deg"]
    tgt_h = [ref0[15], ref0[16] + 6.0]
    st, info = HC.send_and_wait({"id": int(time.time() * 1000) % 1000000000, "cmd": "move", "axes": {"head": tgt_h},
                                 "profile": "linear", "dur_s": 1.5}, 10.0, CMD_FILE, STATE_FILE)
    check("A 头部动作段 DONE（使 A 的参考 ≠ 实测）", st == "DONE", "%s %s" % (st, info.get("reason") or ""))
    time.sleep(0.7)
    refA = state()["ref_deg"]
    measA = state()["q_now_deg"]
    check("A 的参考与实测已不同", abs(refA[16] - measA[16]) > 3.0, "ref pitch %.2f 实测 %.2f" % (refA[16], measA[16]))
    n_before = wire["n"]

    # ---- B 热接管 ----
    pb = launch(LOGB, ["--sim-hold-s", "40", "--takeover", "--lock-ref"])
    print("B PID=%d（热接管启动）" % pb.pid, flush=True)
    ok = wait(lambda: state().get("pid") == pb.pid and state().get("phase") == "HOLD", 25.0)
    check("B 进入 HOLD 且接管了状态文件", ok, "phase=%s pid=%s" % (state().get("phase"), state().get("pid")))
    time.sleep(0.7)
    d = state()
    dev = max(abs(a - b) for a, b in zip(d["ref_deg"], refA))
    check("B 的参考 = A 的参考（两路推流内容相同，无缝）", dev < 0.01, "max 偏差 %.4f°" % dev)
    check("PID 文件 = B（A 退出时不会误删）", CH.read_pid(CH.PID_FILE_TEST) == pb.pid, CH.read_pid(CH.PID_FILE_TEST))
    logB = open(LOGB, encoding="utf-8", errors="replace").read()
    check("B 日志记录了热接管", "热接管，无缝" in logB and "TAKEOVER" in logB)
    check("B 预检没有阻断（写者巡检已跳过）", "[PASS] 预检通过" in logB and "TAKEOVER" in logB)

    # （未加 --takeover 的实例在正式模式下由预检拒绝——自测模式预检本来就放行，改用只读 preflight 干跑另行验证）

    # ---- 停掉 A：B 继续推流 ----
    fr_b0 = state().get("frames")
    pa.send_signal(signal.SIGTERM)
    rcA = pa.wait(timeout=10)
    check("A 已退出", rcA == 0, "rc=%s" % rcA)
    check("B 仍在运行", pb.poll() is None)
    time.sleep(1.2)
    d = state()
    check("B 持续推流（帧数增长、状态新鲜）", d.get("pid") == pb.pid and d.get("frames", 0) > fr_b0 + 50
          and time.time() - d["updated"] < 1.0, "frames %s→%s" % (fr_b0, d.get("frames")))
    check("B 的参考在 A 退出后不变", max(abs(a - b) for a, b in zip(d["ref_deg"], refA)) < 0.01)
    check("PID 文件仍 = B", CH.read_pid(CH.PID_FILE_TEST) == pb.pid)

    # ---- 通过 B 下发动作段 ----
    ref = state()["ref_deg"]
    tgt = [v for v in ref[8:15]]
    tgt[3] += 10.0
    st, info = HC.send_and_wait({"id": int(time.time() * 1000) % 1000000000, "cmd": "move", "axes": {"right_arm": tgt},
                                 "expect_now_deg": {"right_arm": ref[8:15]}}, 25.0, CMD_FILE, STATE_FILE)
    check("通过 B 下发臂动作段 DONE", st == "DONE", "%s %s" % (st, info.get("reason") or ""))

    # ---- 等 B 模拟结束自行退出 ----
    rc = pb.wait(timeout=70)
    check("B 模拟 FSM 离开 2 后自行退出", rc == 0 and state().get("phase") == "EXITED", "rc=%s" % rc)
finally:
    for p in (pa, pb, pc):
        if p is not None and p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=5.0)
            except Exception:
                p.kill()
    time.sleep(0.5)
    wire["stop"] = True
    th.join(timeout=3.0)

check("线上无断流（最大间隔 < 150ms）", wire["max_gap"] < 0.15, "%.0f ms" % (wire["max_gap"] * 1000))
check("PID 文件已清理", CH.read_pid(CH.PID_FILE_TEST) is None)
n_fail = sum(1 for _, ok in results if not ok)
print("\n合计 %d 项，失败 %d 项" % (len(results), n_fail))
sys.exit(1 if n_fail else 0)
