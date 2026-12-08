# -*- coding: utf-8 -*-
"""只读：升降高度 / FSM / 升降抱闸 实时显示与记录。纯 DataReader，不创建任何 writer，不发 RPC。

用法
  实时单行显示（现场看数松手用）：
      ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ro_height_watch.py
  后台记录 + 升高完成自动退出：
      ... ro_height_watch.py --quiet --done-when-raised --seconds 1500 --log ~/atom_ctrl/logs/height_xxx.csv

显示格式（固定宽度，\r 原地刷新，任何终端都可用）：
  20:31:05  FSM=  1  高度  493.6 mm (Δ  +0.0, 峰值 493.6)  升降 0/3 LOCKED  上肢 17/17  报码 无

--done-when-raised 退出条件：见过 FSM 100/301 之后，连续 5 s 满足 FSM=1、升降 0/3、高度 ≥ --target-min。
退出码：0=完成；4=超时。
"""
import argparse
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
os.environ["CYCLONEDDS_URI"] = (
    '<CycloneDDS><Domain Id="0"><General><Interfaces>'
    '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
    '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
    '<MaxMessageSize>65500B</MaxMessageSize>'
    '<DontRoute>true</DontRoute></General>'
    '<Discovery><EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints></Discovery>'
    '</Domain></CycloneDDS>')

from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from dobot_atom.msg import dds_

ap = argparse.ArgumentParser()
ap.add_argument("--hz", type=float, default=5.0)
ap.add_argument("--seconds", type=float, default=0.0, help="0=一直运行到 Ctrl+C")
ap.add_argument("--log", default=None, help="CSV 追加记录：t,fsm,height_mm,lift_en,upper_en,bad")
ap.add_argument("--quiet", action="store_true", help="不打印实时行")
ap.add_argument("--done-when-raised", action="store_true")
ap.add_argument("--target-min", type=float, default=515.0)
args = ap.parse_args()

dp = DomainParticipant(0)
r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
r_lo = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
r_nd = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))


def latest(r, n=256):
    xs = [s for s in r.take(n) if s is not None]
    return xs[-1] if xs else None


def hips_mm(lo):
    q0, q1 = float(lo.motor_state[0].q), float(lo.motor_state[1].q)
    return (0.300 * math.cos(q0) + 0.400 * math.cos(q0 + q1)) * 1000.0


stop = {"v": False}
signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("v", True))
signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("v", True))

time.sleep(0.6)
t0 = time.time()
h0 = None
h_peak = float("-inf")
nd_cache = None
fsm = -1
seen_ready = False
ok_since = None
logf = open(args.log, "a") if args.log else None
if logf and os.path.getsize(args.log) == 0:
    logf.write("t,fsm,height_mm,lift_en,upper_en,bad\n")
period = 1.0 / max(1.0, args.hz)
out = sys.stdout
last_line = ""
while not stop["v"]:
    now = time.time()
    lo = latest(r_lo)
    up = latest(r_up)
    nd = latest(r_nd, 32)
    if nd is not None:
        nd_cache = nd
    if up is not None:
        fsm = int(up.fsm_id)
    if lo is None or nd_cache is None:
        time.sleep(period)
        continue
    h = hips_mm(lo)
    if h0 is None:
        h0 = h
    h_peak = max(h_peak, h)
    groups_ = [("lift", list(nd_cache.left_leg[:3])), ("waist", [nd_cache.waist]),
               ("left_arm", list(nd_cache.left_arm)), ("right_arm", list(nd_cache.right_arm)),
               ("head", list(nd_cache.head))]
    lift_en = sum(1 for _, g in groups_ if _ == "lift" for a in g if int(a.servo_state) == 3)
    upper_en = sum(1 for n_, g in groups_ if n_ != "lift" for a in g if int(a.servo_state) == 3)
    bad = sum(1 for _, g in groups_ for a in g
              if int(a.error_code) or int(a.pos_err_code) or int(a.vel_err_code) or int(a.torque_err_code))
    if logf:
        logf.write("%.3f,%d,%.2f,%d,%d,%d\n" % (now - t0, fsm, h, lift_en, upper_en, bad))
        logf.flush()

    if not args.quiet:
        line = "%s  FSM=%3d  高度 %6.1f mm (Δ %+5.1f, 峰值 %6.1f)  升降 %d/3 %-8s  上肢 %2d/17  报码 %s  " % (
            time.strftime("%H:%M:%S"), fsm, h, h - h0, h_peak, lift_en,
            "LOCKED" if lift_en == 0 else "RELEASED", upper_en, "无" if bad == 0 else str(bad))
        pad = max(0, len(last_line) - len(line))
        out.write("\r" + line + " " * pad)
        out.flush()
        last_line = line

    if args.done_when_raised:
        if fsm in (100, 101, 102, 301):
            seen_ready = True
        if seen_ready and fsm == 1 and lift_en == 0 and h >= args.target_min and bad == 0:
            ok_since = ok_since or now
            if now - ok_since >= 5.0:
                msg = "DONE 高度 %.1f mm（峰值 %.1f，起始 %.1f）FSM=1 升降 0/3 LOCKED 报码 无" % (h, h_peak, h0)
                print(("" if args.quiet else "\n") + msg, flush=True)
                if logf:
                    logf.write("# %s\n" % msg)
                if logf:
                    logf.close()
                sys.exit(0)
        else:
            ok_since = None
    if args.seconds and now - t0 >= args.seconds:
        print(("" if args.quiet else "\n") + "TIMEOUT 高度 %.1f mm（峰值 %.1f，起始 %.1f）" % (h, h_peak, h0), flush=True)
        if logf:
            logf.close()
        sys.exit(4)
    time.sleep(period)

print("" if args.quiet else "\n" + "结束", flush=True)
if logf:
    logf.close()
