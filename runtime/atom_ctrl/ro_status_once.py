# -*- coding: utf-8 -*-
"""只读一次性状态快照：FSM、各部使能/报码、升降高度与抱闸、上肢关节角、手状态、rt/upper/cmd 与 rt/hands/cmd 指令流量。
纯 DataReader，不创建任何 writer，不发 RPC。用法：
    ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ro_status_once.py [--seconds 3]
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
os.environ["CYCLONEDDS_URI"] = (
    '<CycloneDDS><Domain Id="0"><General><Interfaces>'
    '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
    '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
    '<MaxMessageSize>65500B</MaxMessageSize><DontRoute>true</DontRoute></General>'
    '<Discovery><EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints></Discovery>'
    '</Domain></CycloneDDS>')

from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
from dobot_atom.msg import dds_

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=3.0)
args = ap.parse_args()

dp = DomainParticipant(0)
r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
r_lo = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
r_nd = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
r_ha = DataReader(dp, Topic(dp, "rt/hands/state", dds_.HandsState_))
c_up = DataReader(dp, Topic(dp, "rt/upper/cmd", dds_.UpperCmd_))
c_ha = DataReader(dp, Topic(dp, "rt/hands/cmd", dds_.HandsCmd_))
pub_r = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)


def ok(s):
    return s is not None and type(s).__name__ != "InvalidSample"


def latest(r, n=256):
    xs = [s for s in r.take(n) if ok(s)]
    return xs[-1] if xs else None


def hips_mm(lo):
    q0, q1 = float(lo.motor_state[0].q), float(lo.motor_state[1].q)
    return (0.300 * math.cos(q0) + 0.400 * math.cos(q0 + q1)) * 1000.0


def part_line(name, lst):
    en = sum(1 for a in lst if int(a.servo_state) == 3)
    bad = [i for i, a in enumerate(lst) if int(a.error_code) or int(a.pos_err_code) or int(a.vel_err_code) or int(a.torque_err_code)]
    return en, len(lst), bad


time.sleep(0.8)
n_up = n_ha = 0
t0 = time.time()
while time.time() - t0 < args.seconds:
    n_up += len([s for s in c_up.take(4096) if ok(s)])
    n_ha += len([s for s in c_ha.take(4096) if ok(s)])
    time.sleep(0.02)
dt = time.time() - t0
up, lo, nd, ha = latest(r_up), latest(r_lo), latest(r_nd, 32), latest(r_ha)
n_w = sum(1 for p in pub_r.take(512) if ok(p) and getattr(p, "topic_name", None) == "rt/upper/cmd")
n_wH = sum(1 for p in pub_r.take(512) if ok(p) and getattr(p, "topic_name", None) == "rt/hands/cmd")

print("时间 %s" % time.strftime("%H:%M:%S"))
if up is None:
    print("读不到 rt/upper/state")
else:
    fsm = int(up.fsm_id)
    label = {0: "零力矩", 1: "阻尼", 2: "调试", 3: "诊断", 100: "就绪", 301: "运动"}.get(fsm, "?")
    q = [math.degrees(float(m.q)) for m in up.motor_state[:17]]
    print("FSM = %d（%s）  is_upper_control = %s" % (fsm, label, bool(up.is_upper_control)))
    print("上肢实测(°) 腰=%.2f  头=[%.2f, %.2f]" % (q[0], q[15], q[16]))
    print("            左臂=%s" % [round(v, 2) for v in q[1:8]])
    print("            右臂=%s" % [round(v, 2) for v in q[8:15]])
if nd is not None:
    for name, lst in (("腰", [nd.waist]), ("左臂", list(nd.left_arm)), ("右臂", list(nd.right_arm)), ("头", list(nd.head)),
                      ("升降", list(nd.left_leg[:3]))):
        e, t, bad = part_line(name, lst)
        print("  %-4s 使能 %d/%d  报码 %s" % (name, e, t, bad or "无"))
if lo is not None:
    print("升降高度 %.1f mm  升降关节(°)=%s" % (hips_mm(lo), [round(math.degrees(float(lo.motor_state[i].q)), 2) for i in range(3)]))
else:
    print("读不到 rt/lower/state")
if ha is not None:
    print("手状态(°) 右=%s  左=%s" % ([round(math.degrees(float(h.q)), 1) for h in ha.hands[:6]],
                                  [round(math.degrees(float(h.q)), 1) for h in ha.hands[6:]]))
else:
    print("读不到 rt/hands/state")
print("rt/upper/cmd：发布者 %d 个，%.0fs 内 %d 条（约 %.0f Hz）" % (n_w, dt, n_up, n_up / dt))
print("rt/hands/cmd ：发布者 %d 个，%.0fs 内 %d 条（约 %.0f Hz）" % (n_wH, dt, n_ha, n_ha / dt))
