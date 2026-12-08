# -*- coding: utf-8 -*-
"""只读：手柄按键诊断。监听 PC1 侧指令话题是否有新样本 + FSM/升降使能变化，判断"LT+RT 没反应"卡在哪一环。

纯 DataReader，不创建任何 writer，不发 RPC。
  rt/set/fsm/id   有样本、FSM 没变  → PC1 收到了切态指令但拒绝（前提条件问题）
  rt/set/fsm/id   无样本            → 手柄/PC1 没有发出指令（按键方式、手柄连接、控制权模式）
用法：python ro_handle_watch.py --seconds 240 --log ~/atom_ctrl/logs/handle_watch_xxx.txt
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
os.environ["CYCLONEDDS_URI"] = (
    '<CycloneDDS><Domain Id="0"><General><Interfaces>'
    '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
    '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
    '<MaxMessageSize>65500B</MaxMessageSize>'
    '<DontRoute>true</DontRoute></General>'
    '<Discovery><EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints>'
    '</Discovery></Domain></CycloneDDS>')

from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from cyclonedds.qos import Qos, Policy
from dobot_atom.msg import dds_

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=240.0)
ap.add_argument("--log", default=None)
args = ap.parse_args()

dp = DomainParticipant(0)
keep_all = Qos(Policy.History.KeepAll, Policy.Reliability.Reliable(max_blocking_time=0),
               Policy.Durability.Volatile, Policy.ResourceLimits(max_samples=10000))
CMD = ("rt/set/fsm/id", "rt/enable/motors", "rt/clear/errors", "rt/lower/cmd", "rt/hands/cmd")
r_cmd = {t: DataReader(dp, Topic(dp, t, getattr(dds_, t.split("/")[-1].replace("set/fsm/id", "SetFsmId_")
                                                              .replace("enable/motors", "EnableMotors_")
                                                              .replace("clear/errors", "ClearErrors_")
                                                              .replace("lower/cmd", "LowerCmd_")
                                                              .replace("hands/cmd", "HandsCmd_"))), qos=keep_all)
         for t in CMD}
r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
r_nd = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
out = open(args.log, "a") if args.log else sys.stdout


def P(msg):
    line = "%s  %s" % (time.strftime("%H:%M:%S"), msg)
    print(line, flush=True)
    if out is not sys.stdout:
        out.write(line + "\n")
        out.flush()


def attrs(s):
    return {a: getattr(s, a) for a in dir(s) if not a.startswith("_")
            and not callable(getattr(s, a)) and a != "sample_info"}


def latest(r, n=64):
    xs = [s for s in r.take(n) if s is not None]
    return xs[-1] if xs else None


time.sleep(0.8)
# 开场先把话题上"存量"样本清掉（只读 take，不写）
for t, r in r_cmd.items():
    old = [s for s in r.take(10000) if s is not None]
    P("[init] %s 存量样本 %d 个（已读走，后续只报新样本）" % (t, len(old)))
    if old:
        P("       最后一个存量: %s" % attrs(old[-1]))

u = latest(r_up)
last = (int(u.fsm_id), bool(u.is_upper_control)) if u else None
P("[init] FSM=%s is_upper_control=%s  监听 %.0fs —— 现在可以按手柄" % (last[0], last[1], args.seconds))
t0 = time.time()
n_cmd = 0
last_lift = None
while time.time() - t0 < args.seconds:
    for t, r in r_cmd.items():
        for s in [s for s in r.take(200) if s is not None]:
            n_cmd += 1
            P("[CMD样本] %s  %s" % (t, attrs(s)))
    u = latest(r_up)
    if u is not None:
        cur = (int(u.fsm_id), bool(u.is_upper_control))
        if cur != last:
            P("[状态变化] FSM %s→%s  is_upper_control %s→%s" % (last[0], cur[0], last[1], cur[1]))
            last = cur
    nd = latest(r_nd, 32)
    if nd is not None:
        le = sum(1 for a in nd.left_leg[:3] if int(a.servo_state) == 3)
        if le != last_lift:
            if last_lift is not None:
                P("[升降使能变化] %d/3 → %d/3" % (last_lift, le))
            last_lift = le
    time.sleep(0.01)
P("[结束] 共收到指令话题新样本 %d 个；结束状态 FSM=%s is_upper_control=%s 升降使能 %s/3"
  % (n_cmd, last[0], last[1], last_lift))
