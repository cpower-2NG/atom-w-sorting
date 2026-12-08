# -*- coding: utf-8 -*-
"""只读：监听自测话题 rt/upper/cmd_selftest，统计真实线上帧率。不创建 writer。

用 keep-all 历史队列 + 1ms 周期排空，避免默认 keep-last(1) 丢样本。
"""
import os
import statistics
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
from cyclonedds.qos import Qos, Policy
from dobot_atom.msg import dds_

WAIT = float(os.environ.get("WAIT_S", "6"))
TOPIC = os.environ.get("TOPIC", "rt/upper/cmd_selftest")
dp = DomainParticipant(0)
qos = Qos(Policy.History.KeepAll,
          Policy.Reliability.Reliable(max_blocking_time=0),
          Policy.ResourceLimits(max_instances=4, max_samples=400000, max_samples_per_instance=400000))
r = DataReader(dp, Topic(dp, TOPIC, dds_.UpperCmd_), qos=qos)

t_end = time.time() + WAIT
n = 0
batches = []            # (到达时刻, 该批帧数)；take 是破坏性读取，不重复计数
last = None
while time.time() < t_end:
    xs = [s for s in r.take(65536) if s is not None]
    if xs:
        batches.append((time.time(), len(xs)))
        n += len(xs)
        last = xs[-1]
    time.sleep(0.001)

span = (batches[-1][0] - batches[0][0]) if len(batches) > 1 else 0.0
print("[eavesdrop %s] 首帧后 %.2fs 内共 %d 帧 → %.1f Hz（1ms 轮询，keep-all 队列，take 计数）" % (
    TOPIC, span, n, ((n - batches[0][1]) / span) if span > 0 else 0.0))
if len(batches) > 2:
    sizes = [b[1] for b in batches]
    print("  批数 %d | 批大小 min=%d 中位=%d max=%d | 单帧批 %d | ≥3帧的批(≈≥30ms 空档) %d | ≥5帧的批(≈≥50ms 空档) %d" % (
        len(batches), min(sizes), statistics.median(sizes), max(sizes),
        sum(1 for s in sizes if s == 1), sum(1 for s in sizes if s >= 3), sum(1 for s in sizes if s >= 5)))
    t0 = batches[0][0]
    per_sec = {}
    for t, k in batches:
        key = int(t - t0)
        per_sec[key] = per_sec.get(key, 0) + k
    print("  每秒帧数: %s" % [per_sec.get(k, 0) for k in range(int(span) + 1)])
if last is not None:
    print("  最后一帧: mode=%s dq全0=%s tau全0=%s" % (
        sorted({int(m.mode) for m in last.motor_cmd}),
        all(float(m.dq) == 0.0 for m in last.motor_cmd), all(float(m.tau) == 0.0 for m in last.motor_cmd)))
    print("  kp=%s" % [float(m.kp) for m in last.motor_cmd])
    print("  kd=%s" % [float(m.kd) for m in last.motor_cmd])
print("Done. (read-only)")
