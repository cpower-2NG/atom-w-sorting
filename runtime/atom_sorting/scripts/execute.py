# -*- coding: utf-8 -*-
"""ATOM-W 抓取执行器 —— 默认完全锁定

!!! 安全 !!!
本模块默认 ALLOW_MOTION = False，且要求三重条件同时满足才会下发指令：
    1. 源码里 ALLOW_MOTION 手工改成 True
    2. 运行时传 --i-have-authorization
    3. 机器人处于 FSM=2 调试态，且所有关节已使能、无 limit_err 报警

目前第 1 条就是 False，所以这个脚本跑起来只会打印计划，不会动。

下发路径：rt/upper/cmd (UpperCmd_ -> 17 x MotorCmd_)，S-curve 插值 100Hz
  索引: [0]=腰 [1..7]=左臂 [8..14]=右臂 [15,16]=头

用法：
    python execute.py --plan-plan.json --dry              # 只打印
    python execute.py --plan plan.json --i-have-authorization   # 真要动（未授权时）
"""
from __future__ import annotations
import argparse
import json
import math
import os
import sys
import time

import numpy as np

ALLOW_MOTION = False          # ← 硬开关，必须人工改 + 运行参数双确认

DDS_DIR = os.path.expanduser("~/atom_sorting/atom_skill/dds")
CYCLONEDDS_URI = ('<CycloneDDS><Domain Id="0"><General><Interfaces>'
                  '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
                  '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
                  '<MaxMessageSize>65500B</MaxMessageSize>'
                  '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')

# 与 motion_backend.py 一致的增益
KP = [200.0] + [300.0, 300.0, 300.0, 200.0, 200.0, 200.0, 200.0] * 2 + [100.0, 100.0]
KD = [8.0] + [15.0, 15.0, 15.0, 8.0, 8.0, 8.0, 8.0] * 2 + [5.0, 5.0]

MAX_VEL_DEG_S = 45.0          # 关节速度上限
MAX_ACCEL_DEG_S2 = 90.0


def connect_dds(with_writer: bool):
    sys.path.insert(0, DDS_DIR)
    os.environ["CYCLONEDDS_URI"] = CYCLONEDDS_URI
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.sub import DataReader
    from dobot_atom.msg import dds_

    dp = DomainParticipant(0)
    readers = {
        "upper": DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_)),
        "nodes": DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_)),
    }
    writer = None
    if with_writer:
        from cyclonedds.pub import DataWriter
        writer = DataWriter(dp, Topic(dp, "rt/upper/cmd", dds_.UpperCmd_))
    return dp, readers, writer, dds_


def read_q17(readers, dds_, wait_s=0.8):
    """读当前 17 维关节角 (rad) + FSM。纯只读。"""
    time.sleep(wait_s)
    ups = [s for s in readers["upper"].take(64) if s]
    if not ups:
        raise RuntimeError("没有 rt/upper/state 数据")
    up = ups[-1]
    q = np.array([float(m.q) for m in up.motor_state[:17]], dtype=float)
    nodes = [s for s in readers["nodes"].take(16) if s]
    return q, int(up.fsm_id), (nodes[-1] if nodes else None)


def preflight(readers, dds_):
    """下发前安全检查。任一不满足即拒绝。"""
    q, fsm, nodes = read_q17(readers, dds_)
    problems = []
    if fsm != 2:
        problems.append("FSM=%d，必须是 2(调试态)" % fsm)
    if nodes is not None:
        for part in ("waist", "left_arm", "right_arm", "head"):
            n = getattr(nodes, part, None)
            if n is None:
                continue
            en = int(getattr(n, "enabled_num", getattr(n, "enabled", -1)))
            tot = int(getattr(n, "total_num", getattr(n, "total", -1)))
            if tot > 0 and en != tot:
                problems.append("%s 使能不全 (%d/%d)" % (part, en, tot))
            le = getattr(n, "limit_err", None) or []
            if le:
                problems.append("%s limit_err=%s" % (part, list(le)))
    return q, fsm, problems


def s_curve_stream(writer, dds_, q_start, q_target, speed_scale=0.25, hz=100.0):
    """S-curve 平滑插值下发。返回耗时秒数。"""
    q_start = np.asarray(q_start, float)
    q_target = np.asarray(q_target, float)
    delta = q_target - q_start
    max_d = float(np.max(np.abs(delta))) if delta.size else 0.0
    if max_d < 1e-6:
        return 0.0

    vmax = math.radians(MAX_VEL_DEG_S) * max(0.05, min(1.0, speed_scale))
    dur = max(0.4, max_d / max(0.02, vmax * 0.5))
    steps = max(20, int(dur * hz))
    dt = 1.0 / hz

    MotorCmd_ = dds_.MotorCmd_
    UpperCmd_ = dds_.UpperCmd_
    t0 = time.time()
    for k in range(1, steps + 1):
        t = k / float(steps)
        s = t * t * (3.0 - 2.0 * t)          # smoothstep
        q_cmd = q_start + delta * s
        cmds = [MotorCmd_(mode=0, q=float(q_cmd[i]), dq=0.0, tau=0.0,
                          kp=KP[i], kd=KD[i]) for i in range(17)]
        writer.write(UpperCmd_(motor_cmd=cmds))
        time.sleep(dt)
    return time.time() - t0


def load_plan(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", required=True, help="pipeline.py --json 输出的计划文件")
    ap.add_argument("--i-have-authorization", action="store_true",
                    help="确认已获得人工授权，允许下发运动指令")
    ap.add_argument("--dry", action="store_true", help="强制只读，忽略授权参数")
    ap.add_argument("--speed", type=float, default=0.20, help="速度比例 0.05~0.5")
    ap.add_argument("--arm", choices=["left", "right"], help="只执行某一侧")
    args = ap.parse_args()

    plan = load_plan(args.plan)

    will_move = (ALLOW_MOTION and args.i_have_authorization and not args.dry)
    print("=" * 74)
    print("执行器模式:", ">>> 会下发运动指令 <<<" if will_move else "只读（不会动）")
    print("=" * 74)
    if not will_move:
        if not ALLOW_MOTION:
            print("原因: 源码 ALLOW_MOTION=False（硬锁）")
        elif args.dry:
            print("原因: 指定了 --dry")
        else:
            print("原因: 缺少 --i-have-authorization")

    dp, readers, writer, dds_ = connect_dds(with_writer=will_move)

    q, fsm, problems = preflight(readers, dds_)
    print("\n当前 FSM=%d" % fsm)
    print("腰=%.2f° 左臂=%s 右臂=%s 头=%s" % (
        math.degrees(q[0]), np.round(np.degrees(q[1:8]), 1).tolist(),
        np.round(np.degrees(q[8:15]), 1).tolist(), np.round(np.degrees(q[15:17]), 1).tolist()))
    if problems:
        print("\n!! 安全检查未通过:")
        for p in problems:
            print("   -", p)
        if will_move:
            print("\n拒绝下发。")
            return 2
    else:
        print("安全检查: 通过")

    # 逐阶段打印（或执行）
    targets = plan.get("targets", []) if isinstance(plan, dict) else plan
    for t in targets:
        arm = t.get("arm", "")
        if args.arm and args.arm not in arm:
            continue
        print("\n--- %s  %s ---" % (t.get("cls", "?"), arm))
        stages = t.get("plan", {}).get("stages", t.get("stages", {}))
        for name, s in stages.items():
            if not s.get("ok") or not s.get("q_deg"):
                print("  %-13s 跳过（无解）" % name)
                continue
            q_target = np.array(q, dtype=float)
            off = 1 if arm.startswith("left") else 8
            q_target[off:off + 7] = np.radians(s["q_deg"])
            print("  %-13s -> 臂关节 %s deg" % (name, np.round(s["q_deg"], 2).tolist()))
            if will_move:
                dur = s_curve_stream(writer, dds_, q, q_target, speed_scale=args.speed)
                print("               已下发，耗时 %.2fs" % dur)
                q = q_target
                time.sleep(0.3)

    if not will_move:
        print("\n" + "=" * 74)
        print("全程只读：未创建 DataWriter，未使能，未下发任何指令。")
        print("=" * 74)
    return 0


if __name__ == "__main__":
    sys.exit(main())
