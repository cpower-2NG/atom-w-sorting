#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""等待并核验"现场手柄 LT+RT 进调试态"—— 前提是 ctrl_hold.py 保持器已经在推流。

本脚本不发送任何 RPC、不写任何 DDS 指令（不切状态机；状态机一律由现场 F710 手柄切换）。

步骤
  [0] 校验保持器：存活、WAIT_FSM2、≥90Hz、状态新鲜
  [1] 校验机器人（只读）：FSM==1、升降 0/3、上肢 17/17
  [2] 提示现场按 LT+RT，等待 DDS fsm==2（最多 --wait-s 秒）
  [3] 观察 3s：升降使能态与高度（2026-12-03 实测：手柄/RPC 进调试态升降都会变 3/3，PC1 托举，高度应不变）
  [4] 复核：保持器 HOLD、max|q-q_ref|、头部参考/实测、报码

退出码：0=已在调试态且保持器 HOLD；2=前置校验失败；3=未进入或已被保持器报告异常（人工核对）。
若升降抱闸松开：本脚本只报告，由现场按 LB+A 处理。
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ctrl_hold as CH  # noqa: E402

R2D = CH.R2D


def robot_line(rb: CH.Robot):
    s = rb.snapshot()
    ax = s.get("axes") or []
    lift_en = [i for g, i, a in ax if g == "lift" and int(a.servo_state) == 3]
    up_en = sum(1 for g, i, a in ax if g != "lift" and int(a.servo_state) == 3)
    bad = [(g, i) for g, i, a in ax if CH.axis_bad(a)]
    return s, lift_en, up_en, bad


def main() -> int:
    ap = argparse.ArgumentParser(description="等待现场手柄 LT+RT 进调试态并核验（不切状态机）")
    ap.add_argument("--wait-s", type=float, default=600.0, help="等待 FSM=2 的超时（秒）")
    args = ap.parse_args()

    # ---- 0. 保持器必须已在稳定推流 ----
    print("=" * 78)
    print("[0] 保持器检查")
    d = CH.read_state_file()
    pid = CH.read_pid()
    if not d:
        print("[ABORT] 无保持器状态文件（保持器未运行）")
        return 2
    probs = []
    if not pid or not CH.pid_alive(pid):
        probs.append("保持进程未运行（PID 文件=%s）" % pid)
    if d.get("phase") != "WAIT_FSM2":
        probs.append("保持器阶段=%s，必须为 WAIT_FSM2" % d.get("phase"))
    age = time.time() - float(d.get("updated", 0))
    if age > 1.5:
        probs.append("保持器状态 %.1fs 未更新" % age)
    if float(d.get("rate_hz", 0)) < 90.0:
        probs.append("保持器推流频率 %s Hz < 90" % d.get("rate_hz"))
    print("    PID=%s 阶段=%s 帧=%s 频率=%sHz 最大间隔=%sms 更新=%.2fs前 告警=%s" % (
        pid, d.get("phase"), d.get("frames"), d.get("rate_hz"), d.get("max_gap_ms"), age, d.get("alarms") or "无"))
    if probs:
        print("[ABORT] " + "；".join(probs))
        return 2

    CH.setup_dds_env()
    rb = CH.Robot()

    # ---- 1. 机器人状态 ----
    print("[1] 机器人状态（只读）")
    s, lift_en, up_en, bad = robot_line(rb)
    print("    FSM RPC=%s DDS=%s  升降使能 %d/3  上肢使能 %d/17  报码=%s  高度 %.1f mm" % (
        s.get("fsm_rpc"), s.get("fsm_dds"), len(lift_en), up_en, bad or "无", s.get("hips_mm", float("nan"))))
    probs = []
    if s.get("fsm_rpc") != 1 or s.get("fsm_dds") != 1:
        probs.append("FSM 必须为 1（阻尼）")
    if lift_en:
        probs.append("升降轴处于使能态 %s" % lift_en)
    if up_en != 17:
        probs.append("上肢使能 %d/17" % up_en)
    if probs:
        print("[ABORT] " + "；".join(probs))
        return 2
    h_before = s.get("hips_mm", float("nan"))

    # ---- 2. 等现场按 LT+RT ----
    print("[2] >>> 请现场按手柄 LT+RT 切调试态（本脚本不发任何指令，最多等 %.0fs）<<<" % args.wait_s)
    t0 = time.time()
    entered = False
    while time.time() - t0 < args.wait_s:
        u = rb.upper()
        if u is not None:
            f = int(u.fsm_id)
            if f == 2:
                entered = True
                break
            if f != 1:
                print("[ABORT] FSM 变为 %d（非 1/2），停止等待" % f)
                return 3
        time.sleep(0.02)
    if not entered:
        print("[ABORT] %.0fs 内未进入调试态（FSM 仍为 1）" % args.wait_s)
        return 3
    print("    FSM=2 已出现（等待 %.1fs 后）" % (time.time() - t0))
    q_at2 = CH.Robot.q17(u)

    # ---- 3. 观察 3s ----
    print("[3] 观察 3s")
    t_lift3 = None
    h_min = h_max = None
    t3 = time.time()
    while time.time() - t3 < 3.0:
        nd = rb.nodes_latest()
        if nd is not None and t_lift3 is None:
            le = [i for i, a in enumerate(nd.left_leg[:3]) if int(a.servo_state) == 3]
            if le:
                t_lift3 = time.time()
                print("    [信息] 升降轴变为 servo_state=3（轴 %s）—— 2026-12-03 实测：进调试态的固件行为，PC1 托举；本脚本不切状态机" % le)
        lo = rb.lower()
        if lo is not None:
            h = CH.Robot.hips_mm(lo)
            h_min = h if h_min is None else min(h_min, h)
            h_max = h if h_max is None else max(h_max, h)
        time.sleep(0.02)
    print("    升降使能态: %s   高度 %.1f~%.1f mm（切前 %.1f）" % (
        "3/3（进入后 %.1fs，固件行为）" % (t_lift3 - t0) if t_lift3 is not None else "0/3（未变）",
        h_min or float("nan"), h_max or float("nan"), h_before))

    # ---- 4. 复核 ----
    time.sleep(1.5)
    print("[4] 复核")
    d = CH.read_state_file() or {}
    print("    保持器 阶段=%s 帧=%s 频率=%sHz max|q-q_ref|=%s° 高度=%s(HOLD起点 %s) 告警=%s" % (
        d.get("phase"), d.get("frames"), d.get("rate_hz"), d.get("hold_err_deg"), d.get("hips_mm"),
        d.get("hips_hold0_mm"), d.get("alarms") or "无"))
    if d.get("exit_reason"):
        print("    保持器退出原因 = %s" % d.get("exit_reason"))
    s, lift_en, up_en, bad = robot_line(rb)
    q = s.get("q")
    print("    FSM RPC=%s DDS=%s  升降使能 %d/3 %s  上肢使能 %d/17  报码=%s  高度 %.1f mm" % (
        s.get("fsm_rpc"), s.get("fsm_dds"), len(lift_en),
        "mech_brake=LOCKED" if not lift_en else "mech_brake=RELEASED(ACTIVE!)", up_en, bad or "无",
        s.get("hips_mm", float("nan"))))
    if q is not None:
        print("    相对 FSM=2 首帧的关节角变化(°) 腰%.3f 左max%.3f 右max%.3f 头max%.3f" % (
            (q[0] - q_at2[0]) * R2D, float(np.max(np.abs(q[1:8] - q_at2[1:8]))) * R2D,
            float(np.max(np.abs(q[8:15] - q_at2[8:15]))) * R2D,
            float(np.max(np.abs(q[15:17] - q_at2[15:17]))) * R2D))
        print("    腰=%.2f° 头=[%.2f, %.2f]°" % (q[0] * R2D, q[15] * R2D, q[16] * R2D))
        print("    左臂=%s" % CH.fmt_q(q, 1, 8))
        print("    右臂=%s" % CH.fmt_q(q, 8, 15))
    print("=" * 78)
    if s.get("fsm_rpc") == 1:
        print("结果：机器人已回到阻尼态（现场按了 LB+A）。")
        return 3
    drop = (h_before - (h_min or h_before)) if (h_min is not None and h_before == h_before) else 0.0
    ok = (d.get("phase") == "HOLD" and s.get("fsm_rpc") == 2 and up_en == 17 and not bad and drop < 5.0)
    print("结果：%s" % ("已进入调试态（手柄路线），保持器 HOLD 中，升降 %d/3（固件行为，PC1 托举），高度变化 %+.1f mm ✔"
                     % (len(lift_en), -drop) if ok
                     else "[注意] 未完全满足，请人工核对（报码/保持器阶段/高度变化 %.1f mm）" % (-drop)))
    return 0 if ok else 3


if __name__ == "__main__":
    sys.exit(main())
