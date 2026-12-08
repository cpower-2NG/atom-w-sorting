#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""保持器运行中指令客户端：原子写一次性指令文件 → 等保持器报告终态。

本客户端不碰 DDS、不发 RPC、不切状态机；唯一的副作用是写 /tmp/atom_ctrl_hold.cmd（由 ctrl_hold.py 消费）。
角度单位一律是度（保持器内部按官方单位换成弧度再下发）。

用法
  hold_cmd.py status
  hold_cmd.py move --axes head --target 1.31,20.45 [--profile linear] [--dur-s 3]
  hold_cmd.py move --axes right_arm --target 30,-3,0.2,40,3.5,-30,0.8 --expect <当前7关节deg> --go
  hold_cmd.py move --plan ~/atom_ctrl/plans/trial_xxx.json --seg pre_approach --go          # 起点/目标/时长取自规划文件
  hold_cmd.py move --plan <同一文件> --seg pre_approach --reverse --go                      # 原路撤回（同一条关节空间路径反向）
  hold_cmd.py stop
臂运动（right_arm/left_arm）和按规划文件下发必须加 --go；头部与 stop 不需要。
退出码：0 终态 DONE / stop 已执行；2 被拒绝或超时无响应；3 中止（ABORTED，参考已回到实测并保持）。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import ctrl_hold as CH

GROUP_N = {"head": 2, "left_arm": 7, "right_arm": 7}
TERMINAL = ("DONE", "ABORTED", "STOPPED")


def paths(test=False):
    if test:
        return CH.CMD_FILE_TEST, CH.STATE_FILE_TEST
    return CH.CMD_FILE, CH.STATE_FILE


def read_state(state_file):
    try:
        return json.load(open(state_file))
    except Exception:
        return None


def write_cmd(cmd: dict, cmd_file: str):
    """原子写入指令文件（tmp→rename）。保持器 rename 走旧文件或看到完整新文件，不会读到半个。"""
    tmp = "%s.tmp.%d.%d" % (cmd_file, os.getpid(), int(time.time() * 1000) % 1000000)
    with open(tmp, "w") as f:
        json.dump(cmd, f)
    os.replace(tmp, cmd_file)


def wait_result(cid, timeout: float, state_file: str, poll: float = 0.1, since: float = None):
    """等保持器为该 id 给出终态或拒绝。返回 (status, info)。"""
    t0 = time.time() if since is None else since
    seen_running = False
    while time.time() - t0 < timeout:
        d = read_state(state_file)
        if d:
            mv = d.get("move") or {}
            if mv.get("id") == cid or (mv.get("stopped_by") == cid and mv.get("status") in TERMINAL):
                st = mv.get("status")
                if st == "RUNNING":
                    seen_running = True
                if st in TERMINAL:
                    return st, mv
            rj = d.get("last_reject") or {}
            if rj.get("id") == cid and float(rj.get("t", 0)) >= t0 - 0.05:
                return "REJECTED", rj
        time.sleep(poll)
    return "TIMEOUT", {"note": "等待 %.1fs 无终态响应（保持器未运行？或该 id 已被后续指令覆盖）" % timeout,
                       "seen_running": seen_running}


def send_and_wait(cmd: dict, timeout: float, cmd_file: str, state_file: str, poll: float = 0.1, quiet: bool = False):
    """写指令并等终态。返回 (status, info)。"""
    write_cmd(cmd, cmd_file)
    return wait_result(cmd.get("id"), timeout, state_file, poll=poll, since=time.time() - 0.05)


def cmd_status(args):
    cmd_file, state_file = paths(args.test)
    d = read_state(state_file)
    pid = CH.read_pid(CH.PID_FILE_TEST if args.test else CH.PID_FILE)
    print("保持器 PID 文件=%s 存活=%s  指令文件=%s  状态文件=%s" % (
        pid, (CH.pid_alive(pid) if pid else False), cmd_file, state_file))
    if not d:
        print("无状态文件（保持器未运行过）")
        return 2
    age = time.time() - float(d.get("updated", 0))
    print("阶段=%s 帧=%s 频率=%sHz 最大间隔=%sms 更新=%.1fs前 FSM=%s 告警=%s" % (
        d.get("phase"), d.get("frames"), d.get("rate_hz"), d.get("max_gap_ms"), age, d.get("fsm"),
        d.get("alarms") or "无"))
    mv = d.get("move") or {"status": "IDLE"}
    if mv.get("status") != "IDLE":
        print("动作段 #%s 状态=%s 进度=%.0f%% 行程max=%s° 跟踪误差=%s° 原因=%s 轴=%s" % (
            mv.get("id"), mv.get("status"), float(mv.get("progress", 0)) * 100.0, mv.get("dmax_deg"),
            mv.get("err_deg"), mv.get("reason") or "-", mv.get("moving")))
    if d.get("last_reject"):
        rj = d["last_reject"]
        print("最近被拒指令 #%s（%ss前）：%s" % (rj.get("id"), round(time.time() - float(rj.get("t", 0)), 1),
                                             rj.get("reason")))
    for key in ("ref_deg", "q_now_deg"):
        q = d.get(key)
        if q and len(q) == CH.N_ARM:
            print("%s(°) 腰=%.2f 头=%s\n%s     左=%s\n%s     右=%s" % (
                "参考" if key == "ref_deg" else "实测", q[0], [round(v, 2) for v in q[15:17]],
                " " * 9, [round(v, 2) for v in q[1:8]], " " * 9, [round(v, 2) for v in q[8:15]]))
    return 0


def build_move(args):
    cmd = {"id": int(time.time() * 1000) % 1000000000, "cmd": "move"}
    if args.plan:
        P = json.load(open(args.plan))
        seg = [s for s in P.get("segments", []) if s.get("name") == args.seg]
        if not seg:
            raise SystemExit("[ABORT] 规划文件里没有段 %s（有：%s）" % (args.seg, [s["name"] for s in P.get("segments", [])]))
        seg = seg[0]
        if not P.get("ok"):
            raise SystemExit("[ABORT] 规划文件 ok=false（路径检查未通过），不下发")
        if not seg.get("included", True):
            raise SystemExit("[ABORT] 段 %s 未纳入本次执行（规划 --stop-at），不下发" % args.seg)
        g = seg.get("group", "right_arm")
        q0, q1 = [float(v) for v in seg["q0_deg"]], [float(v) for v in seg["q1_deg"]]
        if args.reverse:
            q0, q1 = q1, q0
        cmd["axes"] = {g: q1}
        cmd["expect_now_deg"] = {g: q0}
        if seg.get("dur_s"):
            cmd["dur_s"] = float(seg["dur_s"])
        cmd["_label"] = "%s%s" % (seg["name"], "(反向)" if args.reverse else "")
        # 客户端侧再核一次：保持器当前参考必须就是规划起点（否则说明不是按顺序执行）
        _, state_file = paths(args.test)
        d = read_state(state_file) or {}
        ref = d.get("ref_deg")
        if not ref:
            raise SystemExit("[ABORT] 读不到保持器参考（保持器未运行？）")
        a = {"head": 15, "left_arm": 1, "right_arm": 8}[g]
        dev = max(abs(ref[a + k] - q0[k]) for k in range(GROUP_N[g]))
        if dev > 0.3:
            raise SystemExit("[ABORT] 保持器当前参考与规划起点偏差 %.2f° > 0.3°（参考=%s 规划起点=%s）——不按顺序/场景已变，不下发"
                             % (dev, [round(v, 2) for v in ref[a:a + GROUP_N[g]]], [round(v, 2) for v in q0]))
        return cmd, seg
    tgt = [float(v) for v in args.target.split(",")]
    if len(tgt) != GROUP_N[args.axes]:
        raise SystemExit("[ABORT] --axes %s 需要 %d 个值（度），给了 %d 个" % (args.axes, GROUP_N[args.axes], len(tgt)))
    cmd["axes"] = {args.axes: tgt}
    if args.axes != "head":
        if not args.go:
            raise SystemExit("[SAFETY BLOCK] 臂运动需要 --go")
        if not args.expect:
            raise SystemExit("[ABORT] 臂运动需要 --expect <当前 %d 关节 deg>（规划假定的起点）" % GROUP_N[args.axes])
        cmd["expect_now_deg"] = {args.axes: [float(v) for v in args.expect.split(",")]}
    if args.profile:
        cmd["profile"] = args.profile
    if args.dur_s:
        cmd["dur_s"] = float(args.dur_s)
    return cmd, None


def cmd_move(args):
    cmd_file, state_file = paths(args.test)
    cmd, seg = build_move(args)
    dur = cmd.get("dur_s") or 0.0
    label = cmd.pop("_label", None)
    timeout = max(8.0, (dur if dur else 30.0) + 15.0)
    print(">>> 下发 move #%s：%s%s  dur=%s" % (
        cmd["id"], label or "", json.dumps(cmd["axes"]), ("%.1fs" % dur) if dur else "自动"))
    if seg:
        ck = seg.get("check") or {}
        print("    规划段检查：%s" % (ck.get("summary") or ck))
    st, info = send_and_wait(cmd, timeout, cmd_file, state_file)
    if st == "DONE":
        print("    DONE 用时 %.2fs 行程 max %s° 终点跟踪误差 %s°" % (
            float(info.get("t_end", 0)) - float(info.get("t0", 0)), info.get("dmax_deg"), info.get("err_deg")))
        return 0
    if st in ("ABORTED", "STOPPED"):
        print("    %s 进度 %.0f%% 原因：%s（保持器已把参考回到实测并保持，现场视情况 LB+A）" % (
            st, float(info.get("progress", 0)) * 100.0, info.get("reason")))
        return 3
    print("    %s：%s" % (st, info.get("reason") or info.get("note")))
    return 2


def cmd_stop(args):
    cmd_file, state_file = paths(args.test)
    cmd = {"id": int(time.time() * 1000) % 1000000000, "cmd": "stop"}
    st, info = send_and_wait(cmd, 10.0, cmd_file, state_file)
    if st == "STOPPED":
        print("stop 已执行：动作段停在进度 %.0f%%，参考回到实测并保持" % float(info.get("progress", 0)) * 100.0)
        return 0
    print("stop：%s %s" % (st, info.get("reason") or info.get("note") or ""))
    return 0 if st == "REJECTED" else 2


def main():
    ap = argparse.ArgumentParser(description="保持器运行中指令客户端（角度单位：度）")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("status", "move", "stop"):
        p = sub.add_parser(name)
        p.add_argument("--test", action="store_true", help="使用自测的指令/状态文件（配合 ctrl_hold.py --test-mode）")
        if name == "move":
            p.add_argument("--axes", default=None, choices=list(GROUP_N), help="轴组（腰不开放）")
            p.add_argument("--target", default=None, help="目标关节角，逗号分隔，单位度")
            p.add_argument("--expect", default=None, help="规划假定的起点，逗号分隔，单位度（臂运动必填）")
            p.add_argument("--profile", default=None, choices=["smooth", "linear"])
            p.add_argument("--dur-s", type=float, default=None, help="插值时长（秒），省略则按峰值速度上限自动")
            p.add_argument("--plan", default=None, help="plan_trial.py 输出的规划文件")
            p.add_argument("--seg", default=None, help="规划文件里的段名")
            p.add_argument("--reverse", action="store_true", help="沿同一段反向撤回")
            p.add_argument("--go", action="store_true", help="确认下发臂运动")
    args = ap.parse_args()
    if args.cmd == "status":
        return cmd_status(args)
    if args.cmd == "move":
        if not args.plan and not (args.axes and args.target):
            ap.parse_args(["move", "--help"])
        return cmd_move(args)
    return cmd_stop(args)


if __name__ == "__main__":
    sys.exit(main())
