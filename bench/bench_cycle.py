#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""bench_cycle.py —— 端到端单瓶规划周期基准。

对比 4 种跑法（同一采集、同一参数）：
    legacy_sub   每瓶新起 plan_task_fast.py --algo legacy
    fast_sub     每瓶新起 plan_task_fast.py --algo fast
    turbo_sub    每瓶新起 plan_task_fast.py --algo turbo
    fast_daemon  常驻进程（fast 策略），首瓶含加载，后续只算规划
    turbo_daemon 常驻进程（turbo 策略）

用法：
    python bench/bench_cycle.py --captures work/scene_125706 work/live_capture_121417 --iters 3
"""
from __future__ import annotations

import argparse
import os
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CTRL = os.path.join(HERE, "runtime", "atom_ctrl")
PLAN = os.path.join(CTRL, "plan_task_fast.py")
sys.path.insert(0, CTRL)
from plan_client import PlanDaemonClient  # noqa: E402


def run_sub(capture, out, algo):
    cmd = [sys.executable, "-X", "utf8", PLAN, "--algo", algo, "--offline",
           "--capture-dir", capture, "--out", out]
    t0 = time.perf_counter()
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return round(time.perf_counter() - t0, 3), p.returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--captures", nargs="+", required=True)
    ap.add_argument("--iters", type=int, default=3)
    ap.add_argument("--out", default=os.path.join(HERE, "bench", "results", "cycle_report.md"))
    args = ap.parse_args()
    caps = [os.path.abspath(c) for c in args.captures]

    rows = {}
    for algo in ("legacy", "fast", "turbo"):
        times = []
        rcs = []
        for it in range(args.iters):
            for cap in caps:
                out = os.path.join(HERE, "bench", "results", "cycle", algo,
                                   "%s_%d" % (os.path.basename(cap), it))
                os.makedirs(out, exist_ok=True)
                dt, rc = run_sub(cap, out, algo)
                times.append(dt)
                rcs.append(rc)
        rows[algo + "_sub"] = times
        print("%-12s median %.3fs  min %.3fs  rc=%s" % (
            algo + "_sub", statistics.median(times), min(times), sorted(set(rcs))), flush=True)

    for algo in ("fast", "turbo"):
        env = {"PLAN_IK": "fast", "PLAN_LAZY": "0" if algo == "fast" else "1",
               "FAST_IK_CPP": "1"}
        t0 = time.perf_counter()
        client = PlanDaemonClient(env=env)
        # 预热：第一瓶（含 import + YOLO 加载）
        cap = caps[0]
        out = os.path.join(HERE, "bench", "results", "cycle", algo + "_daemon", "warmup")
        os.makedirs(out, exist_ok=True)
        warm = client.plan(["--offline", "--capture-dir", cap, "--out", out])
        start_elapsed = round(time.perf_counter() - t0, 3)
        times = [warm.get("wall_s", warm.get("elapsed_s"))]
        rcs = [warm.get("rc")]
        for it in range(args.iters):
            for cap in caps:
                out = os.path.join(HERE, "bench", "results", "cycle", algo + "_daemon",
                                   "%s_%d" % (os.path.basename(cap), it))
                os.makedirs(out, exist_ok=True)
                r = client.plan(["--offline", "--capture-dir", cap, "--out", out])
                times.append(r.get("wall_s", r.get("elapsed_s")))
                rcs.append(r.get("rc"))
        client.close()
        steady = times[1:]
        rows[algo + "_daemon"] = times
        print("%-12s startup %.2fs  first %.3fs  steady median %.3fs  min %.3fs  rc=%s" % (
            algo + "_daemon", start_elapsed, times[0], statistics.median(steady), min(steady),
            sorted(set(rcs))), flush=True)

    lines = ["# 端到端单瓶规划周期", "",
             "- 生成时间：%s" % time.strftime("%Y-%m-%d %H:%M:%S"),
             "- 采集：%s" % ", ".join(os.path.basename(c) for c in caps),
             "- 每格迭代 %d 次" % args.iters, "",
             "| 跑法 | 首次/冷启动 | 稳态中位 | 稳态最小 |", "|---|---|---|---|"]
    for k, ts in rows.items():
        if k.endswith("_daemon"):
            lines.append("| %s | %.2fs | %.2fs | %.2fs |" % (
                k, ts[0], statistics.median(ts[1:]) if len(ts) > 1 else ts[0], min(ts[1:] or ts)))
        else:
            lines.append("| %s | %.2fs | %.2fs | %.2fs |" % (
                k, statistics.median(ts), statistics.median(ts), min(ts)))
    lines += ["", "> daemon 的“首次”包含 Python/torch/YOLO 加载；稳态是同一进程内第 2 次以后的规划。"]
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    open(args.out, "w", encoding="utf-8").write("\n".join(lines) + "\n")
    print("\n报告：%s" % args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
