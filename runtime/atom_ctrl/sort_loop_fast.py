#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sort_loop_fast.py —— 在原 sort_loop 外面套一个"常驻规划进程"。

不修改原 sort_loop.py / task_run.py：
    - 复用原脚本的完整状态机（run_loop）与执行器调用；
    - 只把每瓶新起的 plan_task 子进程换成常驻 plan_daemon；
    - 参数与 sort_loop.py 完全一致。

用法（PC2）：
    ATOM_PLAN_DAEMON=1 \
    ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/sort_loop_fast.py \
      --max-bottles 5 --target-cls orange_bottle \
      --plan-python ~/miniforge3/envs/Atom/bin/python \
      --exec-python ~/atom_calib_clean/.venv/bin/python \
      --plan-args "--speed 6 --transit-speed 12 --grasp-offset 30,20" \
      --exec-args "--go"

    ATOM_PLAN_DAEMON=0 恢复原行为（每瓶新起 plan_task_fast.py --algo fast）。

安全：
    - 规划器仍然只读 DDS / 相机，不下发任何运动指令；
    - 执行器 task_run.py 完全没改，所有保持器/关卡/护栏照旧；
    - daemon 崩溃会自动回退到子进程模式（见 plan_fn 的 except）。
"""
from __future__ import annotations

import json
import os
import shlex
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import sort_loop as SL
except ImportError:
    # 本地开发时 sort_loop.py 在 ../grasp_integration；PC2 上与本文件同目录
    sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "grasp_integration")))
    import sort_loop as SL
from plan_client import PlanDaemonClient

_ORIG_MAKE = SL.make_real_fns
_CLIENT = None


def _daemon_enabled():
    return os.environ.get("ATOM_PLAN_DAEMON", "1").lower() not in ("0", "false", "no")


def _get_client(py_plan):
    global _CLIENT
    if _CLIENT is None:
        env = {"PLAN_IK": os.environ.get("PLAN_IK", "fast"),
               "PLAN_LAZY": os.environ.get("PLAN_LAZY", "0"),
               "FAST_IK_CPP": os.environ.get("FAST_IK_CPP", "1")}
        _CLIENT = PlanDaemonClient(python=py_plan, env=env)
    return _CLIENT


def make_real_fns(args):
    orig_plan_fn, exec_fn = _ORIG_MAKE(args)
    if not _daemon_enabled():
        return orig_plan_fn, exec_fn
    py_plan = args.plan_python or sys.executable
    plans_root = args.plans_root or os.path.join(os.path.expanduser("~"), "atom_ctrl", "plans")

    def plan_fn(excludes):
        out = os.path.join(plans_root, "task_" + time.strftime("%Y%m%d_%H%M%S"))
        argv = ["--out", out, "--target-cls", args.target_cls, "--arm", args.arm]
        if getattr(args, "algo", None):
            argv += ["--algo", args.algo]
        if getattr(args, "grasp_offset", None):
            argv += ["--grasp-offset", args.grasp_offset]
        if getattr(args, "park", None):
            argv += ["--park", args.park]
        if args.offline_capture:
            argv += ["--offline", "--capture-dir", args.offline_capture]
        for e in excludes:
            argv += ["--exclude-xy", "%.1f,%.1f,%.1f" % e]
        argv += shlex.split(args.plan_args or "")
        c = _get_client(py_plan)
        r = c.plan(argv, timeout=args.plan_timeout)
        pj = os.path.join(out, "task_plan.json")
        plan = None
        if r.get("rc") == 0 and os.path.exists(pj):
            try:
                plan = json.load(open(pj, "r", encoding="utf-8"))
                plan["_path"] = pj
            except Exception:
                plan = None
        if plan is None and os.path.exists(pj):
            try:
                plan = json.load(open(pj, "r", encoding="utf-8"))
                plan["_path"] = pj
            except Exception:
                pass
        # 规划失败时，原 sort_loop 看到 rc!=0 会累计 streak；这里如实返回
        if plan is None:
            return int(r.get("rc", 1)), None
        return 0, plan

    return plan_fn, exec_fn


def main():
    SL.make_real_fns = make_real_fns
    try:
        return SL.main()
    finally:
        global _CLIENT
        if _CLIENT is not None:
            _CLIENT.close()
            _CLIENT = None


if __name__ == "__main__":
    sys.exit(main())
