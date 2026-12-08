#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多瓶分拣任务循环：反复「规划 → 执行 → 判定」，直到没有目标 / 达到上限 / 连续失败 / 人工中止。

为什么是"循环套两个脚本"而不是把 planner 和 executor 合成一个进程：
  plan_task.py 和 task_run.py 各自都带完整的状态校验、日志、续跑文件与安全护栏，而且已经在真机上
  跑过；把它们合成一个常驻进程要重做这些，风险远大于收益。这里只在外面加一层薄的状态机：
  - 每次迭代都重新取帧重新规划（场景变了就跟着变，不用心疼上一次的计划）；
  - 抓取失败按"同一目标最多 N 次"重试，超过就把该瓶加进排除圈，换下一瓶；
  - 任何一次执行失败都不会让循环失控：连续失败总数超过上限就停。
  失败语义与 task_run 一致：它返回非 0 就当作这次没成，循环不解释内部原因，只看退出码与计划文件。

用法（PC2）：
  ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/sort_loop.py --max-bottles 5 --target-cls orange_bottle
  # 左臂多轮（用同一份 fast 规划器；偏置从 calibration.yaml 的分臂项读）：
  ... --arm left --target-cls green_bottle
  # 先把整套跑通、不驱动电机：
  ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/sort_loop.py --dry-run --max-bottles 3

2026-12-05 起：
  - 默认用 plan_task_fast.py（--algo fast），规划从 ~9 s/瓶降到 ~0.3 s/瓶；
  - 支持 --arm left，执行器同步带 --arm；
  - 规划器默认 --park ready：每轮结束停在"高位准备位"，下一轮直接从那里起步、跳过 lift_vert，
    不再每轮回下垂位（离线实测单轮臂运动 57 s → 31 s）。

离线自测（不需要机器人/相机，规划器与执行器都用假实现）：
  python -I -X utf8 sort_loop.py --selftest
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))

# 退出码约定（与 plan_task.py / task_run.py 对齐：0 = 成功，其余 = 这次没成）
RC_OK = 0


@dataclass
class LoopConfig:
    max_bottles: int = 5               # 本轮最多成功分拣几瓶
    max_attempts_per_target: int = 2   # 同一目标连续失败几次后把它排除
    max_consecutive_fail: int = 3      # 连续失败总数上限（超过就停，避免空转/撞瓶）
    exclude_radius_mm: float = 35.0    # 排除圈半径（≈瓶径 + 余量）
    cooldown_s: float = 0.0            # 每次迭代之间的等待（现场留给人观察）
    max_plan_fail: int = 2             # 规划连续 BLOCK 几次就判定"没有可抓目标"并结束


@dataclass
class LoopResult:
    done: int = 0
    failed: int = 0
    skipped: int = 0
    stop_reason: str = ""
    history: List[Dict] = field(default_factory=list)


def _key(x: float, y: float, r: float = 1.0) -> Tuple[float, float]:
    """把目标位置量化成"同一瓶"的键，避免浮点抖动导致计数分裂。"""
    return (round(float(x) / 10.0) * 10.0, round(float(y) / 10.0) * 10.0)


def run_loop(
    cfg: LoopConfig,
    plan_fn: Callable[[List[Tuple[float, float, float]]], Tuple[int, Optional[dict]]],
    exec_fn: Callable[[dict], int],
    should_stop: Optional[Callable[[], bool]] = None,
    log_fn: Optional[Callable[[str, dict], None]] = None,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> LoopResult:
    """纯状态机：不碰子进程、不碰硬件，plan_fn/exec_fn 由调用方注入（测试时可换假实现）。

    plan_fn(excludes) -> (rc, plan_dict 或 None)
    exec_fn(plan)     -> rc（0 = 成功）
    should_stop()     -> True 时在当前迭代结束后停止（用于中止文件）
    """
    res = LoopResult()
    excludes: List[Tuple[float, float, float]] = []
    fail_by_target: Dict[Tuple[float, float], int] = {}
    plan_fail_streak = 0

    def emit(ev, **kw):
        if log_fn:
            log_fn(ev, kw)
        res.history.append(dict(event=ev, **kw))

    for i in range(int(cfg.max_bottles)):
        if should_stop and should_stop():
            res.stop_reason = "人工中止"
            emit("STOP", reason=res.stop_reason)
            break
        rc_p, plan = plan_fn(list(excludes))
        if rc_p != RC_OK or plan is None:
            plan_fail_streak += 1
            emit("PLAN-FAIL", rc=rc_p, streak=plan_fail_streak)
            if plan_fail_streak >= int(cfg.max_plan_fail):
                res.stop_reason = "没有可抓目标（规划连续失败 %d 次）" % plan_fail_streak
                break
            if cfg.cooldown_s:
                sleep_fn(cfg.cooldown_s)
            continue
        plan_fail_streak = 0
        tgt = (plan.get("target") or {}).get("axis_xy") or [None, None]
        k = _key(tgt[0], tgt[1]) if None not in tgt[:2] else (None, None)
        emit("PLAN-OK", idx=i + 1, target=tgt, excludes=len(excludes))

        rc_e = exec_fn(plan)
        if rc_e == RC_OK:
            res.done += 1
            fail_by_target.pop(k, None)
            emit("EXEC-OK", done=res.done, target=tgt)
        else:
            res.failed += 1
            n = fail_by_target.get(k, 0) + 1
            fail_by_target[k] = n
            emit("EXEC-FAIL", rc=rc_e, target=tgt, same_target_fail=n)
            if k != (None, None) and n >= int(cfg.max_attempts_per_target):
                excludes.append((float(tgt[0]), float(tgt[1]), float(cfg.exclude_radius_mm)))
                res.skipped += 1
                emit("EXCLUDE", target=tgt, radius=cfg.exclude_radius_mm)
            # 连续失败总数：按失败次数算，成功会清零
            consec = 0
            for h in reversed(res.history):
                if h["event"] == "EXEC-FAIL":
                    consec += 1
                elif h["event"] == "EXEC-OK":
                    break
            if consec >= int(cfg.max_consecutive_fail):
                res.stop_reason = "连续失败 %d 次" % consec
                break
        if cfg.cooldown_s:
            sleep_fn(cfg.cooldown_s)

    if not res.stop_reason:
        res.stop_reason = "达到最大瓶数 %d（成功 %d，失败 %d）" % (cfg.max_bottles, res.done, res.failed)
    emit("DONE", done=res.done, failed=res.failed, skipped=res.skipped, reason=res.stop_reason)
    return res


# --------------------------------------------------------------------------- 真实实现
def _run(cmd, timeout=None, quiet=False):
    if not quiet:
        print("  $ %s" % " ".join(os.path.basename(c) if i == 0 else c for i, c in enumerate(cmd)))
    try:
        p = subprocess.run(cmd, timeout=timeout, capture_output=True, text=True, encoding="utf-8", errors="replace")
    except subprocess.TimeoutExpired:
        print("  [TIMEOUT] %s" % cmd[0])
        return 124, ""
    if not quiet:
        tail = (p.stdout or "").strip().splitlines()[-6:]
        for line in tail:
            print("    | %s" % line)
    return p.returncode, (p.stdout or "") + (p.stderr or "")


def _default_plan_script():
    """优先用 fast 入口（同一份计划、规划耗时常数级下降）；没有就退回 plan_task.py。"""
    fast = os.path.join(HERE, "plan_task_fast.py")
    return fast if os.path.exists(fast) else os.path.join(HERE, "plan_task.py")


def make_real_fns(args):
    py_plan = args.plan_python or sys.executable
    py_exec = args.exec_python or sys.executable
    plans_root = args.plans_root or os.path.join(os.path.expanduser("~"), "atom_ctrl", "plans")
    plan_script = os.path.abspath(os.path.expanduser(args.plan_script or _default_plan_script()))
    is_fast = os.path.basename(plan_script) == "plan_task_fast.py"

    def plan_fn(excludes):
        out = os.path.join(plans_root, "task_" + time.strftime("%Y%m%d_%H%M%S"))
        cmd = [py_plan, "-I", "-X", "utf8", plan_script,
               "--out", out, "--target-cls", args.target_cls, "--arm", args.arm]
        if is_fast and args.algo:
            cmd += ["--algo", args.algo]
        if args.grasp_offset:
            cmd += ["--grasp-offset", args.grasp_offset]      # 真实世界基座系；不给则用 calibration.yaml 的分臂偏置
        if args.park:
            cmd += ["--park", args.park]
        if args.offline_capture:
            cmd += ["--offline", "--capture-dir", args.offline_capture]
        for e in excludes:
            cmd += ["--exclude-xy", "%.1f,%.1f,%.1f" % e]
        cmd += shlex.split(args.plan_args or "")
        rc, txt = _run(cmd, timeout=args.plan_timeout)
        pj = os.path.join(out, "task_plan.json")
        plan = None
        if os.path.exists(pj):
            try:
                plan = json.load(open(pj, "r", encoding="utf-8"))
                plan["_path"] = pj
            except Exception:
                plan = None
        return rc, plan

    def exec_fn(plan):
        if args.mock_exec:
            # 测试用：按脚本返回退出码（"0,0,1"）
            seq = [int(v) for v in args.mock_exec.split(",") if v.strip() != ""]
            n = sum(1 for h in (args._hist or []))
            val = seq[n] if n < len(seq) else seq[-1]
            args._hist = (args._hist or []) + [val]
            print("  [MOCK] 第 %d 次执行 → rc=%d" % (n + 1, val))
            return val
        pj = plan.get("_path")
        cmd = [py_exec, "-I", "-X", "utf8", os.path.join(HERE, "task_run.py"), "--plan", pj, "--arm", args.arm]
        if not args.dry_run:
            cmd.append("--go")
        cmd += shlex.split(args.exec_args or "")
        rc, _ = _run(cmd, timeout=args.exec_timeout)
        return rc

    return plan_fn, exec_fn


def _attach_path(rc, plan, plans_root_hint=""):
    return rc, plan


def selftest():
    """不碰机器人：用假 planner/executor 跑六种场景，验证状态机。"""
    ok = []

    def check(name, cond, detail=""):
        ok.append(bool(cond))
        print("  %s %s %s" % ("PASS" if cond else "FAIL", name, ("— " + detail) if detail else ""))

    def mk_plan(x, y):
        return {"target": {"axis_xy": [x, y]}, "ok": True}

    # 1 三瓶全成功
    seq = [mk_plan(400, -100), mk_plan(450, -120), mk_plan(500, -90)]
    it = iter(seq)
    calls = {"n": 0}

    def plan_ok(exc):
        calls["n"] += 1
        try:
            return 0, next(it)
        except StopIteration:
            return 2, None

    r = run_loop(LoopConfig(max_bottles=5, max_plan_fail=1), plan_ok, lambda p: 0)
    check("三瓶全成功", r.done == 3 and r.failed == 0 and "没有可抓目标" in r.stop_reason, r.stop_reason)

    # 2 同一目标失败 2 次后被排除，换瓶后成功
    plans = [mk_plan(400, -100), mk_plan(400, -100), mk_plan(450, -120)]
    it = iter(plans)
    seen_excludes = []

    def plan_exc(exc):
        seen_excludes.append(len(exc))
        try:
            return 0, next(it)
        except StopIteration:
            return 2, None

    execs = {"n": 0}

    def exec_fail_twice(p):
        execs["n"] += 1
        return 1 if execs["n"] <= 2 else 0

    r = run_loop(LoopConfig(max_bottles=4, max_attempts_per_target=2, max_consecutive_fail=5),
                 plan_exc, exec_fail_twice)
    check("同目标失败 2 次→排除", r.skipped == 1 and r.done == 1 and 1 in seen_excludes,
          "done=%d failed=%d skipped=%d excludes=%s" % (r.done, r.failed, r.skipped, seen_excludes))

    # 3 连续失败达到上限就停
    def plan_any(exc):
        return 0, mk_plan(400, -100)

    r = run_loop(LoopConfig(max_bottles=9, max_attempts_per_target=99, max_consecutive_fail=2),
                 plan_any, lambda p: 1)
    check("连续失败 2 次→停", r.failed == 2 and "连续失败" in r.stop_reason, r.stop_reason)

    # 4 规划连续 BLOCK → 判定没有目标
    r = run_loop(LoopConfig(max_bottles=5, max_plan_fail=2), lambda e: (3, None), lambda p: 0)
    check("规划连续阻塞→停", r.done == 0 and "没有可抓目标" in r.stop_reason, r.stop_reason)

    # 5 人工中止
    r = run_loop(LoopConfig(max_bottles=5), plan_any, lambda p: 0, should_stop=lambda: True)
    check("人工中止", r.done == 0 and r.stop_reason == "人工中止", r.stop_reason)

    # 6 达到 max_bottles
    r = run_loop(LoopConfig(max_bottles=2), plan_any, lambda p: 0)
    check("达到最大瓶数", r.done == 2 and "达到最大瓶数" in r.stop_reason, r.stop_reason)

    # 7 成功会清零连续失败计数
    seq2 = [mk_plan(400, -100)] * 1 + [mk_plan(450, -120)] * 1
    it2 = iter(seq2 + [mk_plan(500, -90)] * 3)
    codes = iter([1, 0, 1, 0])
    r = run_loop(LoopConfig(max_bottles=4, max_attempts_per_target=99, max_consecutive_fail=2),
                 lambda e: (0, next(it2)), lambda p: next(codes))
    check("成功清零连续失败", r.done == 2 and r.failed == 2 and "达到最大瓶数" in r.stop_reason,
          "done=%d failed=%d" % (r.done, r.failed))

    n_fail = sum(1 for v in ok if not v)
    print("\n合计 %d 项，失败 %d 项" % (len(ok), n_fail))
    return 1 if n_fail else 0


def main():
    ap = argparse.ArgumentParser(description="多瓶分拣任务循环（规划→执行→判定，循环到结束条件）")
    ap.add_argument("--max-bottles", type=int, default=5, help="本轮最多成功几瓶")
    ap.add_argument("--target-cls", default="orange_bottle", help="目标类别")
    ap.add_argument("--arm", choices=("right", "left"), default="right",
                    help="哪条臂（规划器的 --arm 与执行器的 --arm 用同一个值；左臂会走镜像规划）")
    ap.add_argument("--max-attempts-per-target", type=int, default=2, help="同一瓶最多试几次")
    ap.add_argument("--max-consecutive-fail", type=int, default=3, help="连续失败几次就停")
    ap.add_argument("--exclude-radius-mm", type=float, default=35.0, help="放弃某瓶后的排除圈半径")
    ap.add_argument("--cooldown-s", type=float, default=1.0, help="每次迭代之间等待")
    ap.add_argument("--dry-run", action="store_true", help="执行器只预检不加 --go")
    ap.add_argument("--plan-script", default=None,
                    help="规划器脚本；默认优先 plan_task_fast.py（不存在则 plan_task.py）")
    ap.add_argument("--algo", choices=("fast", "turbo"), default="fast",
                    help="plan_task_fast.py 的算法档（仅 fast 入口生效；turbo 计划可能与旧版不同解）")
    ap.add_argument("--grasp-offset", default=None,
                    help="抓取偏置 dx,dy[,dz]（真实世界基座系，该臂自己的方向）。不给则用 calibration.yaml "
                         "的 grasp_offsets[类][臂]，再没有就不补偿")
    ap.add_argument("--park", choices=("ready", "hang"), default=None,
                    help="每轮结束停哪：ready=高位准备位（默认，下一轮不回垂位）；hang=回当前姿态（旧行为）")
    ap.add_argument("--plan-args", default="",
                    help='传给规划器的其余参数，整串给（如 --plan-args "--speed 8 --transit-speed 16"）')
    ap.add_argument("--exec-args", default="", help='传给 task_run.py 的其余参数，整串给（如 --exec-args "--go"）')
    ap.add_argument("--plan-python", default=None, help="规划器用的解释器（PC2 上是 Atom 环境）")
    ap.add_argument("--exec-python", default=None, help="执行器用的解释器（PC2 上是 calib_venv）")
    ap.add_argument("--plans-root", default=None, help="计划输出根目录")
    ap.add_argument("--offline-capture", default=None, help="离线：用该采集目录规划（配合 --dry-run/--mock-exec）")
    ap.add_argument("--mock-exec", default=None, help="测试用：执行器返回码序列，如 0,0,1")
    ap.add_argument("--plan-timeout", type=float, default=600.0)
    ap.add_argument("--exec-timeout", type=float, default=3600.0)
    ap.add_argument("--abort-file", default="/tmp/atom_loop_abort", help="存在该文件则下一轮开始前停止")
    ap.add_argument("--selftest", action="store_true", help="只跑离线状态机自测")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    plan_fn, exec_fn = make_real_fns(args)
    cfg = LoopConfig(max_bottles=args.max_bottles,
                     max_attempts_per_target=args.max_attempts_per_target,
                     max_consecutive_fail=args.max_consecutive_fail,
                     exclude_radius_mm=args.exclude_radius_mm,
                     cooldown_s=args.cooldown_s)

    def log_fn(ev, kw):
        print("[%s] %s %s" % (time.strftime("%H:%M:%S"), ev,
                              " ".join("%s=%s" % (k, v) for k, v in kw.items() if k != "excludes")))

    print("== 分拣循环：最多 %d 瓶，目标 %s（%s臂），%s ==" % (
        args.max_bottles, args.target_cls, "左" if args.arm == "left" else "右",
        "dry-run" if args.dry_run else "执行"))
    res = run_loop(cfg, plan_fn, exec_fn, should_stop=lambda: os.path.exists(args.abort_file), log_fn=log_fn)
    print("\n== 结束：成功 %d，失败 %d，跳过 %d；原因：%s ==" % (res.done, res.failed, res.skipped, res.stop_reason))
    return 0 if res.done > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
