#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sort_loop_dual.py —— 双臂多瓶循环（每轮一次取帧、两臂各一瓶）。

与 sort_loop.py 的关系：
  - 单臂循环的每个迭代是"规划一瓶 → 执行一瓶"；这里每个迭代是"一次取帧 → plan_dual（右/左各一瓶）
    → task_run_dual（simultaneous 或 sequential）"；
  - 规划/执行仍完全复用 plan_dual.py / task_run_dual.py，本脚本只做状态机与排除圈管理；
  - 左/右臂各自维护失败计数与排除圈（plan_dual 新增 --right-exclude/--left-exclude），
    一瓶连续失败 N 次只排除那一瓶，不连累另一条臂。

安全语义（故意保守）：
  - simultaneous 失败 → 立即停（两臂同时在动，失败原因可能让某只手还夹着瓶，交给人处理）；
  - sequential 右臂成功、左臂失败 → 记右臂成功、左臂失败计数，继续下一轮（换瓶/换臂）；
  - 计划阶段单侧无解 → plan_dual 自动退化为 single_right/left，按单臂结果计数。

用法（PC2，calib venv；规划器用 Atom 环境由 plan_dual 内部拉起）：
  ~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/sort_loop_dual.py --max-rounds 4 \
    --plan-python ~/miniforge3/envs/Atom/bin/python \
    --exec-python ~/atom_calib_clean/.venv/bin/python --dry-run
  # 真执行加 --go；中止 touch /tmp/atom_loop_dual_abort

离线：--plan-only --offline-capture <采集目录> 只跑规划侧（不执行、不接保持器），用于验证排除圈/状态机。
自测：python -I -X utf8 sort_loop_dual.py --selftest
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser("~")


@dataclass
class DualLoopConfig:
    max_rounds: int = 4
    max_attempts_per_target: int = 2
    max_consecutive_fail: int = 2
    exclude_radius_mm: float = 35.0
    cooldown_s: float = 1.0
    max_plan_fail: int = 2


@dataclass
class DualLoopResult:
    placed: int = 0
    failed: int = 0
    skipped: int = 0
    stop_reason: str = ""
    history: List[Dict] = field(default_factory=list)


def _key(x, y, r=1.0):
    return (round(float(x) / 10.0) * 10.0, round(float(y) / 10.0) * 10.0)


def run_dual_loop(cfg: DualLoopConfig,
                  plan_fn: Callable[[List[Tuple[float, float, float]], List[Tuple[float, float, float]]],
                                    Tuple[int, Optional[dict]]],
                  exec_fn: Callable[[dict], Tuple[int, Dict[str, bool]]],
                  should_stop: Optional[Callable[[], bool]] = None,
                  log_fn: Optional[Callable[[str, dict], None]] = None,
                  sleep_fn: Callable[[float], None] = time.sleep) -> DualLoopResult:
    """纯状态机。plan_fn(excl_r, excl_l) -> (rc, dual_plan)；exec_fn(dual) -> (rc, {right:bool,left:bool})。"""
    res = DualLoopResult()
    excl_r: List[Tuple[float, float, float]] = []
    excl_l: List[Tuple[float, float, float]] = []
    fail_by: Dict[str, Dict[tuple, int]] = {"right": {}, "left": {}}
    plan_fail_streak = 0
    consec_fail = 0

    def emit(ev, **kw):
        if log_fn:
            log_fn(ev, kw)
        res.history.append(dict(event=ev, **kw))

    def target_of(dual, side):
        p = (dual or {}).get(side) or {}
        t = (p.get("target") or {}).get("axis_xy") or [None, None]
        return t if None not in t[:2] else None

    for r in range(int(cfg.max_rounds)):
        if should_stop and should_stop():
            res.stop_reason = "人工中止"
            emit("STOP", reason=res.stop_reason)
            break
        rc_p, dual = plan_fn(list(excl_r), list(excl_l))
        if rc_p != 0 or not dual or not dual.get("ok"):
            plan_fail_streak += 1
            emit("PLAN-FAIL", rc=rc_p, streak=plan_fail_streak)
            if plan_fail_streak >= int(cfg.max_plan_fail):
                res.stop_reason = "没有可抓目标（规划连续失败 %d 次）" % plan_fail_streak
                break
            if cfg.cooldown_s:
                sleep_fn(cfg.cooldown_s)
            continue
        plan_fail_streak = 0
        mode = str(dual.get("mode") or "none")
        ok_r = bool((dual.get("right") or {}).get("ok"))
        ok_l = bool((dual.get("left") or {}).get("ok"))
        t_r, t_l = target_of(dual, "right"), target_of(dual, "left")
        emit("PLAN-OK", idx=r + 1, mode=mode, right_ok=ok_r, left_ok=ok_l,
             right_target=t_r, left_target=t_l, excl_r=len(excl_r), excl_l=len(excl_l))

        rc_e, per = exec_fn(dual)
        if rc_e == 0:
            n = int(bool(per.get("right"))) + int(bool(per.get("left")))
            res.placed += n
            consec_fail = 0
            fail_by["right"].pop(_key(*t_r), None) if t_r else None
            fail_by["left"].pop(_key(*t_l), None) if t_l else None
            emit("EXEC-OK", placed=res.placed, arms=n)
            if cfg.cooldown_s:
                sleep_fn(cfg.cooldown_s)
            continue

        # 失败：sequential/single 才能定位到臂；simultaneous 停在原地交给人
        if mode == "simultaneous":
            res.failed += 1
            res.stop_reason = "simultaneous 执行失败：两臂同时在动，停止并从现场日志排查（不自动继续）"
            emit("STOP", reason=res.stop_reason, rc=rc_e)
            break

        for side, ok, tgt in (("right", bool(per.get("right")), t_r), ("left", bool(per.get("left")), t_l)):
            if ok:
                res.placed += 1
                continue
            res.failed += 1
            if tgt is None:
                continue
            k = _key(*tgt)
            n = fail_by[side].get(k, 0) + 1
            fail_by[side][k] = n
            emit("EXEC-FAIL", side=side, rc=rc_e, target=tgt, same_target_fail=n)
            if n >= int(cfg.max_attempts_per_target):
                (excl_r if side == "right" else excl_l).append(
                    (float(tgt[0]), float(tgt[1]), float(cfg.exclude_radius_mm)))
                res.skipped += 1
                emit("EXCLUDE", side=side, target=tgt, radius=cfg.exclude_radius_mm)
        consec_fail += 1
        if consec_fail >= int(cfg.max_consecutive_fail):
            res.stop_reason = "连续失败 %d 轮" % consec_fail
            break
        if cfg.cooldown_s:
            sleep_fn(cfg.cooldown_s)

    if not res.stop_reason:
        res.stop_reason = "达到最大轮数 %d（放置 %d，失败 %d）" % (cfg.max_rounds, res.placed, res.failed)
    emit("DONE", placed=res.placed, failed=res.failed, skipped=res.skipped, reason=res.stop_reason)
    return res


# --------------------------------------------------------------------------- 真实实现
def _run(cmd, timeout=None, quiet=False):
    if not quiet:
        print("  $ %s" % " ".join(cmd))
    try:
        p = subprocess.run(cmd, timeout=timeout, capture_output=True, text=True,
                           encoding="utf-8", errors="replace")
    except subprocess.TimeoutExpired:
        print("  [TIMEOUT] %s" % cmd[0])
        return 124, ""
    if not quiet:
        for line in (p.stdout or "").strip().splitlines()[-6:]:
            print("    | %s" % line)
    return p.returncode, (p.stdout or "") + (p.stderr or "")


def _newest_log(log_dir, prefix, t0):
    best, best_t = None, -1.0
    try:
        for fn in os.listdir(log_dir):
            if fn.startswith(prefix) and fn.endswith(".jsonl"):
                p = os.path.join(log_dir, fn)
                t = os.path.getmtime(p)
                if t >= t0 - 1.0 and t > best_t:
                    best, best_t = p, t
    except FileNotFoundError:
        return None
    return best


def _parse_dual_log(log_dir, t0):
    """从 task_run_dual 的 jsonl 里取每臂结果。simultaneous 无每臂信息，返回 {}。"""
    p = _newest_log(log_dir, "task_run_dual_", t0)
    if not p:
        return {}
    per: Dict[str, bool] = {}
    try:
        for ln in open(p, encoding="utf-8", errors="replace"):
            try:
                d = json.loads(ln)
            except Exception:
                continue
            ev = d.get("event")
            if ev == "SEQ-DONE" and d.get("side") in ("right", "left"):
                per[d["side"]] = int(d.get("rc", 1)) == 0
            elif ev == "SINGLE-DONE" and d.get("side") in ("right", "left"):
                per[d["side"]] = int(d.get("rc", 1)) == 0
    except Exception:
        pass
    return per


def make_real_fns(args):
    py_plan = args.plan_python or sys.executable
    py_exec = args.exec_python or sys.executable
    plans_root = args.plans_root or os.path.join(HOME, "atom_ctrl", "plans")
    plan_dual = args.plan_dual or os.path.join(HERE, "plan_dual.py")
    run_dual = args.exec_script or os.path.join(HERE, "task_run_dual.py")

    def plan_fn(excl_r, excl_l):
        out = os.path.join(plans_root, "dual_" + time.strftime("%Y%m%d_%H%M%S"))
        cmd = [py_plan, "-I", "-X", "utf8", plan_dual, "--out", out,
               "--park", args.park, "--speed", str(args.speed), "--transit-speed", str(args.transit_speed)]
        if args.plan_script:
            cmd += ["--plan-script", args.plan_script]
        if args.algo:
            cmd += ["--algo", args.algo]
        if args.cross_place:
            cmd += ["--cross-place"]
        if args.offline_capture:
            cmd += ["--offline", "--capture-dir", args.offline_capture]
        for e in excl_r:
            cmd += ["--right-exclude", "%.1f,%.1f,%.1f" % e]
        for e in excl_l:
            cmd += ["--left-exclude", "%.1f,%.1f,%.1f" % e]
        rc, _ = _run(cmd, timeout=args.plan_timeout)
        pj = os.path.join(out, "dual_plan.json")
        dual = None
        if os.path.exists(pj):
            try:
                dual = json.load(open(pj, encoding="utf-8"))
                dual["_path"] = pj
            except Exception:
                dual = None
        return rc, dual

    def exec_fn(dual):
        pj = dual.get("_path")
        if args.plan_only:
            # 只规划：按计划 ok 的臂计"可放置"，不驱动
            ok_r = bool((dual.get("right") or {}).get("ok"))
            ok_l = bool((dual.get("left") or {}).get("ok"))
            return 0, {"right": ok_r, "left": ok_l}
        log_dir = os.path.join(os.path.dirname(pj), "logs")
        os.makedirs(log_dir, exist_ok=True)
        cmd = [py_exec, "-I", "-X", "utf8", run_dual, "--plan", pj, "--log-dir", log_dir]
        if not args.dry_run:
            cmd.append("--go")
        t0 = time.time()
        rc, _ = _run(cmd, timeout=args.exec_timeout)
        per = _parse_dual_log(log_dir, t0)
        if rc == 0:
            mode = str(dual.get("mode") or "")
            if mode in ("single_right", "single_left"):
                side = "right" if mode.endswith("right") else "left"
                per = {side: True}
            elif mode == "sequential":
                per.setdefault("right", True)
                per.setdefault("left", True)
            else:
                per = {"right": True, "left": True}
        elif not per:
            per = {"right": False, "left": False}
        return rc, per

    return plan_fn, exec_fn


def selftest():
    ok = []

    def check(name, cond, detail=""):
        ok.append(bool(cond))
        print("  %s %s %s" % ("PASS" if cond else "FAIL", name, ("— " + detail) if detail else ""))

    def mk(mode="simultaneous", r=True, l=True):
        d = {"ok": True, "mode": mode,
             "right": {"ok": r, "target": {"axis_xy": [400.0, -120.0]}} if r else None,
             "left": {"ok": l, "target": {"axis_xy": [408.0, 150.0]}} if l else None}
        return d

    # 1 两轮同时成功
    seq = iter([(0, mk()), (0, mk())])
    r = run_dual_loop(DualLoopConfig(max_rounds=2), lambda a, b: next(seq), lambda d: (0, {"right": True, "left": True}))
    check("两轮 simultaneously 成功 = 4 瓶", r.placed == 4 and "达到最大轮数" in r.stop_reason, "placed=%d" % r.placed)

    # 2 顺序：右成功、左失败两次 → 左被排除，右继续
    seq = iter([(0, mk("sequential")), (0, mk("sequential")), (0, mk("sequential"))])
    ex_l_seen = []

    def plan2(a, b):
        ex_l_seen.append(len(b))
        return next(seq)

    calls = {"n": 0}

    def exec2(d):
        calls["n"] += 1
        if calls["n"] <= 2:
            return 3, {"right": True, "left": False}
        return 0, {"right": True, "left": True}

    r = run_dual_loop(DualLoopConfig(max_rounds=3, max_attempts_per_target=2, max_consecutive_fail=9), plan2, exec2)
    check("左臂失败 2 次→只排除左瓶", r.skipped == 1 and r.placed == 4 and 1 in ex_l_seen,
          "placed=%d skipped=%d ex_l=%s" % (r.placed, r.skipped, ex_l_seen))

    # 3 simultaneous 失败立即停
    r = run_dual_loop(DualLoopConfig(max_rounds=5), lambda a, b: (0, mk()), lambda d: (3, {"right": False, "left": False}))
    check("simultaneous 失败→停", r.stop_reason.startswith("simultaneous") and r.placed == 0, r.stop_reason)

    # 4 规划连续失败
    r = run_dual_loop(DualLoopConfig(max_rounds=5, max_plan_fail=2), lambda a, b: (3, None), lambda d: (0, {}))
    check("规划连续失败→停", "没有可抓目标" in r.stop_reason, r.stop_reason)

    # 5 单侧无解 → single 成功计 1
    d1 = mk("single_right", r=True, l=False)
    r = run_dual_loop(DualLoopConfig(max_rounds=2), lambda a, b: (0, d1), lambda d: (0, {"right": True}))
    check("单侧计划成功计 1 瓶/轮", r.placed == 2 and "达到最大轮数" in r.stop_reason, "placed=%d" % r.placed)

    # 6 人工中止
    r = run_dual_loop(DualLoopConfig(max_rounds=5), lambda a, b: (0, mk()), lambda d: (0, {"right": True, "left": True}),
                      should_stop=lambda: True)
    check("人工中止", r.placed == 0 and r.stop_reason == "人工中止", r.stop_reason)

    n_bad = sum(1 for v in ok if not v)
    print("\n合计 %d 项，失败 %d 项" % (len(ok), n_bad))
    return 1 if n_bad else 0


def main():
    ap = argparse.ArgumentParser(description="双臂多瓶循环（每轮一次取帧，两臂各一瓶）")
    ap.add_argument("--max-rounds", type=int, default=4, help="最多几轮（每轮最多 2 瓶）")
    ap.add_argument("--max-attempts-per-target", type=int, default=2, help="同一瓶连续失败几次后排除")
    ap.add_argument("--max-consecutive-fail", type=int, default=2, help="连续失败几轮就停")
    ap.add_argument("--exclude-radius-mm", type=float, default=35.0)
    ap.add_argument("--cooldown-s", type=float, default=1.0)
    ap.add_argument("--park", choices=("hang", "ready"), default="ready",
                    help="plan_dual 的停位。默认 ready：两臂停在各自外侧的固定准备位（robot_config ready_pose_deg），"
                         "下一轮省 ~8 s，且不再走会穿桌的 lift_vert->home。顺序模式的右臂停位在右外侧、离左臂"
                         "工作区 ~450 mm；首次真机顺序轮务必看着。保守旧行为用 --park hang")
    ap.add_argument("--speed", type=float, default=8.0)
    ap.add_argument("--transit-speed", type=float, default=16.0)
    ap.add_argument("--algo", choices=("fast", "turbo"), default="fast")
    ap.add_argument("--cross-place", action="store_true", help="交给 plan_dual 的跨放模式")
    ap.add_argument("--plan-python", default=None, help="plan_dual 用的解释器（Atom 环境）")
    ap.add_argument("--exec-python", default=None, help="task_run_dual 用的解释器（calib venv）")
    ap.add_argument("--plan-dual", default=None, help="覆盖 plan_dual.py 路径")
    ap.add_argument("--plan-script", default=None,
                    help="透传给 plan_dual 的单臂规划器（默认 plan_dual 自己按 ~/atom_ctrl 找）")
    ap.add_argument("--exec-script", default=None, help="覆盖 task_run_dual.py 路径")
    ap.add_argument("--plans-root", default=None)
    ap.add_argument("--offline-capture", default=None, help="离线：用该采集目录规划（配合 --plan-only）")
    ap.add_argument("--plan-only", action="store_true", help="只规划并按计划 ok 计瓶，不驱动")
    ap.add_argument("--dry-run", action="store_true", help="执行器只预检不加 --go")
    ap.add_argument("--go", action="store_true", help="真执行（不加则等价 --dry-run）")
    ap.add_argument("--plan-timeout", type=float, default=900.0)
    ap.add_argument("--exec-timeout", type=float, default=3600.0)
    ap.add_argument("--abort-file", default="/tmp/atom_loop_dual_abort")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if not args.go and not args.dry_run and not args.plan_only:
        args.dry_run = True
    if args.plan_only:
        args.offline_capture = args.offline_capture or ""
    if args.selftest:
        return selftest()
    plan_fn, exec_fn = make_real_fns(args)
    cfg = DualLoopConfig(max_rounds=args.max_rounds,
                         max_attempts_per_target=args.max_attempts_per_target,
                         max_consecutive_fail=args.max_consecutive_fail,
                         exclude_radius_mm=args.exclude_radius_mm,
                         cooldown_s=args.cooldown_s)

    def log_fn(ev, kw):
        print("[%s] %s %s" % (time.strftime("%H:%M:%S"), ev,
                              " ".join("%s=%s" % (k, v) for k, v in kw.items())))
    print("== 双臂循环：最多 %d 轮（%s） ==" % (args.max_rounds,
                                             "只规划" if args.plan_only else ("dry-run" if args.dry_run else "执行")))
    res = run_dual_loop(cfg, plan_fn, exec_fn, should_stop=lambda: os.path.exists(args.abort_file), log_fn=log_fn)
    print("\n== 结束：放置 %d，失败 %d，跳过 %d；原因：%s ==" % (res.placed, res.failed, res.skipped, res.stop_reason))
    return 0 if res.placed > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
