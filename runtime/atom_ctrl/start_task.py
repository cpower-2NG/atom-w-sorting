#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""start_task.py —— 一键启动完整分拣任务（规划 + 预检 + 执行，无中途检查点）。

设计目标
    - 一条命令完成：现场规划 → 执行器预检 → `task_run.py --go` 全程执行；
    - **不添加 `--stop-after` / `--from`**，不会在 preshape/approach/insert/... 处停下来等人；
    - 仍保留安全闸门：task_run 的预检、每段到位/保持/夹持/松手关卡照旧；失败会停；
    - 不启动/停止保持器，不切 FSM；要求现场已经处于 HOLD + FSM=2；
    - 中止仍可用 `touch /tmp/atom_task_abort`。

用法（PC2）：
    ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/start_task.py \
      --target-cls orange_bottle --arm right \
      --grasp-offset 10,0 --speed 8 --transit-speed 16

    # 只看计划，不执行
    ... start_task.py --plan-only

    # 规划 + 执行器 dry-run（不发送 --go）
    ... start_task.py --dry-run

默认：
    - 优先用 `~/atom_ctrl/plan_task_fast.py --algo fast`；不存在则回退 `plan_task.py`；
    - 规划 Python：`~/miniforge3/envs/Atom/bin/python`；执行 Python：`~/atom_calib_clean/.venv/bin/python`；
    - 输出：`~/atom_ctrl/plans/launch_<时间>`；日志：`~/atom_ctrl/logs/launch_<时间>.log`；
    - 默认不传 `--grasp-offset`，用 calibration.yaml 的 grasp_offsets[类][臂]（右 30,15 / 左 30,-15，
      来自 12-04 单臂最稳配方）；要更浅的侧抓可显式 `--grasp-offset 10,0`。
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import subprocess
import sys
import time

HOME = os.path.expanduser("~")
CTRL = os.path.join(HOME, "atom_ctrl")
DEFAULT_FAST = os.path.join(CTRL, "plan_task_fast.py")
DEFAULT_ORIG = os.path.join(CTRL, "plan_task.py")
DEFAULT_EXEC = os.path.join(CTRL, "task_run.py")
DEFAULT_PLAN_PY = os.path.join(HOME, "miniforge3", "envs", "Atom", "bin", "python")
DEFAULT_EXEC_PY = os.path.join(HOME, "atom_calib_clean", ".venv", "bin", "python")
LOCK = "/tmp/atom_task_launch.lock"
ABORT = "/tmp/atom_task_abort"


def _resolve(explicit, default):
    if explicit:
        return os.path.abspath(os.path.expanduser(explicit))
    return default


def _python(explicit, default):
    if explicit:
        p = os.path.expanduser(explicit)
        if os.path.exists(p):
            return os.path.abspath(p)
        w = shutil.which(explicit)
        if w:
            return w
        return os.path.abspath(p)
    return default if os.path.exists(default) else sys.executable


def _run(cmd, log_path, timeout_s, echo=True):
    """执行并实时 tee 到日志；返回 (rc, elapsed)。超时返回 124。"""
    t0 = time.perf_counter()
    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    with open(log_path, "w", encoding="utf-8") as lf:
        lf.write("$ %s\n\n" % " ".join(cmd))
        lf.flush()
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, encoding="utf-8", errors="replace", bufsize=1)
        timed_out = False
        try:
            for line in p.stdout:
                lf.write(line)
                lf.flush()
                if echo:
                    print(line, end="")
                if timeout_s and (time.perf_counter() - t0) > timeout_s:
                    timed_out = True
                    p.kill()
                    break
            rc = p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            rc = 124
        except KeyboardInterrupt:
            p.send_signal(2)
            try:
                rc = p.wait(timeout=5)
            except Exception:
                p.kill()
                rc = 130
        if timed_out:
            rc = 124
            lf.write("\n[TIMEOUT] %.0fs\n" % timeout_s)
    return rc, round(time.perf_counter() - t0, 2)


def _read_plan(path):
    try:
        return json.load(open(path, "r", encoding="utf-8"))
    except Exception:
        return None


def _has_arg(args, name):
    return any(a == name or a.startswith(name + "=") for a in args)


def _strip_go(args):
    out = []
    i = 0
    while i < len(args):
        if args[i] == "--go":
            i += 1
            continue
        out.append(args[i])
        i += 1
    return out


def main():
    ap = argparse.ArgumentParser(description="一键启动完整分拣任务（无中途检查点）")
    ap.add_argument("--target-cls", default="orange_bottle")
    ap.add_argument("--arm", choices=("right", "left"), default="right")
    ap.add_argument("--grasp-offset", default=None,
                    help="抓取偏置 dx,dy[,dz] mm（真实世界基座系、该臂自己的方向）。不给则用 calibration.yaml 的 "
                         "grasp_offsets[类][臂]（12-04 单臂最稳配方：右 30,15 / 左 30,-15）；传空串表示不用")
    ap.add_argument("--speed", type=float, default=8.0, help="fine 峰值角速度（≤16）")
    ap.add_argument("--transit-speed", type=float, default=16.0, help="transit 峰值角速度（≤16）")
    ap.add_argument("--algo", choices=("fast", "turbo"), default="fast",
                    help="plan_task_fast.py 的模式；默认 fast（计划与现网逐位一致）")
    ap.add_argument("--plan-script", default=None, help="覆盖规划器路径")
    ap.add_argument("--exec-script", default=None, help="覆盖执行器路径")
    ap.add_argument("--plan-python", default=None, help="规划解释器")
    ap.add_argument("--exec-python", default=None, help="执行解释器")
    ap.add_argument("--out-root", default=os.path.join(CTRL, "plans"))
    ap.add_argument("--log-dir", default=os.path.join(CTRL, "logs"))
    ap.add_argument("--plan-args", default="", help="追加给规划器的参数（整串）")
    ap.add_argument("--exec-args", default="", help="追加给执行器的参数（整串，禁止 --stop-after/--from）")
    ap.add_argument("--offline-capture", default=None,
                    help="仅测试：用该采集目录规划（自动 --offline --capture-dir；只能配 --plan-only/--dry-run）")
    ap.add_argument("--plan-only", action="store_true", help="只规划，不预检/不执行")
    ap.add_argument("--dry-run", action="store_true", help="规划 + 执行器预检，不 --go")
    ap.add_argument("--allow-low-hips", action="store_true",
                    help="允许 hips<515 继续（默认预检阶段直接拒绝）")
    ap.add_argument("--no-auto-retreat", action="store_true", help="不传执行器 --auto-retreat")
    ap.add_argument("--plan-timeout", type=float, default=600.0)
    ap.add_argument("--exec-timeout", type=float, default=3600.0)
    ap.add_argument("--force", action="store_true", help="忽略已有启动锁")
    ap.add_argument("--no-lock", action="store_true", help="不建启动锁（不推荐）")
    ap.add_argument("--echo", dest="echo", action="store_true", default=True)
    ap.add_argument("--quiet", dest="echo", action="store_false")
    args = ap.parse_args()

    # ---- 参数/路径 ----
    plan_script = _resolve(args.plan_script, DEFAULT_FAST if os.path.exists(DEFAULT_FAST) else DEFAULT_ORIG)
    exec_script = _resolve(args.exec_script, DEFAULT_EXEC)
    plan_py = _python(args.plan_python, DEFAULT_PLAN_PY)
    exec_py = _python(args.exec_python, DEFAULT_EXEC_PY)
    if not os.path.exists(plan_script):
        raise SystemExit("[BLOCK] 规划器不存在：%s" % plan_script)
    if not args.plan_only and not os.path.exists(exec_script):
        raise SystemExit("[BLOCK] 执行器不存在：%s" % exec_script)
    is_fast = os.path.basename(plan_script) == "plan_task_fast.py"
    if is_fast:
        fast_dir = os.path.join(os.path.dirname(plan_script), "fast")
        if not os.path.isdir(fast_dir):
            raise SystemExit("[BLOCK] %s 存在但缺少同目录 fast/ 包" % plan_script)

    plan_args = shlex.split(args.plan_args or "")
    exec_args = shlex.split(args.exec_args or "")
    if _has_arg(exec_args, "--stop-after") or _has_arg(exec_args, "--from"):
        raise SystemExit("[BLOCK] 一键启动不允许 --stop-after/--from（会中途停下）")
    if args.offline_capture and not (args.plan_only or args.dry_run):
        raise SystemExit("[BLOCK] --offline-capture 只能配 --plan-only/--dry-run，不能上机执行")
    if os.path.exists(ABORT):
        raise SystemExit("[BLOCK] 存在中止文件 %s；确认后删除再启动" % ABORT)

    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.join(args.out_root, "launch_" + stamp)
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(args.log_dir, exist_ok=True)
    main_log = os.path.join(args.log_dir, "launch_%s.log" % stamp)
    plan_log = os.path.join(args.log_dir, "launch_%s_plan.log" % stamp)
    exec_log = os.path.join(args.log_dir, "launch_%s_exec.log" % stamp)

    # ---- 启动锁 ----
    lock_owned = False
    if not args.no_lock:
        if os.path.exists(LOCK):
            try:
                old = int(open(LOCK, encoding="utf-8").read().strip())
                alive = True
                try:
                    os.kill(old, 0)
                except OSError:
                    alive = False
                if alive and not args.force:
                    raise SystemExit("[BLOCK] 已有启动进程 PID=%s（锁 %s）；确认后加 --force 或删锁" % (old, LOCK))
            except (ValueError, OSError):
                pass
            if not args.force:
                raise SystemExit("[BLOCK] 锁文件 %s 存在但无法确认；确认后加 --force 或删锁" % LOCK)
        open(LOCK, "w", encoding="utf-8").write(str(os.getpid()))
        lock_owned = True

    def log(msg):
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), msg)
        print(line)
        with open(main_log, "a", encoding="utf-8") as f:
            f.write(line + "\n")

    try:
        log("启动：plan=%s  exec=%s" % (plan_script, exec_script))
        log("目标=%s  arm=%s  offset=%s  speed=%.1f/%.1f  out=%s" % (
            args.target_cls, args.arm, args.grasp_offset or "(none)", args.speed, args.transit_speed, out_dir))

        # ---- 1. 规划 ----
        cmd = [plan_py, "-I", "-X", "utf8", plan_script, "--out", out_dir,
               "--target-cls", args.target_cls, "--arm", args.arm,
               "--speed", str(args.speed), "--transit-speed", str(args.transit_speed)]
        if is_fast:
            cmd += ["--algo", args.algo]
        if args.grasp_offset:
            cmd += ["--grasp-offset", args.grasp_offset]
        if args.offline_capture:
            cmd += ["--offline", "--capture-dir", os.path.abspath(os.path.expanduser(args.offline_capture))]
        cmd += plan_args
        rc, dt = _run(cmd, plan_log, args.plan_timeout, echo=args.echo)
        log("规划返回 rc=%s  %.2fs  日志=%s" % (rc, dt, plan_log))
        plan_file = os.path.join(out_dir, "task_plan.json")
        if rc != 0 or not os.path.exists(plan_file):
            log("[FAIL] 规划失败/无计划，终止")
            return 3
        plan = _read_plan(plan_file)
        if plan is None:
            log("[FAIL] task_plan.json 无法解析")
            return 3
        if not plan.get("ok"):
            log("[FAIL] 计划 ok=False，终止（见 %s）" % plan_log)
            return 3
        if plan.get("arm") not in (None, args.arm):
            log("[FAIL] 计划 arm=%s 与启动 --arm=%s 不一致" % (plan.get("arm"), args.arm))
            return 3
        g = plan.get("geometry") or {}
        _offp = g.get("grasp_offset_plan") or [0.0, 0.0, 0.0]      # 规划帧（左臂 y 已镜像）；等效手系要用这个
        log("计划 ok=True  段数=%d  offset=%s（真实世界）  预期真实手系 X_w≈%.1f/Y_w≈%.1f" % (
            len(plan.get("segments", [])), g.get("grasp_offset"),
            float(g.get("x_w") or 0.0) - _offp[0], float(g.get("y_w") or 0.0) - _offp[1]))
        warns = (plan.get("table") or {}).get("warnings") or []
        if warns:
            log("[WARN] 桌面平面：%s" % "；".join(warns))
        if (plan.get("state") or {}).get("hips_low_warn"):
            if not args.allow_low_hips:
                log("[BLOCK] hips<515：P4 风险；先按 SOP 调高，或加 --allow-low-hips 强制继续")
                return 2
            log("[WARN] hips<515：已按 --allow-low-hips 继续")

        if args.plan_only:
            log("完成：--plan-only，计划=%s" % plan_file)
            return 0

        # ---- 2. 执行器预检（不带 --go） ----
        pre_args = _strip_go(exec_args)
        cmd = [exec_py, "-I", "-X", "utf8", exec_script, "--plan", plan_file] + pre_args
        rc, dt = _run(cmd, exec_log, args.plan_timeout, echo=args.echo)
        log("预检返回 rc=%s  %.2fs" % (rc, dt))
        if rc != 0:
            log("[FAIL] 预检未通过，终止（见 %s）" % exec_log)
            return 2
        if args.dry_run:
            log("完成：--dry-run 预检通过，未发送 --go；计划=%s" % plan_file)
            return 0

        # ---- 3. 全程执行（绝不加 --stop-after） ----
        run_args = list(exec_args)
        if not any(a == "--auto-retreat" for a in run_args) and not args.no_auto_retreat:
            run_args.append("--auto-retreat")
        cmd = [exec_py, "-I", "-X", "utf8", exec_script, "--plan", plan_file, "--go"] + run_args
        log("执行：%s" % " ".join(cmd))
        rc, dt = _run(cmd, exec_log, args.exec_timeout, echo=args.echo)
        log("执行返回 rc=%s  %.2fs  日志=%s" % (rc, dt, exec_log))
        if rc == 0:
            log("完成：TASK-DONE；计划=%s" % plan_file)
        else:
            log("[FAIL] 执行失败 rc=%s；计划=%s" % (rc, plan_file))
        return 0 if rc == 0 else 4
    finally:
        if lock_owned:
            try:
                os.remove(LOCK)
            except OSError:
                pass


if __name__ == "__main__":
    sys.exit(main())
