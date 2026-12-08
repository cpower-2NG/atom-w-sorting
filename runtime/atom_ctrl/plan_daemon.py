#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plan_daemon.py —— 常驻规划进程（端到端周期优化用）。

为什么需要
    sort_loop 每瓶都新起一个 plan_task 子进程：Python 启动 + torch/ultralytics
    导入 + YOLO 权重加载约 5~7 秒，而真正的规划算法只要 1 秒左右。
    常驻进程把这部分只付一次。

协议
    stdin  每行一个 JSON：{"id": "...", "argv": ["--out", "...", ...]}
    stdout 每行一个 JSON：{"id": "...", "rc": 0, "elapsed_s": 1.2, "plan": ".../task_plan.json"}
    规划器自己的 stdout/stderr 写到 <out>/daemon.log，不污染协议。

用法
    python plan_daemon.py                 # 环境变量同 plan_task.py
    客户端见 plan_client.py；也可直接手工喂 JSON 行。

安全
    只调用原来的规划器 main()，不接 DDS 写通道；参数、输出格式与
    plan_task_fast.py --algo fast 完全一致（计划逐位一致）。
"""
from __future__ import annotations

import contextlib
import importlib.util
import json
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
IMPL = os.path.join(HERE, "fast", "plan_task_impl.py")


def _load_impl():
    spec = importlib.util.spec_from_file_location("plan_task_impl_daemon", IMPL)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["plan_task_impl_daemon"] = mod
    spec.loader.exec_module(mod)
    return mod


def _out_dir(argv):
    for i, a in enumerate(argv):
        if a == "--out" and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith("--out="):
            return a.split("=", 1)[1]
    return None


def main():
    # 常驻进程默认使用与 --algo fast 相同的策略（快速 IK + 保序候选）
    os.environ.setdefault("PLAN_IK", "fast")
    os.environ.setdefault("PLAN_LAZY", "0")
    os.environ.setdefault("FAST_IK_CPP", "1")
    # 让 pipeline_fast/pipeline 在预热阶段就能被导入（原 main() 里才加这些路径）
    root = os.environ.get("ATOM_ROOT", "/home/dobotpc2/atom_sorting")
    for p in (root, os.path.join(root, "atom_skill"), os.path.join(root, "scripts"),
              os.path.join(HERE, "fast")):
        if p not in sys.path:
            sys.path.insert(0, p)
    mod = _load_impl()
    proto_out = sys.stdout
    proto_in = sys.stdin

    # 预热：把 torch/YOLO 的导入成本放在第一次请求之前（可选）
    if os.environ.get("PLAN_DAEMON_PREWARM", "1") not in ("0", "false", "no"):
        try:
            import pipeline_fast as _pf  # noqa: F401
        except Exception:
            pass

    for line in proto_in:
        line = line.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except Exception as e:
            proto_out.write(json.dumps({"id": None, "rc": 2, "error": "bad json: %s" % e}) + "\n")
            proto_out.flush()
            continue
        rid = req.get("id")
        argv = [str(v) for v in (req.get("argv") or [])]
        out = _out_dir(argv)
        log_path = req.get("log")
        if not log_path and out:
            log_path = os.path.join(out, "daemon.log")
        t0 = time.perf_counter()
        rc = 1
        err = None
        try:
            old_argv = sys.argv
            sys.argv = ["plan_task_impl.py"] + argv
            try:
                if log_path:
                    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
                    with open(log_path, "w", encoding="utf-8") as lf, \
                            contextlib.redirect_stdout(lf), contextlib.redirect_stderr(lf):
                        rc = int(mod.main())
                else:
                    with open(os.devnull, "w") as dn, contextlib.redirect_stdout(dn):
                        rc = int(mod.main())
            except SystemExit as e:
                rc = int(e.code) if isinstance(e.code, int) else 2
            except Exception:
                err = traceback.format_exc()
                if log_path:
                    with open(log_path, "a", encoding="utf-8") as lf:
                        lf.write("\n[DAEMON-EXCEPTION]\n" + err)
                rc = 1
            finally:
                sys.argv = old_argv
        except Exception:
            err = traceback.format_exc()
            rc = 1
        plan_path = os.path.join(out, "task_plan.json") if out else None
        if plan_path and not os.path.exists(plan_path):
            plan_path = None
        resp = {"id": rid, "rc": rc, "elapsed_s": round(time.perf_counter() - t0, 3),
                "plan": plan_path}
        if err:
            resp["error"] = err.splitlines()[-1]
        proto_out.write(json.dumps(resp, ensure_ascii=False) + "\n")
        proto_out.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
