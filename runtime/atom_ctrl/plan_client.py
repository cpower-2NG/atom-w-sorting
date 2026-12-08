# -*- coding: utf-8 -*-
"""plan_client.py —— 常驻规划进程的客户端（供 sort_loop_fast / 基准脚本使用）。"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DAEMON = os.path.join(HERE, "plan_daemon.py")


class PlanDaemonClient:
    """启动 plan_daemon.py 并通过 JSON-lines 协议发请求。"""

    def __init__(self, python: str = None, daemon: str = DAEMON, env: dict = None,
                 cwd: str = None):
        self.python = python or sys.executable
        e = dict(os.environ)
        if env:
            e.update(env)
        self.proc = subprocess.Popen(
            [self.python, "-X", "utf8", daemon],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", errors="replace", bufsize=1, env=e, cwd=cwd,
        )
        self._seq = 0

    def plan(self, argv, timeout: float = 900.0) -> dict:
        self._seq += 1
        rid = "req-%d" % self._seq
        req = {"id": rid, "argv": list(argv)}
        t0 = time.perf_counter()
        try:
            self.proc.stdin.write(json.dumps(req, ensure_ascii=False) + "\n")
            self.proc.stdin.flush()
        except Exception as e:
            return {"id": rid, "rc": 1, "error": "daemon stdin closed: %s" % e,
                    "elapsed_s": round(time.perf_counter() - t0, 3), "plan": None}
        line = self.proc.stdout.readline()
        if not line:
            err = ""
            try:
                err = self.proc.stderr.read()
            except Exception:
                pass
            return {"id": rid, "rc": 1, "error": "daemon died: %s" % err[-500:],
                    "elapsed_s": round(time.perf_counter() - t0, 3), "plan": None}
        try:
            resp = json.loads(line)
        except Exception as e:
            return {"id": rid, "rc": 1, "error": "bad daemon response %r: %s" % (line[:200], e),
                    "elapsed_s": round(time.perf_counter() - t0, 3), "plan": None}
        resp["wall_s"] = round(time.perf_counter() - t0, 3)
        return resp

    def close(self):
        try:
            if self.proc.poll() is None:
                self.proc.stdin.close()
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=5)
                except Exception:
                    self.proc.kill()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


if __name__ == "__main__":
    # 手工测试：python plan_client.py --offline --capture-dir ... --out ...
    with PlanDaemonClient() as c:
        r = c.plan(sys.argv[1:])
        print(json.dumps(r, ensure_ascii=False, indent=2))
        print("rc=%s elapsed=%ss" % (r.get("rc"), r.get("elapsed_s")))
