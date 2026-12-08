#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P2 闸门语义的离线验收。

注意：现网 task_run.py 已于 2026-12-04 18:09 自己上了等效修复（md5 c459a49f...），
本测试直接验证当前 `gate_holding` 的语义；`task_run_p2_gate_holding.patch` 仅作为
7aacba 历史版本的补丁留档，不要再往当前文件上套。

运行：
    python -I -X utf8 patches/test_gate_holding_p2.py
不触碰现网 task_run.py，只读导入。
"""
from __future__ import annotations

import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))                 # .../work
TASK_RUN = os.path.join(WS, "grasp_integration", "task_run.py")
HOLD_CMD_DIR = os.path.join(WS, "ctrl_1920")


def _load_current():
    sys.path.insert(0, HOLD_CMD_DIR)
    spec = importlib.util.spec_from_file_location("task_run_current", TASK_RUN)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    TR = _load_current()
    ok_all = []

    def check(name, cond, detail=""):
        ok_all.append(bool(cond))
        print("  %s %s %s" % ("PASS" if cond else "FAIL", name, ("— " + detail) if detail else ""))

    # 17:00 真机现场：四指接触，第 0 指回到 74.7，其余三指仍 100~109
    ok, why = TR.gate_holding([74.7, 108.6, 100.9, 109.3, 53.0, 90.0], 75.0, [0, 1, 2, 3])
    check("4 指接触、1 指回闭 → 仍通过（P2 核心）", ok, why)

    # 4 指接触、3 指回闭 → 只剩 1 根被挡，应失败
    ok, why = TR.gate_holding([74.7, 76.0, 75.0, 75.0, 53.0, 90.0], 75.0, [0, 1, 2, 3])
    check("4 指接触、3 指回闭 → 失败", not ok, why)

    # 原有 2 指接触、1 指回闭 → 只剩 1 根被挡，应失败（与原测试一致）
    ok, why = TR.gate_holding([118.0, 76.0, 75.0, 75.0, 38.0, 90.0], 75.0, [0, 1])
    check("2 指接触、1 指回闭 → 失败", not ok, why)

    # 原有 2 指都仍被挡 → 通过
    ok, why = TR.gate_holding([118.0, 104.0, 75.0, 75.0, 38.0, 90.0], 75.0, [0, 1])
    check("2 指接触都仍被挡 → 通过", ok, why)

    # 无接触记录 → 失败
    ok, why = TR.gate_holding([118.0, 104.0, 75.0, 75.0, 38.0, 90.0], 75.0, [])
    check("无接触记录 → 失败", not ok, why)

    # 读不到手状态 → 失败
    ok, why = TR.gate_holding(None, 75.0, [0, 1])
    check("读不到手状态 → 失败", not ok, why)

    n_fail = sum(1 for v in ok_all if not v)
    print("\n合计 %d 项，失败 %d 项" % (len(ok_all), n_fail))
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
