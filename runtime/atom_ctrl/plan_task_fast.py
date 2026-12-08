#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plan_task_fast.py v3 —— 感知/规划快路径入口（基线：2026-12-05 的 plan_task.py）。

v3 与 12-05 版 plan_task.py 逐位一致（右/左臂/准备位起步三组离线对比，最大差 0）：
分臂偏置（真实世界语义）、`--park ready` 准备位、`--lift-skip-clear` 高位起步、`--lift-side`、
pre_hover 同高横移修复、零长段丢弃。

v2 合并了现网左臂镜像/--arm left、TM、BOTTLE_LIFT_TOL=-10、q_home、短抬肘角放开，
并加入 P4 hips / P5 平面一致性告警（只告警，不改轨迹）。

用法与原 plan_task.py 完全一致，只多一个开关：

    python plan_task_fast.py --algo fast   ...   # 默认：C++ IK + 保序，计划与 plan_task.py 逐位一致（右/左臂）
    python plan_task_fast.py --algo turbo  ...   # 最快：C++ IK + 惰性候选，计划可能不同
    python plan_task_fast.py --algo cpp    ...   # fast 的别名（显式要求 C++）
    python plan_task_fast.py --algo legacy ...   # 冻结快照：12-04 16:56 的规划器（不含 12-05 新策略，
                                                 #   只用于回归对照，不再是 fast 的等价基线）

环境变量仍沿用原约定：
    ATOM_ROOT       机器人侧 atom_sorting 目录（PC2 上默认 /home/dobotpc2/atom_sorting）
    ATOM_SDK_CFG    jointLimit.json / atomW_controlParams.json 所在目录
    ATOM_YOLO       YOLO 权重路径

legacy 模式为了本地可离线复现，若 ATOM_ROOT 未设置，会自动指向
work/opt_perf/legacy/atom_sorting（含归档的 pipeline/kinematics/config）。
"""
from __future__ import annotations

import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LEGACY_ROOT = os.path.join(HERE, "legacy", "atom_sorting")
FAST_IMPL = os.path.join(HERE, "fast", "plan_task_impl.py")


def _pop_algo(argv):
    algo = "fast"
    out = [argv[0]]
    i = 1
    while i < len(argv):
        a = argv[i]
        if a == "--algo":
            if i + 1 >= len(argv):
                raise SystemExit("--algo 需要参数 fast|legacy")
            algo = argv[i + 1]
            i += 2
            continue
        if a.startswith("--algo="):
            algo = a.split("=", 1)[1]
            i += 1
            continue
        out.append(a)
        i += 1
    if algo not in ("fast", "turbo", "cpp", "legacy"):
        raise SystemExit("--algo 只支持 fast|turbo|cpp|legacy，收到 %r" % algo)
    return algo, out


def main():
    algo, argv = _pop_algo(sys.argv)
    sys.argv = argv
    if HERE not in sys.path:            # -I 模式：fast/ 里的 impl 需要原子目录的 sdk_limits
        sys.path.insert(0, HERE)
    if algo == "legacy":
        if not os.environ.get("ATOM_ROOT"):
            os.environ["ATOM_ROOT"] = LEGACY_ROOT
        if not os.environ.get("ATOM_SDK_CFG"):
            cfg = os.path.join(HERE, "legacy", "sdk_config")
            if os.path.isdir(cfg):
                os.environ["ATOM_SDK_CFG"] = cfg
        if not os.environ.get("ATOM_YOLO"):
            model = os.path.join(LEGACY_ROOT, "models", "best_atomw_v3.pt")
            if os.path.exists(model):
                os.environ["ATOM_YOLO"] = model
        runpy.run_path(os.path.join(LEGACY_ROOT, "scripts", "plan_task.py"), run_name="__main__")
    else:
        # fast  ：快速 IK + 保序候选 + 快速包络/自碰撞/感知
        #         -> 计划与旧版逐位一致（实测 JSON 完全相同），推荐上机
        # turbo ：快速 IK + 惰性候选 -> 计划可能落在不同等效解，最快，需按新计划做安全复核
        # fast / cpp：C++ IK + 保序候选 -> 计划与旧版逐位一致（无 C++ 库时自动回退 Python）
        # turbo      ：C++ IK + 惰性候选 -> 最快，计划可能落在不同等效解
        os.environ.setdefault("PLAN_IK", "fast")
        os.environ.setdefault("PLAN_LAZY", "1" if algo == "turbo" else "0")
        os.environ.setdefault("FAST_IK_CPP", "1")
        runpy.run_path(FAST_IMPL, run_name="__main__")


if __name__ == "__main__":
    main()
