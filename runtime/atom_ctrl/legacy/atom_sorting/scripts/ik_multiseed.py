# -*- coding: utf-8 -*-
"""在 task_planner 里绕过 ik_arm 的"首个收敛即返回"，
用多 seed 扫描 + 选最优解（误差最小 + 关节行程最短）

ik_arm 的原实现：seeds 里第一个满足容差的立即 return，
所以主 seed（当前关节角）只要勉强够到就用了，不会比较其它 seed。
对投放这种"要伸到远处篮子"的场景，往往需要换个 seed 才解得好。
"""
from __future__ import annotations
import math
import numpy as np

PREF_SEEDS_LEFT = [
    [-15.0, 20.0, 15.0, -45.0, 0.0, 0.0, 0.0],
    [25.0, 5.0, -15.0, -20.0, 15.0, 0.0, 0.0],
    [-45.0, 30.0, 25.0, -60.0, 0.0, 10.0, 0.0],
    [10.0, 15.0, -25.0, -70.0, 20.0, 0.0, 0.0],
]
PREF_SEEDS_RIGHT = [
    [-15.0, -20.0, -15.0, -45.0, 0.0, 0.0, 0.0],
    [25.0, -5.0, 15.0, -20.0, -15.0, 0.0, 0.0],
    [-45.0, -30.0, -25.0, -60.0, 0.0, 10.0, 0.0],
    [10.0, -15.0, 25.0, -70.0, -20.0, 0.0, 0.0],
]


def solve_best(kin, arm, pose6, seeds_deg, waist_deg, position_only=True,
               pos_tol=3.0, max_iters=200):
    """多 seed 扫描，返回误差最小的那个解。

    返回 (IKResult | None, info)
    """
    arm = kin._norm_arm(arm)
    best = None
    tried = 0
    for sd in seeds_deg:
        tried += 1
        try:
            r = kin.ik_arm(arm, pose6, q_seed_deg=sd, waist_q_deg=waist_deg,
                           use_tcp=True, position_only=position_only,
                           max_iters=max_iters)
        except Exception:
            continue
        if not r.success:
            continue
        score = r.pos_err_mm + (0.0 if position_only else r.rot_err_deg * 3.0)
        if best is None or score < best[0]:
            best = (score, r)
    if best is None:
        return None, {"tried": tried}
    return best[1], {"tried": tried, "score": round(best[0], 3)}


def default_seeds(arm, q_seed_deg):
    pre = PREF_SEEDS_LEFT if "left" in arm else PREF_SEEDS_RIGHT
    return [list(q_seed_deg)] + pre
