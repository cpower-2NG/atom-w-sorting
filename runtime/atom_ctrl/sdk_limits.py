# -*- coding: utf-8 -*-
"""SDK 关节限位的唯一读取/映射入口（2026-12-05）。

之前三处各自读 jointLimit.json、各自记下标：
  - ctrl_hold.load_limits()：17 轴（12+j），文件序；
  - task_run.sdk_limits_bad()：曾固定用右臂 20..26，左臂会被右肘 206.3° 放行；
  - plan_task.sdk_limits_ok()：右臂用 20..26；左臂在镜像帧里用"左限位按 S 镜像"。
本模块把"文件路径 + 左右臂文件下标 + 镜像到规划帧"收在一处，三边只调用，不再各自抄下标。

约定：
  - 文件序：13..19 = 左臂，20..26 = 右臂（与 ctrl_hold 的 12+j 一致）；
  - `arm_pairs_deg(arm)` 返回**该臂真实世界**的 7 对限位（deg）；
  - `mirrored_pairs_deg(arm)` 返回把该臂限位映射到"右臂规划帧"的 7 对（左臂规划用）：
    q_plan = S∘q_arm，S=[1,−1,−1,1,−1,1,−1]；S=−1 的关节上下限对调取负。
"""
from __future__ import annotations

import json
import math
import os

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
ARM_J0 = {"left_arm": 13, "right_arm": 20}
S_MIRROR = (1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0)


def _norm(arm: str) -> str:
    return "left_arm" if str(arm).lower().startswith("left") else "right_arm"


def limits_path() -> str:
    """ATOM_SDK_CFG 优先（离线镜像/PC2 非默认 SDK 路径），否则用 PC2 默认路径。"""
    cfg = os.environ.get("ATOM_SDK_CFG")
    if cfg:
        return os.path.join(cfg, "jointLimit.json")
    return os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json")


def load_raw(path=None):
    with open(path or limits_path(), "r", encoding="utf-8") as f:
        return json.load(f)


def arm_pairs_deg(arm: str, raw=None):
    """该臂真实世界 7 对限位 (lo, hi) deg。"""
    raw = raw if raw is not None else load_raw()
    j0 = ARM_J0[_norm(arm)]
    return [(float(raw[j0 + k]["min_angle"]) * R2D, float(raw[j0 + k]["max_angle"]) * R2D) for k in range(7)]


def mirrored_pairs_deg(arm: str, raw=None):
    """该臂限位 → 右臂规划帧（左臂镜像规划用）。"""
    pairs = arm_pairs_deg(arm, raw)
    out = []
    for k, (lo, hi) in enumerate(pairs):
        out.append((lo, hi) if S_MIRROR[k] > 0 else (-hi, -lo))
    return out


def check_deg(q7_deg, pairs, tol_out: float = 0.0, margin: float = 0.5):
    """7 关节是否在给定限位内；返回问题列表（空 = 通过）。

    margin：两端各留的余量（deg）。tol_out：两端各放宽多少（只用于"起始姿态已在限位外"的实机工况）。
    """
    bad = []
    for k, (lo, hi) in enumerate(pairs):
        t = float(q7_deg[k])
        if not (lo + margin - tol_out <= t <= hi - margin + tol_out):
            bad.append("j%d=%.1f°∉[%.1f°,%.1f°]" % (k + 1, t, lo, hi))
    return bad
