#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""speed_sweep.py —— 离线速度扫描：给一份 task_plan.json，算每段在 8/10/12/16/20°/s 下的
关节峰值、TCP 线速度/加速度、手姿态角速度，以及"如果所有段都用这个 cap"的总时长。

用途：回答"还能不能更快、每段最大多少"。注意：这是**运动学/动力学代理**，不是伺服稳定性实测；
真正的上限还受保持器跟踪误差（中止 8°）、抓取/投放接触精度约束。判定建议：
  - TCP 加速度 < 0.1 g 且 手角速度 < 60°/s：动力学上很轻，瓶颈在控制/接触；
  - 贴瓶/贴桌段（pre->grasp、pre_hover_low->pre_approach、grasp->lift_short、over->hover）
    即使动力学很轻，也不要超过 fine 8~10：跟踪滞后会直接变成抓取位偏差（Y_w 闸门 ±5 mm）。

用法（PC2 或本机离线）：
    ATOM_ROOT=... ATOM_SDK_CFG=... python -I -X utf8 bench/speed_sweep.py <task_plan.json> [--caps 8,10,12,16,20]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DEFAULT_ROOT = os.path.join(ROOT, "runtime", "atom_sorting")
ATOM_ROOT = os.environ.get("ATOM_ROOT", DEFAULT_ROOT)
sys.path.insert(0, ATOM_ROOT)
sys.path.insert(0, os.path.join(ATOM_ROOT, "atom_skill"))

import yaml  # noqa: E402
from atom_skill.kinematics import AtomKinematics  # noqa: E402


def rot_deg(Ra, Rb):
    c = (float(np.trace(Ra.T @ Rb)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def smoothstep(t):
    return 3.0 * t * t - 2.0 * t * t * t


def seg_metrics(kin, arm, q0, q1, cap, waist, n=80):
    dmax = max(abs(a - b) for a, b in zip(q0, q1))
    if dmax < 0.05:
        return None
    dur = max(1.2, 1.5 * dmax / cap) * 1.02
    ts = np.linspace(0.0, 1.0, n + 1)
    P, R = [], []
    for t in ts:
        s = smoothstep(t)
        q = [a + (b - a) * s for a, b in zip(q0, q1)]
        T = kin.fk_arm_se3(arm, np.radians(q), waist_q_rad=np.radians(waist), use_tcp=True)
        P.append(T[:3, 3].copy())
        R.append(T[:3, :3].copy())
    P = np.array(P)
    dt = dur / n
    v = np.linalg.norm(np.diff(P, axis=0), axis=1) / dt
    a = np.linalg.norm(np.diff(P, n=2, axis=0), axis=1) / (dt * dt)
    w = np.array([rot_deg(R[i], R[i + 1]) for i in range(len(R) - 1)]) / dt
    return {"dmax": dmax, "dur": dur, "v_tcp": float(v.max()), "a_tcp": float(a.max()),
            "w_hand": float(w.max()), "a_g": float(a.max() / 9.81)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("plan")
    ap.add_argument("--caps", default="8,10,12,16,20")
    args = ap.parse_args()
    caps = [float(x) for x in args.caps.split(",") if x.strip()]
    plan = json.load(open(args.plan, encoding="utf-8"))
    arm = "left_arm" if plan.get("arm") == "left" else "right_arm"
    waist = float((plan.get("state") or {}).get("waist_deg", 0.0))
    cfg = yaml.safe_load(open(os.path.join(ATOM_ROOT, "config", "robot_config.yaml"), encoding="utf-8"))
    kin = AtomKinematics.from_config(cfg)

    print("计划 %s  arm=%s  段数=%d" % (args.plan, plan.get("arm"), len(plan.get("segments", []))))
    print("cap  |  总时长(全段统一)  |  最大TCP速度 | 最大TCP加速度 | 最大手角速度")
    for c in caps:
        tot = 0.0
        vmax = amax = wmax = 0.0
        for s in plan.get("segments", []):
            m = seg_metrics(kin, arm, s["q0_deg"], s["q1_deg"], c, waist)
            if not m:
                continue
            tot += m["dur"]
            vmax, amax, wmax = max(vmax, m["v_tcp"]), max(amax, m["a_tcp"]), max(wmax, m["w_hand"])
        print("%4.0f | %8.1f s          | %8.2f m/s  | %8.2f m/s²  | %7.0f °/s" % (c, tot, vmax, amax, wmax))

    print("\n逐段（cap=12 / 16 / 20 的时长、TCP 加速度）：")
    print("%-26s %-7s %5s | %6s %6s %6s | %6s %6s %6s | %s" % (
        "段", "class", "dmax", "d12", "d16", "d20", "a12", "a16", "a20", "备注"))
    near = {"pre->grasp", "pre_hover_low->pre_approach", "grasp->lift_short", "over->hover",
            "short->rise", "pre_hover->pre_hover_low"}
    for s in plan.get("segments", []):
        base = s["name"].split("#")[0]
        row = [seg_metrics(kin, arm, s["q0_deg"], s["q1_deg"], c, waist) for c in (12, 16, 20)]
        if any(r is None for r in row):
            continue
        note = []
        if base in near:
            note.append("贴瓶/贴桌，保持 fine")
        if s.get("holding"):
            note.append("持瓶")
        if base in ("rise->over",):
            note.append("可 carry")
        print("%-26s %-7s %5.1f | %6.1f %6.1f %6.1f | %6.2f %6.2f %6.2f | %s" % (
            s["name"], s.get("motion_class", "fine"), s["dmax_deg"],
            row[0]["dur"], row[1]["dur"], row[2]["dur"],
            row[0]["a_g"], row[1]["a_g"], row[2]["a_g"], "、".join(note)))
    print("\n注：a_g = TCP 峰值加速度 / g。动力学代理 <0.1g 说明瓶颈不在惯性；"
          "贴瓶/贴桌段的真正上限是跟踪误差变成抓取位偏差（Y_w 闸门 ±5 mm），不要只看加速度。")


if __name__ == "__main__":
    main()
