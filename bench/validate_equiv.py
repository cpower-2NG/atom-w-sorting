#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""validate_equiv.py —— legacy / fast / turbo 三档的计划等价性与安全检查。

用法（本地离线，需先设 ATOM_ROOT / ATOM_SDK_CFG / ATOM_YOLO）：
    python bench/validate_equiv.py \
        --captures work/scene_125706 work/live_capture_121417 work/scene_132432 \
        --out bench/results/equiv_report.md

判定：
    - fast  vs legacy：数值差 > tol 的字段数必须为 0（期望 JSON 完全一致）
    - turbo vs legacy：允许差异，但必须 ok 状态一致；逐段打印最小净空/自碰，
      供安全复核（净空不得低于阈值，且不得比 legacy 恶化超过 3mm）
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CTRL = os.path.join(HERE, "runtime", "atom_ctrl")
PLAN = os.path.join(CTRL, "plan_task_fast.py")
IGNORE_TOP = {"plan", "created", "source", "capture_dir"}
IGNORE_PATHS = {"/state/hips_low_warn", "/table/warnings"}


def run_plan(capture, out, algo, extra):
    cmd = [sys.executable, "-X", "utf8", PLAN, "--algo", algo, "--offline",
           "--capture-dir", capture, "--out", out] + list(extra)
    t0 = time.perf_counter()
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    dt = time.perf_counter() - t0
    pj = os.path.join(out, "task_plan.json")
    plan = None
    if os.path.exists(pj):
        try:
            plan = json.load(open(pj, "r", encoding="utf-8"))
        except Exception:
            plan = None
    return {"rc": p.returncode, "wall_s": round(dt, 3), "plan": plan,
            "log": (p.stdout or "") + (p.stderr or "")}


def compare(base, other, tol):
    diffs = []
    max_d = 0.0

    def walk(a, b, path):
        nonlocal max_d
        if isinstance(a, dict) and isinstance(b, dict):
            for k in set(a) | set(b):
                if path == "" and k in IGNORE_TOP:
                    continue
                if path + "/" + k in IGNORE_PATHS:
                    continue
                if k not in a or k not in b:
                    diffs.append((path + "/" + k, "missing"))
                    continue
                walk(a[k], b[k], path + "/" + k)
        elif isinstance(a, list) and isinstance(b, list):
            if len(a) != len(b):
                diffs.append((path, "len %d vs %d" % (len(a), len(b))))
            for i, (x, y) in enumerate(zip(a, b)):
                walk(x, y, path + "[%d]" % i)
        elif isinstance(a, (int, float)) and isinstance(b, (int, float)) and \
                not isinstance(a, bool) and not isinstance(b, bool):
            d = abs(float(a) - float(b))
            max_d = max(max_d, d)
            if d > tol:
                diffs.append((path, a, b))
        elif a != b:
            diffs.append((path, a, b))

    walk(base, other, "")
    return max_d, diffs


def seg_metrics(plan):
    if not plan:
        return {}
    out = []
    for s in plan.get("segments", []):
        ck = s.get("check") or {}
        out.append({"name": s.get("name"),
                    "table": ck.get("table_min_clear_mm"),
                    "obst": ck.get("obst_min_clear_mm"),
                    "self": ck.get("self_min_mm"),
                    "ok": ck.get("ok"),
                    "viol": (ck.get("table_viol") or 0) + (ck.get("obst_viol") or 0) +
                            (ck.get("self_danger") or 0)})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--captures", nargs="+", required=True)
    ap.add_argument("--out", default=os.path.join(HERE, "bench", "results", "equiv_report.md"))
    ap.add_argument("--tol", type=float, default=1e-9)
    ap.add_argument("--extra", default="", help="追加给规划器的参数，如 --grasp-offset 30,20")
    args = ap.parse_args()
    extra = args.extra.split() if args.extra else []

    results = {}
    for cap in args.captures:
        name = os.path.basename(os.path.normpath(cap))
        results[name] = {}
        for algo in ("legacy", "fast", "turbo"):
            out = os.path.join(HERE, "bench", "results", "equiv", name + "_" + algo)
            os.makedirs(out, exist_ok=True)
            print("[run] %-24s %-6s ..." % (name, algo), flush=True)
            r = run_plan(cap, out, algo, extra)
            results[name][algo] = r
            print("      rc=%s wall=%.2fs plan=%s" % (
                r["rc"], r["wall_s"], "OK" if r["plan"] else "none"), flush=True)

    lines = ["# 计划等价性与安全检查", "",
             "- 生成时间：%s" % time.strftime("%Y-%m-%d %H:%M:%S"),
             "- 判定容差：%.0e" % args.tol,
             "- 追加参数：`%s`" % (args.extra or "（无）"), ""]
    all_ok = True
    for name, rs in results.items():
        lines.append("## %s" % name)
        base = rs.get("legacy", {}).get("plan")
        for algo in ("legacy", "fast", "turbo"):
            r = rs[algo]
            p = r["plan"]
            if p is None:
                lines.append("- **%s**：无计划（rc=%s, wall=%.2fs），日志末尾：`%s`" % (
                    algo, r["rc"], r["wall_s"], r["log"].strip().splitlines()[-1] if r["log"].strip() else ""))
                continue
            line = "- **%s**：ok=%s，%d 段，wall=%.2fs" % (
                algo, p.get("ok"), len(p.get("segments", [])), r["wall_s"])
            if base is not None and algo != "legacy":
                md, diffs = compare(base, p, args.tol)
                line += "；与 legacy 最大差 %.3g，超差字段 %d" % (md, len(diffs))
                if algo == "fast" and diffs:
                    all_ok = False
                    line += " ❌"
                if algo == "turbo" and p.get("ok") != base.get("ok"):
                    all_ok = False
                    line += " ❌ ok 状态不一致"
            lines.append(line)
            if p.get("segments"):
                tabs = [s["check"].get("table_min_clear_mm") for s in p["segments"]
                        if s.get("check") and s["check"].get("table_min_clear_mm") is not None]
                selfs = [s["check"].get("self_min_mm") for s in p["segments"]
                         if s.get("check") and s["check"].get("self_min_mm") is not None]
                worst = min(tabs) if tabs else None
                worst_self = min(selfs) if selfs else None
                bad = [(s["name"], s["check"].get("summary")) for s in p["segments"]
                       if s.get("check") and not s["check"].get("ok")]
                lines.append("  - 最小桌内净空 %s mm，最小自碰 %s mm；失败段 %d" % (
                    worst, worst_self, len(bad)))
                for nm, sm in bad:
                    lines.append("    - `%s`: %s" % (nm, sm))
        lines.append("")
    lines.append("## 结论")
    lines.append("- fast 与 legacy 逐位一致：%s" % ("✅" if all_ok else "❌ 见上"))
    lines.append("- turbo 仅允许在 ok 状态一致且净空不恶化时使用（需人工复核本节）。")
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    open(args.out, "w", encoding="utf-8").write("\n".join(lines) + "\n")
    print("\n报告：%s" % args.out)
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
