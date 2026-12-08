#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plan_dual.py —— 左右臂一次规划（同一帧/同一场景），优先双臂同时，碰撞则回退顺序。

输出：
    <out>/right/task_plan.json
    <out>/left/task_plan.json
    <out>/dual_plan.json        # mode=simultaneous|sequential；含 segments 配对与净空

规则：
    - 右臂抓 orange_bottle -> 红篮；左臂抓 green_bottle -> 蓝篮（沿用 config sorting_rules）；
    - 两臂都用现有单臂规划器（同一个 --capture-dir），左臂内部仍走镜像；
    - 逐段配对，用双臂球链检查同步插值路径的相互净空；
    - 所有段都成对且净空 >= --dual-clearance 才 simultaneous，否则 sequential。
    - --cross-place：B 布局跨放（右臂绿、左臂橙，各放对侧篮）；自动选 cross-shift 规划器/参数。

用法（PC2）：
    ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_dual.py \
      --out ~/atom_ctrl/plans/dual_$(date +%H%M%S) \
      --right-offset 10,0 --left-offset 0,0 --speed 8 --transit-speed 16
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time

import yaml

HOME = os.path.expanduser("~")
CTRL = os.path.join(HOME, "atom_ctrl")
DEFAULT_FAST = os.path.join(CTRL, "plan_task_fast.py")
DEFAULT_ORIG = os.path.join(CTRL, "plan_task.py")
DEFAULT_PLAN_PY = os.path.join(HOME, "miniforge3", "envs", "Atom", "bin", "python")
ATOM_ROOT = os.environ.get("ATOM_ROOT", os.path.join(HOME, "atom_sorting"))
FAST_DIR = os.path.join(CTRL, "fast")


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


def _run(cmd, log_path, timeout=900):
    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    with open(log_path, "w", encoding="utf-8") as lf:
        lf.write("$ %s\n\n" % " ".join(cmd))
        lf.flush()
        p = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT, timeout=timeout)
    return p.returncode


def _load_pose(capdir):
    return json.load(open(os.path.join(capdir, "pose.json"), "r", encoding="utf-8"))


def _capture_once(plan_py, out_dir):
    """用 pipeline_fast 抓一帧（含原子位姿），存成 planner 能吃的 capture 目录。"""
    sys.path.insert(0, ATOM_ROOT)
    sys.path.insert(0, os.path.join(ATOM_ROOT, "scripts"))
    sys.path.insert(0, FAST_DIR if os.path.isdir(FAST_DIR) else os.path.dirname(os.path.abspath(__file__)))
    import pipeline_fast as PL
    cap = os.path.join(out_dir, "capture")
    os.makedirs(cap, exist_ok=True)
    color, depth, intr, pose, meta = PL.grab_frame_with_pose(warmup=12)
    import cv2
    import numpy as np
    cv2.imwrite(os.path.join(cap, "rgb.png"), color)
    np.save(os.path.join(cap, "depth_m.npy"), depth)
    json.dump(pose, open(os.path.join(cap, "pose.json"), "w", encoding="utf-8"), indent=2)
    return cap, pose, meta


def _plan_one(plan_py, plan_script, capdir, out_dir, arm, cls, offset, speed, transit, algo, offline, log, extra=(), park=None, excludes=()):
    os.makedirs(out_dir, exist_ok=True)
    is_fast = os.path.basename(plan_script) == "plan_task_fast.py"
    cmd = [plan_py, "-I", "-X", "utf8", plan_script,
           "--out", out_dir, "--capture-dir", capdir, "--arm", arm,
           "--target-cls", cls, "--speed", str(speed), "--transit-speed", str(transit)]
    if park:
        cmd += ["--park", park]
    if is_fast:
        cmd += ["--algo", algo]
    if offset:
        cmd += ["--grasp-offset", offset]
    for e in excludes or ():
        cmd += ["--exclude-xy", "%.1f,%.1f,%.1f" % (float(e[0]), float(e[1]), float(e[2]))]
    cmd += list(extra)          # 额外规划参数（两臂同参数；左臂在镜像帧里自动镜像）
    if offline:
        cmd += ["--offline"]
    rc = _run(cmd, log, timeout=900)
    pj = os.path.join(out_dir, "task_plan.json")
    plan = json.load(open(pj, "r", encoding="utf-8")) if os.path.exists(pj) else None
    return rc, plan, cmd


def main():
    ap = argparse.ArgumentParser(description="左右臂一次规划（同时优先，碰撞回退顺序）")
    ap.add_argument("--out", default=os.path.join(CTRL, "plans", "dual_" + time.strftime("%Y%m%d_%H%M%S")))
    ap.add_argument("--capture-dir", default=None, help="用已存采集；不给则现场抓一帧")
    ap.add_argument("--plan-script", default=None)
    ap.add_argument("--plan-python", default=None)
    ap.add_argument("--algo", choices=("fast", "turbo"), default="fast")
    ap.add_argument("--cross-place", action="store_true",
                    help="B 布局跨放：右臂抓 green、左臂抓 orange，放到对侧篮；自动选 cross-shift 规划器/参数")
    ap.add_argument("--right-cls", default="orange_bottle")
    ap.add_argument("--left-cls", default="green_bottle")
    ap.add_argument("--right-offset", default="10,0",
                    help="右臂抓取偏置 dx,dy[,dz] mm（真实世界基座系）。12-04 双臂实测配方：10,0（X_w≈195 的安全侧抓）")
    ap.add_argument("--left-offset", default="10,0",
                    help="左臂抓取偏置 dx,dy[,dz] mm（真实世界基座系、左臂自己的方向；规划器会自动镜像成 (dx,−dy)）。"
                         "2026-12-05 起默认与右臂同为 10,0（两臂抓取深度一致）；"
                         "要恢复旧的'左臂不推'配方用 --left-offset 0,0")
    ap.add_argument("--right-exclude", action="append", default=None,
                    help="右臂排除圈 x,y[,r]（可重复，真实世界坐标）：多瓶循环跳过失败/已处理的瓶")
    ap.add_argument("--left-exclude", action="append", default=None,
                    help="左臂排除圈 x,y[,r]（可重复，真实世界坐标；规划器内部会镜像进规划帧）")
    ap.add_argument("--offset-from-config", action="store_true",
                    help="两臂都不传 --grasp-offset，改用 calibration.yaml 的 grasp_offsets[类][臂]（可分别配置左右臂）")
    ap.add_argument("--park", choices=("hang", "ready"), default="hang",
                    help="两臂任务结束停哪。默认 hang（回到规划时的当前姿态）：顺序模式先跑右臂再跑左臂，"
                         "右臂必须退回垂位才不挡左臂/相机。同时模式可显式 --park ready 让两臂停在各自准备位；"
                         "多轮同时抓取时下一轮能省 ~8 s，但两臂停位要由 dual_clearance 复核（默认不开）")
    ap.add_argument("--speed", type=float, default=8.0)
    ap.add_argument("--transit-speed", type=float, default=16.0)
    ap.add_argument("--dual-clearance", type=float, default=35.0,
                    help="双臂相互净空阈值 mm（在单臂 SELF_MIN=20 基础上多留 15mm 包络）")
    ap.add_argument("--plan-args", default="", help="透传给单臂规划器的额外参数串（两臂相同；左臂在镜像帧里自动镜像）")
    ap.add_argument("--offline", action="store_true", help="离线采集测试；dual_plan 会标 executable=false")
    args = ap.parse_args()
    args.out = os.path.abspath(os.path.expanduser(args.out))

    if args.cross_place:
        if args.plan_script is None:
            for cand in (os.path.join(CTRL, "plan_task_cross_shift.py"),
                         os.path.join(HOME, "work", "cross_check", "plan_task_cross_shift.py"),
                         os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cross_check", "plan_task_cross_shift.py")):
                if os.path.exists(cand):
                    args.plan_script = cand
                    break
        if args.right_cls == "orange_bottle":
            args.right_cls = "green_bottle"
        if args.left_cls == "green_bottle":
            args.left_cls = "orange_bottle"
        # 2026-12-04 21:27：40,20 把真实 X_w 推到 165，拇指当前锋把瓶推走；
        # 侧向抓的安全参数是 X_w≈195，即 X 偏置 10、Y 偏置 0。
        if args.right_offset in ("30,15", "40,20,3", "10,0"):
            args.right_offset = "10,0"
        if args.left_offset in ("0,0", "40,20,3", "10,0"):
            args.left_offset = "10,0"
        if abs(args.speed - 8.0) < 1e-9 and abs(args.transit_speed - 16.0) < 1e-9:
            args.speed, args.transit_speed = 6.0, 12.0
        if args.plan_script is None:
            raise SystemExit("[BLOCK] --cross-place 需要 plan_task_cross_shift.py；"
                             "请部署到 ~/atom_ctrl/ 或显式 --plan-script")
    if args.offset_from_config:
        args.right_offset = ""
        args.left_offset = ""

    plan_py = _python(args.plan_python, DEFAULT_PLAN_PY)
    plan_script = os.path.abspath(os.path.expanduser(
        args.plan_script or (DEFAULT_FAST if os.path.exists(DEFAULT_FAST) else DEFAULT_ORIG)))
    if not os.path.exists(plan_script):
        raise SystemExit("[BLOCK] 规划器不存在：%s" % plan_script)
    if args.cross_place and "cross_shift" not in os.path.basename(plan_script):
        print("[WARN] --cross-place 通常需要 plan_task_cross_shift.py；当前=%s" % plan_script)
    global FAST_DIR
    FAST_DIR = os.path.join(os.path.dirname(plan_script), "fast")
    if not os.path.isdir(FAST_DIR):
        FAST_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fast")
    os.makedirs(args.out, exist_ok=True)

    # 1) 同一帧
    if args.capture_dir:
        capdir = os.path.abspath(os.path.expanduser(args.capture_dir))
        pose = _load_pose(capdir)
        meta = {"drift_deg": 0.0, "stable": True, "source": "capture"}
    else:
        capdir, pose, meta = _capture_once(plan_py, args.out)

    # 2) 两次单臂规划（左臂内部镜像）
    right_dir = os.path.join(args.out, "right")
    left_dir = os.path.join(args.out, "left")
    import shlex

    def _excl(items):
        out = []
        for it in items or []:
            v = [float(x) for x in str(it).replace(" ", "").split(",") if x != ""]
            if len(v) not in (2, 3):
                raise SystemExit("排除圈要 x,y[,r]，收到 %r" % (it,))
            out.append((v[0], v[1], v[2] if len(v) == 3 else 35.0))
        return out

    excl_r, excl_l = _excl(args.right_exclude), _excl(args.left_exclude)
    extra = shlex.split(args.plan_args or "")
    rc_r, right, cmd_r = _plan_one(plan_py, plan_script, capdir, right_dir, "right", args.right_cls,
                                   args.right_offset, args.speed, args.transit_speed, args.algo,
                                   args.offline, os.path.join(args.out, "plan_right.log"), extra, park=args.park,
                                   excludes=excl_r)
    rc_l, left, cmd_l = _plan_one(plan_py, plan_script, capdir, left_dir, "left", args.left_cls,
                                  args.left_offset, args.speed, args.transit_speed, args.algo,
                                  args.offline, os.path.join(args.out, "plan_left.log"), extra, park=args.park,
                                  excludes=excl_l)
    print("[plan] right rc=%s ok=%s" % (rc_r, None if right is None else right.get("ok")))
    print("[plan] left  rc=%s ok=%s" % (rc_l, None if left is None else left.get("ok")))
    r_ok = bool(right and right.get("ok"))
    l_ok = bool(left and left.get("ok"))
    if not (r_ok or l_ok):
        dual = {"kind": "task_dual", "ok": False, "mode": "none",
                "reason": "右/左都没有 ok 计划", "right": None, "left": None,
                "right_dir": right_dir, "left_dir": left_dir, "capture_dir": capdir}
        json.dump(dual, open(os.path.join(args.out, "dual_plan.json"), "w", encoding="utf-8"),
                  indent=2, ensure_ascii=False)
        print("[BLOCK] 右/左都没有 ok 计划；见 plan_right.log / plan_left.log")
        return 3
    if not (r_ok and l_ok):
        # 单侧 IK/检测失败：退化为该侧单臂顺序执行
        mode = "single_right" if r_ok else "single_left"
        dual = {"kind": "task_dual", "ok": True, "mode": mode,
                "reason": "另一侧没有 ok 计划，退化为单臂执行",
                "executable": (not args.offline),
                "capture_dir": capdir, "pose": pose, "capture_meta": meta,
                "right_dir": right_dir, "left_dir": left_dir,
                "right_cls": args.right_cls, "left_cls": args.left_cls,
                "right_offset": args.right_offset, "left_offset": args.left_offset,
                "speed_deg_s": args.speed, "transit_speed_deg_s": args.transit_speed, "park": args.park,
                "dual_clearance_mm": args.dual_clearance,
                "right": right if r_ok else None, "left": left if l_ok else None}
        json.dump(dual, open(os.path.join(args.out, "dual_plan.json"), "w", encoding="utf-8"),
                  indent=2, ensure_ascii=False)
        print("[dual] mode=%s  %s" % (mode, dual["reason"]))
        print("[dual] 保存 %s" % os.path.join(args.out, "dual_plan.json"))
        return 0

    # 3) 按相位/基名配对 + 双臂净空
    sr, sl = right.get("segments", []), left.get("segments", [])
    pairs = []
    reason = ""

    def _base(n):
        return re.sub(r"#\d+$", "", str(n))

    def _group(segs):
        out = []
        for seg in segs:
            b = _base(seg.get("name"))
            if out and out[-1][0] == b:
                out[-1][1].append(seg)
            else:
                out.append((b, [seg]))
        return out

    sys.path.insert(0, ATOM_ROOT)
    sys.path.insert(0, os.path.join(ATOM_ROOT, "scripts"))
    sys.path.insert(0, FAST_DIR)
    from kinematics_fast import FastAtomKinematics
    import collision_fast as FC
    cfg = yaml.safe_load(open(os.path.join(ATOM_ROOT, "config", "robot_config.yaml"), encoding="utf-8"))
    kin = FastAtomKinematics.from_config(cfg)
    waist = float(pose["waist_deg"])
    head = [float(v) for v in pose["head_deg"]]
    worst = None
    for ph in right.get("phases", []):
        pname = ph.get("name")
        if pname in ("preshape", "grasp", "release"):
            continue
        psegs = set(ph.get("segments") or [])
        lph = next((x for x in left.get("phases", []) if x.get("name") == pname), None)
        lps = set((lph or {}).get("segments") or [])
        rsegs = [x for x in sr if x.get("name") in psegs]
        lsegs = [x for x in sl if x.get("name") in lps]
        gr, gl = _group(rsegs), _group(lsegs)
        if [b for b, _ in gr] != [b for b, _ in gl]:
            reason = "相位 %s 段组不一致" % pname
            break
        for (b, rs), (_, ls) in zip(gr, gl):
            if len(rs) == len(ls):
                chunks = [(a, c, a.get("name")) for a, c in zip(rs, ls)]
            else:
                def _merge(segs):
                    d = dict(segs[0])
                    d["q0_deg"] = segs[0]["q0_deg"]
                    d["q1_deg"] = segs[-1]["q1_deg"]
                    d["dur_s"] = sum(float(x.get("dur_s", 0)) for x in segs)
                    d["motion_class"] = "transit" if all(x.get("motion_class") == "transit" for x in segs) else "fine"
                    d["name"] = b
                    return d
                chunks = [(_merge(rs), _merge(ls), b)]
            for a, c, nm in chunks:
                ck = FC.check_dual_path_fast(kin, a["q0_deg"], a["q1_deg"], c["q0_deg"], c["q1_deg"],
                                             waist, head, steps=60, clearance_mm=args.dual_clearance)
                pairs.append({"phase": pname, "name": nm, "right": a, "left": c,
                              "dur_s": round(max(float(a.get("dur_s", 0)), float(c.get("dur_s", 0))), 3),
                              "motion_class": "transit" if (a.get("motion_class") == c.get("motion_class") == "transit") else "fine",
                              "dual_clearance": ck})
                if worst is None or ck["min_mm"] < worst["min_mm"]:
                    worst = ck
                if not ck["ok"]:
                    reason = "段 %s 双臂净空 %.1fmm < %.1fmm（t=%.2f）" % (
                        nm, ck["min_mm"], args.dual_clearance, ck["t"])
                    break
            if reason:
                break
        if reason:
            break
    if not pairs and not reason:
        reason = "没有可配对段"
    if worst and not reason:
        reason = "全部 %d 段成对；最小双臂净空 %.1fmm >= %.1fmm" % (
            len(pairs), worst["min_mm"], args.dual_clearance)

    mode = "simultaneous" if not reason.startswith(("段 ", "相位 ", "没有")) else "sequential"
    dual = {"kind": "task_dual", "ok": True, "mode": mode,
            "reason": reason, "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "executable": (not args.offline),
            "capture_dir": capdir, "pose": pose, "capture_meta": meta,
            "right_dir": right_dir, "left_dir": left_dir,
            "right_cls": args.right_cls, "left_cls": args.left_cls,
            "right_offset": args.right_offset, "left_offset": args.left_offset,
            "speed_deg_s": args.speed, "transit_speed_deg_s": args.transit_speed, "park": args.park,
            "dual_clearance_mm": args.dual_clearance,
            "pairs": pairs, "right": right, "left": left}
    json.dump(dual, open(os.path.join(args.out, "dual_plan.json"), "w", encoding="utf-8"),
              indent=2, ensure_ascii=False)
    print("[dual] mode=%s  %s" % (mode, reason))
    print("[dual] 保存 %s" % os.path.join(args.out, "dual_plan.json"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
