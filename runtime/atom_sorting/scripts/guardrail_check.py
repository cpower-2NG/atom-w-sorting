# -*- coding: utf-8 -*-
"""几何护栏检查 CLI（规划时全路径）

用法
    python scripts/guardrail_check.py --plan ~/pipeline_test/plan.json
    python scripts/guardrail_check.py --plan ~/pipeline_test/sorting_plan.json --table-z -48.6
    python scripts/guardrail_check.py --plan ... --start-q '6.3,-5.2,-7.2,76.6,9.6,-7.7,16.5'

退出码
    0 = 全部通过   1 = 有失败   2 = 无法检查（缺桌面基准/无有效阶段）
"""
import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "atom_skill"))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from atom_skill.guardrail import Guardrail, table_box_from_depth  # noqa: E402

PT = os.path.expanduser("~/pipeline_test")


def other_arm_from(pt_file, key):
    try:
        return [float(v) for v in json.load(open(pt_file))[key]]
    except Exception:
        return [0.0] * 7


def check_one(gr, arm, stages, other7, waist, head, start_q7, steps):
    r = gr.check_stages(arm, stages, other7, waist, head,
                        start_q7=start_q7, steps_per_seg=steps)
    w = r.get("worst") or {}
    _v = "PASS" if r["ok"] else ("BLOCK" if r.get("blocked") else "WARN")
    print("    %-6s %-4s  min=%+8s mm  %-46s  samples=%3d  %6.1f ms" % (
        arm.replace("_arm", ""), _v,
        ("%.1f" % r["min_mm"]) if r.get("min_mm") is not None else "-",
        ("%s <-> %s" % tuple(w["pair"])) if w.get("pair") else (r.get("reason") or ""),
        r.get("samples", 0), r.get("ms", 0.0)))
    if not r["ok"] and r.get("failed_at"):
        print("           首个失败点: seg=%s t=%s q7=%s" % (
            r["failed_at"]["seg"], r["failed_at"]["t"], r["failed_at"]["q7"]))
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", required=True)
    ap.add_argument("--table-z", type=float, default=None, help="桌面 z（基座 mm）；缺省取计划里的值")
    ap.add_argument("--arm", default="auto", choices=("auto", "left_arm", "right_arm"))
    ap.add_argument("--start-q", default=None, help="起始 7 关节角(deg, 逗号分隔)，用于检查过渡段")
    ap.add_argument("--steps", type=int, default=12, help="每段插值采样数")
    ap.add_argument("--margin", type=float, default=10.0)
    ap.add_argument("--policy", default="warn", choices=("warn", "block"),
                    help="warn=只报不拦(桌面<10mm 仍拦)；block=不满足 margin 就拦")
    ap.add_argument("--hard-table", type=float, default=10.0)
    ap.add_argument("--box", default=None, help="直接给箱体 x0,x1,y0,y1,z_top,z_bottom (mm)")
    ap.add_argument("--depth", default=None, help="用这帧深度图建桌面箱体（需配 --pose）")
    ap.add_argument("--pose", default=None, help="该深度图同秒的位姿 json")
    ap.add_argument("--down", type=float, default=500.0, help="桌面往下延伸 mm（默认 500）")
    args = ap.parse_args()

    d = json.load(open(args.plan))
    state = d.get("state", {})
    waist = float(state.get("waist_deg", 0.0))
    head = [float(v) for v in state.get("head_deg", [0.0, 34.0])]
    tz = args.table_z if args.table_z is not None else d.get("table_z_base_mm")
    start_q7 = [float(v) for v in args.start_q.split(",")] if args.start_q else None

    # 桌面箱体：--box 直接给；或 --depth + --pose 从深度图生成
    box = None
    if args.box:
        box = tuple(float(v) for v in args.box.split(","))
        tz = box[4]   # 箱体是权威桌面，覆盖计划里的 tz
    elif args.depth and args.pose:
        import cv2
        from atom_skill.perception import CameraIntrinsics, CameraExtrinsics
        import yaml
        pose = json.load(open(args.pose))
        if args.depth.endswith(".npy"):
            dd = np.load(args.depth).astype(np.float32)
        else:
            dd = cv2.imread(args.depth, cv2.IMREAD_UNCHANGED).astype(np.float32)
            if dd.ndim == 3:
                dd = dd[:, :, 0]
            if dd.max() > 20:
                dd /= 1000.0
        H, W = dd.shape
        sc = W / 1280.0
        K = dict(fx=645.3289184570312, fy=644.9115605585938, cx=642.9515380859375, cy=357.75018310546875)
        intr = CameraIntrinsics(fx=K["fx"] * sc, fy=K["fy"] * sc, cx=K["cx"] * sc, cy=K["cy"] * sc,
                                width=W, height=H, depth_scale=0.001)
        calib = CameraExtrinsics(yaml.safe_load(open(os.path.join(ROOT, "config", "calibration.yaml"), encoding="utf-8")))
        T = calib.get_T_base_cam(pose["waist_deg"], pose["head_deg"][0], pose["head_deg"][1])
        box = table_box_from_depth(dd, intr, T, down_mm=args.down)
        print("  桌面箱体(来自 %s): x[%.0f, %.0f] y[%.0f, %.0f] z[%.0f, %.0f] mm" % (
            os.path.basename(args.depth), box[0], box[1], box[2], box[3], box[5], box[4]))
        tz = box[4]   # 箱体是权威桌面，覆盖计划里的 tz

    print("=" * 96)
    print("几何护栏  plan=%s" % args.plan)
    print("  waist=%.2f°  head=[%.2f, %.2f]°  table_z=%s  margin=%.1fmm  policy=%s" % (
        waist, head[0], head[1], ("%.1f" % tz) if tz is not None else "None(桌面不检查)", args.margin, args.policy))
    gr = Guardrail(table_z_mm=tz, margin_mm=args.margin, verbose=True,
                   policy=args.policy, hard_table_mm=args.hard_table, table_box=box)
    print("  几何: 机身凸包 %d 个 + O6 代理 %d 个 + 桌面 %d 个 | 碰撞对 %d + %d | 构建 %.0f ms" % (
        len(gr.names) - len(gr.hand_names) - (1 if gr.table_id is not None else 0),
        len(gr.hand_names), 1 if gr.table_id is not None else 0,
        len(gr.pairs), len(gr.tbl_pairs), gr.build_ms))
    print("=" * 96)

    if tz is None:
        print("  !! 计划里没有桌面高度，护栏无法工作（fail-closed）")
        return 2

    left_pose = other_arm_from(os.path.join(PT, "live2_pose.json"), "left_arm_deg")
    right_pose = other_arm_from(os.path.join(PT, "live2_pose.json"), "right_arm_deg")

    results = []
    if "targets" in d:
        for i, t in enumerate(d["targets"]):
            pl = t.get("plan") or {}
            if not pl.get("stages"):
                print("  目标 #%d %s: 无阶段，跳过" % (i, t.get("cls")))
                continue
            print("  目标 #%d %s  (base_xyz=%s)" % (i, t.get("cls"), t.get("base_xyz_mm")))
            if args.arm != "auto":
                arms = [args.arm]
            elif pl.get("arm") in ("left_arm", "right_arm"):
                arms = [pl["arm"]]          # 计划指定的臂优先
            else:
                arms = ["right_arm", "left_arm"]
            for arm in arms:
                other = left_pose if arm == "right_arm" else right_pose
                results.append(check_one(gr, arm, pl["stages"], other, waist, head, start_q7, args.steps))
    elif "tasks" in d:
        for t in d["tasks"]:
            arm = t.get("arm") or "right_arm"
            other = left_pose if arm == "right_arm" else right_pose
            print("  任务 #%s %s -> %s  arm=%s  ok=%s" % (
                t.get("idx"), t.get("cls"), t.get("dest"), arm, t.get("ok")))
            pick = (t.get("pick") or {}).get("stages") or {}
            place = (t.get("place") or {}).get("stages") or {}
            rs = []
            if pick:
                print("    pick:")
                rs.append(check_one(gr, arm, pick, other, waist, head, start_q7, args.steps))
            if place:
                print("    place:")
                rs.append(check_one(gr, arm, place, other, t.get("place_waist_deg", waist),
                                    head, None, args.steps))
            if rs:
                results.extend(rs)
            else:
                print("    （pick/place 无有效阶段，无法检查）")

    print("=" * 96)
    if not results:
        print("  没有可检查的路径")
        return 2
    blocked = any(r.get("blocked") for r in results)
    ok = all(r["ok"] for r in results)
    worst = min(results, key=lambda x: (x.get("min_mm") is not None, x.get("min_mm") or -1e9))
    print("  结论: %s（policy=%s）   最差 %s mm (%s)" % (
        "BLOCK" if blocked else ("PASS" if ok else "WARN(不拦)"), args.policy,
        ("%+.1f" % worst["min_mm"]) if worst.get("min_mm") is not None else "-",
        " <-> ".join(worst["worst"]["pair"]) if worst.get("worst") else "-"))
    print("  注: 只检查了关节路径上的几何间距；深度/位姿错配、桌面高度错误仍需 T1/T7 的检查兜底。")
    return 1 if blocked else 0


if __name__ == "__main__":
    sys.exit(main())
