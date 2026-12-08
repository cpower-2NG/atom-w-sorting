#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一点法标定抓取偏置（对应赛事手册 6.5~6.7 的"补偿值"流程），产出可直接写进 calibration.yaml 的
grasp_offsets，而不是把常数写死在代码里。

两种测量口径，任选其一：

  A. 示教位姿口径（最直观）
     把瓶子摆好 → 手动/低速度把手指令到"能完美夹住"的位置 → 读机器人当前 TCP 的 XY
     python -I -X utf8 measure_grasp_offset.py --plan <task_plan.json> --mode tcp --measured 412.6,-78.4
     → offset = 实测 TCP − 计划 TCP

  B. 手系偏差口径（用执行器日志，不动手示教）
     跑一次 task_run（停到 insert 检查点即可），从日志抄 GRASP-POSE-ACTUAL 的 X_w / Y_w
     python -I -X utf8 measure_grasp_offset.py --plan <task_plan.json> --mode hand --measured-xw 205.0 --measured-yw 46.8
     → offset = Rz(ψ)·(实测 − 规划)，即"手还要往瓶子里多走多少"（左臂再按镜像把 dy 取反）

语义（2026-12-05 起）：offset 是**该臂自己的真实世界基座系**偏置，加到"检测到的瓶轴坐标"上
（dx 沿基座 +X，dy 沿 +Y，dz 沿 +Z）。三项都写进 calibration.yaml 的
grasp_offsets.<类名>.<arm>.offset_xyz_mm，plan_task 会自动读取并按臂应用：
右臂原样，左臂规划在镜像帧里跑（dx 不变、dy 取反），所以左右臂要分别测、分别写。
命令行 --grasp-offset 可临时覆盖。不指定 --write 时只打印，不改文件。

用法示例（只打印）：
  python -I -X utf8 measure_grasp_offset.py --plan ~/atom_ctrl/plans/task_x/task_plan.json \
      --mode hand --measured-xw 205.0 --measured-yw 46.8 --arm left_arm
写回（会先备份原文件）：
  ... --write ~/atom_sorting/config/calibration.yaml
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import time

import yaml

DEFAULT_ARM = "right_arm"


def load_plan(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def plan_geometry(plan):
    """从计划里取出算偏置需要的量；缺字段直接报错（不猜）。"""
    g = plan.get("geometry") or {}
    need = ("x_w", "y_w", "approach_yaw_deg")
    miss = [k for k in need if k not in g]
    if miss:
        raise SystemExit("计划缺少 geometry.%s：请用新版 plan_task.py 重新规划（旧计划没有 yaw 字段）" % miss)
    geo = {
        "x_w_ref": float(g["x_w"]),
        "y_w_ref": float(g["y_w"]),
        "psi_deg": float(g.get("approach_yaw_deg") or 0.0),
        "offset_prev": [float(v) for v in (g.get("grasp_offset") or [0.0, 0.0, 0.0])],
        "tcp_off": [float(v) for v in (g.get("tcp_off") or [170.0, 35.0, 0.0])],
    }
    return geo


def planned_tcp(plan):
    """规划期望的抓取 TCP（基座系 mm）。优先用 waypoint_tcp.grasp（FK 出来的真值）。"""
    wp = plan.get("waypoint_tcp") or {}
    if "grasp" in wp:
        return [float(v) for v in wp["grasp"][:3]]
    raise SystemExit("计划缺少 waypoint_tcp.grasp，无法算 TCP 口径偏置")


def offset_from_tcp(plan, measured_xyz):
    exp = planned_tcp(plan)
    d = [float(measured_xyz[i]) - exp[i] for i in range(3)]
    return d, {"mode": "tcp", "planned_tcp": exp, "measured_tcp": [float(v) for v in measured_xyz]}


def offset_from_hand(geo, xw_meas, yw_meas, arm="right_arm"):
    """手系偏差 → 真实世界基座系偏置：offset = Rz(ψ)·(实测 − 参考)，左臂再把 dy 取反。

    ΔY_w 的约定（执行器日志 GRASP-POSE-ACTUAL）：Y_w>0 表示"瓶子离掌面远了"→ 手要往瓶子里多走。
    右臂：瓶子在腕轴 +Y 侧，手往 +Y 走；左臂是镜像，手要往 −Y 走 → dy 乘 ysign。
    ψ=0 时右臂就是 (Δx, Δy)、左臂是 (Δx, −Δy)。
    """
    dx_h = float(xw_meas) - geo["x_w_ref"]
    dy_h = float(yw_meas) - geo["y_w_ref"]
    c, s = math.cos(math.radians(geo["psi_deg"])), math.sin(math.radians(geo["psi_deg"]))
    ysign = -1.0 if str(arm).startswith("left") else 1.0
    dx = c * dx_h - s * dy_h
    dy = ysign * (s * dx_h + c * dy_h)
    return [dx, dy, 0.0], {"mode": "hand", "psi_deg": geo["psi_deg"], "dx_hand": dx_h, "dy_hand": dy_h,
                           "ysign": ysign,
                           "x_w_ref": geo["x_w_ref"], "y_w_ref": geo["y_w_ref"],
                           "x_w_meas": float(xw_meas), "y_w_meas": float(yw_meas)}


def merge_offset(calib_path, cls_name, arm, off, note=""):
    """把 offset 写进 calibration.yaml 的 grasp_offsets[cls][arm]（先备份）。返回备份路径。"""
    if not os.path.exists(calib_path):
        raise SystemExit("找不到 %s" % calib_path)
    with open(calib_path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f) or {}
    if not isinstance(raw, dict):
        raise SystemExit("%s 不是 yaml 字典，拒绝改写" % calib_path)
    bak = "%s.bak_%s" % (calib_path, time.strftime("%Y%m%d_%H%M%S"))
    shutil.copy2(calib_path, bak)
    offs = raw.get("grasp_offsets")
    if not isinstance(offs, dict):
        offs = {}
    ent = offs.get(cls_name)
    if not isinstance(ent, dict):
        ent = {}
    cur = ent.get(arm) if isinstance(ent.get(arm), dict) else {}
    prev = cur.get("offset_xyz_mm")
    cur.update({
        "offset_xyz_mm": [round(float(v), 2) for v in off],
        "measured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "note": note or "一点法实测（measure_grasp_offset.py）",
    })
    if prev is not None:
        cur.setdefault("history", []).append({"offset_xyz_mm": prev, "replaced_at": time.strftime("%Y-%m-%d %H:%M:%S")})
    ent[arm] = cur
    offs[cls_name] = ent
    raw["grasp_offsets"] = offs
    with open(calib_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(raw, f, allow_unicode=True, sort_keys=False)
    return bak


def main():
    ap = argparse.ArgumentParser(description="一点法测量抓取偏置（只算数，不动电机）")
    ap.add_argument("--plan", required=True, help="plan_task.py 输出的 task_plan.json")
    ap.add_argument("--mode", choices=("tcp", "hand"), required=True,
                    help="tcp=示教位姿口径（给 --measured）；hand=手系偏差口径（给 --measured-xw/--measured-yw）")
    ap.add_argument("--measured", default=None, help="[tcp] 实测抓取 TCP，格式 x,y[,z]（基座系 mm）")
    ap.add_argument("--measured-xw", type=float, default=None, help="[hand] 日志里的 GRASP-POSE-ACTUAL X_w")
    ap.add_argument("--measured-yw", type=float, default=None, help="[hand] 日志里的 GRASP-POSE-ACTUAL Y_w")
    ap.add_argument("--dz", type=float, default=0.0, help="可选的 Z 偏置（mm，tcp 模式会自动算）")
    ap.add_argument("--cls", default=None, help="目标类名（默认取计划里的 target.cls）")
    ap.add_argument("--arm", default=DEFAULT_ARM, help="手臂（默认 right_arm）")
    ap.add_argument("--write", default=None, help="写进该 calibration.yaml（不给只打印）")
    ap.add_argument("--accept-mm", type=float, default=3.0,
                    help="offset 模长小于该值就提示「无需补偿」（默认 3mm）")
    args = ap.parse_args()

    plan = load_plan(args.plan)
    geo = plan_geometry(plan)
    cls_name = args.cls or (plan.get("target") or {}).get("cls")
    if not cls_name:
        raise SystemExit("计划里没有 target.cls，请用 --cls 指定")

    if args.mode == "tcp":
        if not args.measured:
            raise SystemExit("--mode tcp 需要 --measured x,y[,z]")
        vals = [float(v) for v in args.measured.replace(" ", "").split(",")]
        if len(vals) == 2:
            vals.append(planned_tcp(plan)[2])
        off, info = offset_from_tcp(plan, vals)
    else:
        if args.measured_xw is None or args.measured_yw is None:
            raise SystemExit("--mode hand 需要 --measured-xw 与 --measured-yw")
        off, info = offset_from_hand(geo, args.measured_xw, args.measured_yw, args.arm)
        off[2] = float(args.dz)

    plan_arm = str(plan.get("arm") or "right")
    print("== 一点法抓取偏置 ==")
    print("  计划      : %s" % os.path.abspath(args.plan))
    print("  目标/手臂 : %s / %s" % (cls_name, args.arm))
    if plan_arm == "left" and not str(args.arm).startswith("left"):
        print("  ⚠ 计划是左臂（arm=left），但 --arm=%s：偏置会写错臂，请加 --arm left_arm" % args.arm)
    elif plan_arm == "right" and str(args.arm).startswith("left"):
        print("  ⚠ 计划是右臂（arm=right），但 --arm=%s：偏置会写错臂，请去掉 --arm 或改 right_arm" % args.arm)
    if info["mode"] == "tcp":
        print("  计划 TCP  : [%.1f, %.1f, %.1f]" % tuple(info["planned_tcp"]))
        print("  实测 TCP  : [%.1f, %.1f, %.1f]" % tuple(info["measured_tcp"]))
    else:
        print("  手系参考  : X_w=%.1f  Y_w=%.1f  (ψ=%.1f°)" % (info["x_w_ref"], info["y_w_ref"], info["psi_deg"]))
        print("  手系实测  : X_w=%.1f  Y_w=%.1f  → Δ=(%+.1f, %+.1f) mm（手系）"
              % (info["x_w_meas"], info["y_w_meas"], info["dx_hand"], info["dy_hand"]))
    print("  本次偏置  : [%+.2f, %+.2f, %+.2f] mm（真实世界基座系、该臂自己的方向，加到检测瓶轴上）"
          % tuple(off))
    if str(args.arm).startswith("left"):
        print("             左臂规划会自动镜像成 [%+.2f, %+.2f, %+.2f]（规划帧 y 取反），写入时保持本次的真实世界值"
              % (off[0], -off[1], off[2]))
    n = math.sqrt(sum(v * v for v in off[:2]))
    if n < args.accept_mm:
        print("  判定      : %.1f mm < %.1f mm，可视为无需补偿" % (n, args.accept_mm))
    else:
        print("  判定      : %.1f mm ≥ %.1f mm，建议写入配置" % (n, args.accept_mm))
    prev = geo["offset_prev"]
    if any(abs(v) > 1e-9 for v in prev):
        print("  ⚠ 该计划已带偏置 [%+.2f, %+.2f, %+.2f]（%s）：本次算的是「在已补偿基础上还要再加多少」。"
              % (prev[0], prev[1], prev[2], plan.get("geometry", {}).get("grasp_offset_src", "?")))
        print("    如果要把总偏置改成一次到位，请用不带偏置的计划重测，或手动相加。")

    if args.write:
        bak = merge_offset(args.write, cls_name, args.arm, off)
        print("  已写入    : %s" % os.path.abspath(args.write))
        print("  备份      : %s" % bak)
    else:
        print("  （未写文件；加 --write <calibration.yaml> 落盘）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
