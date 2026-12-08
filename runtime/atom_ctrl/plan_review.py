# -*- coding: utf-8 -*-
"""计划速览：把一个 task_plan.json 的关键安全字段打成一页，供上机前人工核对。
不加载运动学、不连 DDS（只读 JSON）。用法：
  python plan_review.py <task_plan.json>
"""
import json
import math
import sys


def tilt_deg(rpy):
    """手 Z 轴与竖直的夹角（由 TCP 的 rpy 反算，deg）。R = Rz·Ry·Rx → R[2,2] = cos(ry)cos(rx)。"""
    rx, ry = math.radians(float(rpy[3])), math.radians(float(rpy[4]))
    return math.degrees(math.acos(min(1.0, abs(math.cos(rx) * math.cos(ry)))))


def main(path):
    d = json.load(open(path, encoding="utf-8"))
    print("=" * 74)
    print("计划 %s" % path)
    print("  ok=%s  offline=%s  arm=%s  生成 %s" % (d.get("ok"), d.get("offline"), d.get("arm", "right"), d.get("created")))
    if d.get("offline"):
        print("  ** 离线复现计划：禁止上机执行（执行器会拒绝）**")
    ph = [p["name"] for p in d.get("phases", [])]
    segs = d.get("segments", [])
    print("  相位 %s" % ph)
    print("  臂段 %d 个，合计 %.0fs（不含手部动作与关卡）" % (len(segs), sum(float(s.get("dur_s") or 0) for s in segs)))
    t = d.get("target") or {}
    print("  目标 %s  轴心 %s  拟合半径 %s" % (t.get("cls"), [round(v, 1) for v in (t.get("axis_xy") or [])], t.get("radius_mm")))
    g_full = d.get("geometry") or {}
    g = g_full.get("grasp_check") or {}
    print("  抓取位复核 X_w=%s（185~235） Y_w=%s（代码窗口 8~55；离线仿真验证过 25~55） zt=%s（65~105）"
          % (g.get("X_w"), g.get("Y_w"), g.get("zt")))
    try:
        if g.get("Y_w") is not None and not (25.0 <= float(g["Y_w"]) <= 55.0):
            print("  ⚠ Y_w=%s 已在仿真验证区间 25~55 之外：抓取深度是靠调 Y_w 硬推的，换瓶型/换手后要重验。"
                  "优先用 grasp_offsets 表达实测偏差，别把 Y_w 当补偿旋钮。" % g.get("Y_w"))
    except (TypeError, ValueError):
        pass
    if g_full.get("approach_yaw_deg"):
        print("  进近偏航 ψ=%s°（手腕 rpy_z，负=朝前倾）  进近方向 (%.2f, %.2f)  预进近点 %s"
              % (g_full.get("approach_yaw_deg"), float((g_full.get("approach_dir") or [0, 0])[0]),
                 float((g_full.get("approach_dir") or [0, 0])[1]),
                 [round(float(v), 1) for v in (g_full.get("pre_approach_xy") or [])]))
    off = g_full.get("grasp_offset") or []
    if off and any(abs(float(v)) > 1e-9 for v in off):
        print("  抓取偏置 %s mm（真实世界基座系；%s）" % ([round(float(v), 2) for v in off], g_full.get("grasp_offset_src")))
        if d.get("arm") == "left":
            print("    规划帧应用值 %s（左臂 y 镜像）" % [round(float(v), 2) for v in (g_full.get("grasp_offset_plan") or [])])
    print("  停位：%s；起手%s" % (
        "准备位（不回垂位）" if (g_full.get("park") == "ready") else "规划时的当前姿态",
        "已在工作区高位，跳过 lift_vert" if g_full.get("high_start") else "从低位/垂位（含 lift_vert）"))
    ts = g_full.get("transit_speed_deg_s")
    if ts and abs(float(ts) - float(g_full.get("speed_deg_s") or 0)) > 1e-9:
        print("  速度分档：精动作 %s°/s，空手过渡 %s°/s" % (g_full.get("speed_deg_s"), ts))
    wp = d.get("waypoint_tcp") or {}
    print("  航点：")
    for n in ("pre_approach", "grasp", "lift_short", "rise", "transit_high", "hover"):
        if n in wp:
            p = wp[n]
            print("    %-12s TCP=[%7.1f %7.1f %7.1f]  手倾斜 %4.0f°" % (n, p[0], p[1], p[2], tilt_deg(p)))
    w = d.get("waypoints_deg") or {}
    if w.get("drop_xy"):
        print("  投放：篮心 %s  近沿高 %.0f  松手高度(离桌) %.0f  过篮高度 %.0f  方式 %s" % (
            [round(v, 1) for v in w["drop_xy"]], float(w.get("rim_h") or 0), float(w.get("release_h") or 0),
            float(w.get("carry_h") or 0), w.get("style")))
    print("  投放链 %s" % (d.get("place_chain") or "（旧版两段式）"))
    print("  段清单：")
    for s in segs:
        print("    %s %-24s %-7s dmax=%5.1f° dur=%5.1fs  q1=%s" % (
            "瓶" if s.get("holding") else "  ", s["name"], s.get("motion_class", "fine"),
            float(s.get("dmax_deg") or 0), float(s.get("dur_s") or 0),
            [round(v, 1) for v in s.get("q1_deg", [])]))
    print("=" * 74)
    return 0 if d.get("ok") else 3


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
