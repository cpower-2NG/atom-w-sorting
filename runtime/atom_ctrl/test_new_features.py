# -*- coding: utf-8 -*-
"""新功能离线单测（不碰 DDS / 相机 / 电机）：目标筛选、斜向进近几何、抓取偏置、速度档位、手系关卡。

覆盖：
  1. filter_targets：篮内排除、不可达排除、排除圈、缺轴拟合、类别不符
  2. 斜向进近几何：wrist_target_xy / bottle_in_hand_frame 互逆；tcp_target_xy 与腕轴+旋转后 TCP 偏置自洽；
     ψ=0 退化为旧公式；ψ 在 [-45,45] 内 X_w/Y_w 都严格保持
  3. 速度档位：段名分类（含 #n 与 (c) 后缀）、时长与档位一致、transit 三倍速
  4. 抓取偏置：命令行解析、yaml 读取（dict/文件/坏格式）、按类按臂取值
  5. task_run 手系关卡 hand_frame_grasp：ψ=0 等于基座系差；ψ≠0 时把"斜向合法位姿"判为合格
运行：python -I -X utf8 test_new_features.py
"""
import importlib.util
import math
import os
import sys
import tempfile

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))


def load(name, fname):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, fname))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


PT = load("plan_task", "plan_task.py")
# task_run 顶层 import hold_cmd（→ ctrl_hold），和 test_task_run_pure.py 一样先把它的目录加进来
_HOLDER = os.environ.get("HOLDER_DIR") or next(
    (p for p in (os.path.join(WS, "work", "ctrl_1920"), os.path.expanduser("~/atom_ctrl")) if os.path.isdir(p)), "")
if _HOLDER:
    sys.path.insert(0, _HOLDER)
TR = load("task_run", "task_run.py")

results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print("  %s %s %s" % ("PASS" if cond else "FAIL", name, ("— " + detail) if detail else ""))


def obj(cls="orange_bottle", x=400.0, y=-100.0, conf=0.9, in_basket=None, axis=True, r=30.0):
    o = {"cls": cls, "conf": conf, "base_xyz_mm": [x, y, 85.0], "in_basket": in_basket}
    if axis:
        o["axis_fit"] = {"axis_xy": [x, y], "radius_mm": r, "z_low": 0.0, "z_high": 90.0}
    return o


print("== 1. filter_targets ==")
objs = [
    obj(x=400, y=-100),                       # 正常
    obj(x=420, y=-110, in_basket="red_basket"),   # 篮内
    obj(x=760, y=-60),                        # 不可达（hypot=762>700）
    obj(x=430, y=-120, cls="green_bottle"),   # 类别不符
    obj(x=440, y=-130, axis=False),           # 没轴拟合
    obj(x=450, y=-140),                       # 正常
]
c, nb, ne = PT.filter_targets(objs, "orange_bottle", 700.0, None)
check("只留下可达、有轴、同类、不在篮内", len(c) == 2 and nb == 1 and ne == 0,
      "候选 %d 篮内 %d 排除 %d" % (len(c), nb, ne))
c2, _, ne2 = PT.filter_targets(objs, "orange_bottle", 700.0, [(400.0, -100.0, 35.0)])
check("排除圈生效", len(c2) == 1 and ne2 == 1 and abs(c2[0]["axis_fit"]["axis_xy"][0] - 450) < 1e-9,
      "候选 %d 排除 %d" % (len(c2), ne2))
check("排除圈外不受影响", PT.is_excluded(500, -100, [(400, -100, 35)]) is False)
check("排除圈内（边界上）算排除", PT.is_excluded(435, -100, [(400, -100, 35)]) is True)
check("空目标列表不炸", PT.filter_targets([], "x", 700, [(0, 0, 10)])[0] == [])

print("== 2. 斜向进近几何 ==")
bx, by, xw, yw = 380.0, -120.0, 205.0, 17.0
# 2a ψ=0 必须与旧公式逐位相等
wx0, wy0 = PT.wrist_target_xy(bx, by, xw, yw, 0.0, +1.0)
check("ψ=0 腕轴 = 旧式 [bx−X_w, by−Y_w]", abs(wx0 - (bx - xw)) < 1e-12 and abs(wy0 - (by - yw)) < 1e-12,
      "(%.6f, %.6f)" % (wx0, wy0))
tcp0 = PT.tcp_target_xy(bx, by, xw, yw, 0.0, +1.0, (170.0, 35.0))
check("ψ=0 TCP = 旧式 [bx−35, by−(−18)]", abs(tcp0[0] - (bx - 35.0)) < 1e-12 and abs(tcp0[1] - (by + 18.0)) < 1e-12,
      "(%.3f, %.3f)" % tcp0)

# 2b 任意 ψ：手系互逆 + TCP 自洽（含正负号）
for psi in (-45.0, -30.0, -15.0, -10.0, 0.0, 10.0, 15.0, 30.0, 45.0):
    wx, wy = PT.wrist_target_xy(bx, by, xw, yw, psi, +1.0)
    x2, y2 = PT.bottle_in_hand_frame(bx, by, wx, wy, psi, +1.0)
    tcp = PT.tcp_target_xy(bx, by, xw, yw, psi, +1.0, (170.0, 35.0))
    chk = np.array([wx, wy]) + PT.hand_yaw_rot(psi) @ np.array([170.0, 35.0])
    okinv = abs(x2 - xw) < 1e-9 and abs(y2 - yw) < 1e-9
    oktcp = abs(chk[0] - tcp[0]) < 1e-9 and abs(chk[1] - tcp[1]) < 1e-9
    check("ψ=%+.0f° 手系互逆 + TCP 自洽" % psi, okinv and oktcp,
          "腕=(%.1f,%.1f) 还原=(%.4f,%.4f)" % (wx, wy, x2, y2))

# 2c 前倾必须让进近方向带 +X 分量（这正是"斜向前伸"的定义）
for deg in (10.0, 20.0, 30.0):
    psi = -deg                     # CLI 正数 = 前倾 → 内部 PSI 取负
    ux, uy = PT.approach_unit(psi, +1.0)
    check("前倾 %+.0f° 的进近方向有 +X 分量" % deg, ux > 0.05 and uy > 0.5,
          "u=(%+.3f, %+.3f)" % (ux, uy))
# 2d 前倾后 pre 点确实在抓取位的后方（X 更小）且更靠外侧
wx, wy = PT.wrist_target_xy(bx, by, xw, yw, -20.0, +1.0)
ux, uy = PT.approach_unit(-20.0, +1.0)
pre = (wx - 100 * ux, wy - 100 * uy)
check("前倾 20° 的 pre 在抓取位后方（X 更小）", pre[0] < wx, "pre_x=%.1f wrist_x=%.1f" % (pre[0], wx))

print("== 3. 速度档位 ==")
names = ["lift_vert#1", "lift_vert#2", "lift_vert->home#1", "lift->transit#1", "transit->lift_vert#2",
         "transit->pre_approach", "pre->grasp", "grasp->lift_short", "short->rise", "rise->over",
         "over->hover", "hover->retreat", "retreat->transit", "pre->grasp(c)", "hover->retreat(c)"]
want = {"lift_vert#1": "transit", "lift_vert#2": "transit", "lift_vert->home#1": "transit",
        "lift->transit#1": "transit", "transit->lift_vert#2": "transit",
        "transit->pre_approach": "fine", "pre->grasp": "fine", "grasp->lift_short": "fine",
        "short->rise": "fine", "rise->over": "fine", "over->hover": "fine",
        "hover->retreat": "transit", "retreat->transit": "transit",
        "pre->grasp(c)": "fine", "hover->retreat(c)": "transit"}
bad = {n: (PT.motion_class_for(n), want[n]) for n in names if PT.motion_class_for(n) != want[n]}
check("规划器档位分类", not bad, str(bad))
bad2 = {n: (TR.motion_class_for(n, {"geometry": {"speed_policy": {
    "fine_names": list(PT.FINE_NAMES), "transit_prefixes": list(PT.TRANSIT_PREFIXES)}}}), want[n])
        for n in names if TR.motion_class_for(n, {"geometry": {"speed_policy": {
            "fine_names": list(PT.FINE_NAMES), "transit_prefixes": list(PT.TRANSIT_PREFIXES)}}}) != want[n]}
check("执行器档位分类与规划器一致", not bad2, str(bad2))
check("老计划（无 speed_policy）一律 fine",
      all(TR.motion_class_for(n, {"geometry": {}}) == "fine" for n in names))
plan_sp = {"geometry": {"speed_deg_s": 3.0, "transit_speed_deg_s": 9.0}}
check("transit 速度取 9", abs(TR.speed_for_class("transit", plan_sp) - 9.0) < 1e-9)
check("fine 速度取 3", abs(TR.speed_for_class("fine", plan_sp) - 3.0) < 1e-9)
check("老计划 transit 回落 fine", abs(TR.speed_for_class("transit", {"geometry": {"speed_deg_s": 3.0}}) - 3.0) < 1e-9)
mx, d3 = PT.seg_dur([0] * 7, [40.0] + [0] * 6, 3.0)
mx9, d9 = PT.seg_dur([0] * 7, [40.0] + [0] * 6, 9.0)
check("同样行程 9°/s 的时长 = 3°/s 的 1/3", abs(d9 * 3.0 - d3) < 0.05, "%.2fs vs %.2fs" % (d9, d3))

print("== 4. 抓取偏置 ==")
check("解析 dx,dy", PT.parse_offset_arg("5,-3") == [5.0, -3.0, 0.0])
check("解析 dx,dy,dz", PT.parse_offset_arg("5, -3, 2") == [5.0, -3.0, 2.0])
try:
    PT.parse_offset_arg("1")
    check("非法偏置应报错", False)
except ValueError:
    check("非法偏置应报错", True)
offs = {"orange_bottle": {"right_arm": {"offset_xyz_mm": [5.0, 29.4, 0.0]}}}
check("按类按臂取偏置", PT.pick_grasp_offset(offs, "orange_bottle", "right_arm") == [5.0, 29.4, 0.0])
check("没有该臂返回 None", PT.pick_grasp_offset(offs, "orange_bottle", "left_arm") is None)
check("没有该类返回 None", PT.pick_grasp_offset(offs, "green_bottle", "right_arm") is None)
check("dict 直接读", PT.load_grasp_offsets({"grasp_offsets": offs}) == offs)
check("坏格式返回空", PT.load_grasp_offsets({"grasp_offsets": [1, 2]}) == {})
check("None 返回空", PT.load_grasp_offsets(None) == {})
d = tempfile.mkdtemp()
p = os.path.join(d, "calib.yaml")
yaml.safe_dump({"grasp_offsets": offs}, open(p, "w", encoding="utf-8"), allow_unicode=True)
check("文件路径读取", PT.load_grasp_offsets(p) == offs)
check("不存在的文件返回空", PT.load_grasp_offsets(os.path.join(d, "nope.yaml")) == {})

print("== 5. task_run 手系关卡 ==")
# ψ=0 必须等于基座系差
bx, by, wx, wy = 442.0, -120.0, 237.0, -137.0
x0, y0 = TR.hand_frame_grasp(bx, by, wx, wy, 0.0)
check("ψ=0 等于基座系差", abs(x0 - (bx - wx)) < 1e-12 and abs(y0 - (by - wy)) < 1e-12)
# 斜向：按规划摆出来的腕轴，旋回手系应恰好落在参考值上
for psi in (-10.0, -20.0, 15.0):
    w = PT.wrist_target_xy(bx, by, 205.0, 17.0, psi, +1.0)
    xa, ya = TR.hand_frame_grasp(bx, by, w[0], w[1], psi)
    okp, why = TR.gate_grasp_pose(xa, ya, 85.0, 205.0, 17.0)
    check("ψ=%+.0f° 的规划位姿通过关卡" % psi, okp and abs(xa - 205) < 1e-9 and abs(ya - 17) < 1e-9, why)
# 反例：不旋回手系直接用基座系差，会被误判超差（说明这道关卡的修法是必要的）
w = PT.wrist_target_xy(bx, by, 205.0, 17.0, -20.0, +1.0)
ok_raw, why_raw = TR.gate_grasp_pose(bx - w[0], by - w[1], 85.0, 205.0, 17.0)
check("不旋回手系会被误判（证明必须按 ψ 旋转）", not ok_raw, why_raw)

print("== 6. 手型前提闸（纯函数部分）==")
preset = [140.0, 140.0, 140.0, 140.0, 53.6, 90.0]
okg, whyg = TR.gate_preshape(list(preset), preset)
check("完全一致 → 通过", okg, whyg)
bad = list(preset)
bad[0] = 100.0
okb, whyb = TR.gate_preshape(bad, preset)
check("偏差 40° → 拒绝并触发复位", not okb, whyb)
okn, whyn = TR.gate_preshape(None, preset)
check("读不到手状态 → 拒绝（不盲信）", not okn, whyn)

print("== 7. 老保持器的 transit 降级判定 ==")
# 只有"太快 / 不认档位"才允许降速重发；限位、超行程、起点不符一律不得降级重试
check("峰值角速度超限 → 允许降级", TR._looks_like_speed_reject("峰值角速度 8.82°/s 超过上限 3.0°/s（dur_s=6.5 太短）"))
check("不认 motion_class → 允许降级", TR._looks_like_speed_reject("未知 motion_class 'transit'（只允许 'fine' / 'transit'）"))
check("软限位超差 → 不降级", not TR._looks_like_speed_reject("right_arm[3] 目标 90.00° 超出允许范围 [-89.45°, 84.80°]"))
check("单一关节超行程 → 不降级", not TR._looks_like_speed_reject("单关节行程 120.0° 超过上限 100°"))
check("实测起点偏差 → 不降级", not TR._looks_like_speed_reject("right_arm 实测与规划起点偏差 6.00° > 5.0°"))
check("正常到位 → 不降级", not TR._looks_like_speed_reject("段 x 到位（实测偏差 1.49°）"))
# 降级后的时长确实按 fine 重算（3°/s）
mx, d_fine = TR.seg_dur([0] * 7, [38.4] + [0] * 6, 3.0)
check("降级时长按 3°/s 重算", abs(d_fine - 19.58) < 0.02, "%.2fs" % d_fine)

n_fail = sum(1 for _, ok in results if not ok)
print("\n合计 %d 项，失败 %d 项" % (len(results), n_fail))
sys.exit(1 if n_fail else 0)
