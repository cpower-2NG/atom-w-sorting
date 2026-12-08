# -*- coding: utf-8 -*-
"""离线单元测试（不碰 DDS/机器人）：ctrl_hold.validate_move / take_cmd_file / smooth_profile。

覆盖：度→弧度换算、软限位（含实测已在标称范围外）、行程上限、峰值速度上限、起点校验、稳定保持校验、
      弧度当度传入的拦截、忙/头部过渡/非 HOLD 拒绝、线性插值仅限头部、腰不开放。
运行：python -I test_validate_move.py
"""
import importlib.util
import json
import math
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("ctrl_hold", os.path.join(HERE, "ctrl_hold.py"))
CH = importlib.util.module_from_spec(spec)
spec.loader.exec_module(CH)

R2D, D2R = CH.R2D, CH.D2R
# 官方 jointLimit.json 下标 12..28（弧度），头部 pitch 按 load_limits() 取更严的 +0.61
LIM = [(-3.14, 3.14), (-3.05, 3.05), (-0.44, 3.6), (-3.05, 3.05), (-1.57, 1.48), (-3.05, 3.05), (-1.9, 1.9),
       (-3.05, 3.05), (-1.57, 1.57), (-3.14, 3.14), (-3.05, 3.05), (-0.44, 3.6), (-3.05, 3.05), (-1.57, 1.48),
       (-3.05, 3.05), (-1.9, 1.9), (-0.871, 0.61)]
# 2026-12-03 20:54 实测姿态（度）：腰/左臂/右臂/头
Q_DEG = [0.197, 0.031, 4.081, -0.236, 80.592, -0.051, 0.339, -0.117, 0.668, -6.391, 0.223, 80.415, 0.105, 0.341,
         0.161, 1.208, -4.602]


def q_rad(off=None):
    q = np.array(Q_DEG) * D2R
    if off:
        for i, v in off.items():
            q[i] += v * D2R
    return q


def vm(cmd, q_ref=None, q_meas=None, phase="HOLD", busy=False, head_busy=False):
    return CH.validate_move(cmd, q_ref if q_ref is not None else q_rad(), q_meas if q_meas is not None else q_rad(),
                            LIM, phase, busy, head_busy)


results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print("  %s %s %s" % ("PASS" if cond else "FAIL", name, ("— " + detail) if detail else ""))


print("== validate_move：接受路径与单位换算 ==")
# 1 头部线性（官方 moveHead 方式）
p, why = vm({"id": 1, "cmd": "move", "axes": {"head": [1.31, 20.45]}, "profile": "linear"})
check("头部线性接受", p is not None, why or "")
if p:
    check("头部目标 度→弧度换算 pitch", abs(p["q_to"][16] - math.radians(20.45)) < 1e-12,
          "%.6f rad = %.3f°" % (p["q_to"][16], p["q_to"][16] * R2D))
    check("头部目标 度→弧度换算 yaw", abs(p["q_to"][15] - math.radians(1.31)) < 1e-12)
    check("非目标轴不变", np.allclose(np.delete(p["q_to"], [15, 16]), np.delete(q_rad(), [15, 16])))
    dmax = 25.052
    check("线性自动时长 = dmax/8°/s", abs(p["dur"] - dmax / 8.0) < 0.01, "dur=%.3f" % p["dur"])
    check("线性峰值速度 ≤ 10°/s", p["v_peak_deg_s"] <= CH.MOVE_HEAD_LIN_DEG_S + 1e-6, "%.2f°/s" % p["v_peak_deg_s"])
    check("mask 仅头 2 轴", list(np.nonzero(p["mask"])[0]) == [15, 16])

# 2 右臂 smoothstep，带规划起点
tgt = [30.0, -3.0, 0.2, 40.0, 3.5, -30.0, 0.8]
exp = Q_DEG[8:15]
p, why = vm({"id": 2, "cmd": "move", "axes": {"right_arm": tgt}, "expect_now_deg": {"right_arm": exp}})
check("右臂 smoothstep 接受", p is not None, why or "")
if p:
    check("右臂目标 度→弧度换算（逐关节）",
          all(abs(p["q_to"][8 + k] - math.radians(tgt[k])) < 1e-12 for k in range(7)),
          "q_to(°)=%s" % [round(v * R2D, 2) for v in p["q_to"][8:15]])
    dmax = max(abs(tgt[0] - Q_DEG[8]), abs(tgt[3] - Q_DEG[11]), abs(tgt[5] - Q_DEG[13]))   # 29.3/40.4/30.3
    dmax = max(abs(tgt[k] - exp[k]) for k in range(7))
    check("smoothstep 自动时长 = 1.5*dmax/3°/s（上次实跑同公式）", abs(p["dur"] - 1.5 * dmax / 3.0) < 1e-6,
          "dmax=%.1f° dur=%.2f s" % (dmax, p["dur"]))
    check("smoothstep 峰值速度 = 3°/s（上限）", abs(p["v_peak_deg_s"] - 3.0) < 1e-6)
    check("mask 仅右臂 7 轴", list(np.nonzero(p["mask"])[0]) == list(range(8, 15)))
    check("头/左臂/腰参考不变", np.allclose(p["q_to"][:8], q_rad()[:8]) and np.allclose(p["q_to"][15:], q_rad()[15:]))

print("== validate_move：拒绝路径 ==")
cases = [
    ("臂运动缺 expect_now_deg", {"cmd": "move", "axes": {"right_arm": tgt}}, "expect_now_deg"),
    ("臂起点偏差 >5°（含重力稳态下垂的容差）", {"cmd": "move", "axes": {"right_arm": tgt},
                     "expect_now_deg": {"right_arm": [v + (6.0 if k == 3 else 0.0) for k, v in enumerate(exp)]}}, "规划起点偏差"),
    ("目标超软限位（右腕 pitch −95°）", {"cmd": "move", "axes": {"right_arm": [tgt[k] if k != 5 else -95.0 for k in range(7)]},
                                 "expect_now_deg": {"right_arm": exp}}, "超出允许范围"),
    ("目标贴软限位不足 0.5°（右肩 pitch 89.8°）", {"cmd": "move", "axes": {"right_arm": [89.8, -3.0, 0.2, 40.0, 3.5, -30.0, 0.8]},
                                      "expect_now_deg": {"right_arm": exp}}, "超出允许范围"),
    ("弧度当度传入（臂目标全部 |v|<5）", {"cmd": "move", "axes": {"right_arm": [0.01, -0.11, 0.0, 1.40, 0.0, -0.0, 0.0]},
                                "expect_now_deg": {"right_arm": exp}}, "像是弧度值"),
    ("单关节行程 >100°（右肘 80.4°→200°，仍在标称限位内）",
     {"cmd": "move", "axes": {"right_arm": [0.668, -6.391, 0.223, 200.0, 0.105, 0.341, 0.161]},
      "expect_now_deg": {"right_arm": exp}}, "行程"),
    ("时长太短（峰值速度超限）", {"cmd": "move", "axes": {"right_arm": tgt}, "expect_now_deg": {"right_arm": exp},
                       "dur_s": 2.0}, "峰值角速度"),
    ("线性插值用于臂", {"cmd": "move", "axes": {"right_arm": tgt}, "expect_now_deg": {"right_arm": exp},
                  "profile": "linear"}, "线性插值仅允许头部"),
    ("腰不开放", {"cmd": "move", "axes": {"waist": [5.0]}}, "不允许的轴组"),
    ("未知轴组", {"cmd": "move", "axes": {"leg": [0.0]}}, "不允许的轴组"),
    ("axes 缺失", {"cmd": "move"}, "axes 缺失"),
    ("目标数量不对", {"cmd": "move", "axes": {"right_arm": [1.0, 2.0]}}, "数量"),
    ("目标含 NaN", {"cmd": "move", "axes": {"head": [float("nan"), 0.0]}}, "有限值"),
    ("目标与当前相同", {"cmd": "move", "axes": {"head": [1.208, -4.602]}}, "相同"),
    ("dur_s 越界", {"cmd": "move", "axes": {"head": [1.0, 10.0]}, "dur_s": 0.1}, "dur_s"),
    ("未知 profile", {"cmd": "move", "axes": {"head": [1.0, 10.0]}, "profile": "cubic"}, "未知 profile"),
]
for name, cmd, kw in cases:
    p, why = vm(dict(cmd, id=99))
    check(name, p is None and kw in (why or ""), (why or "竟然接受了")[:90])

p, why = vm({"cmd": "move", "axes": {"head": [1.0, 10.0]}}, phase="WAIT_FSM2")
check("非 HOLD 拒绝", p is None and "非 HOLD" in why, why)
p, why = vm({"cmd": "move", "axes": {"head": [1.0, 10.0]}}, busy=True)
check("忙时拒绝", p is None and "未结束" in why, why)
p, why = vm({"cmd": "move", "axes": {"head": [1.0, 10.0]}}, head_busy=True)
check("启动期头部过渡中拒绝", p is None and "头部过渡" in why, why)
p, why = vm({"cmd": "move", "axes": {"head": [1.0, 10.0]}}, q_meas=q_rad({10: 6.0}))      # 实测比参考偏 6°（超出重力下垂范围）
check("未稳定保持（实测-参考 6°>5°）拒绝", p is None and "稳定保持" in why, why)
p, why = vm({"cmd": "move", "axes": {"head": [1.0, 10.0]}}, q_meas=q_rad({10: 2.6}))      # 重力稳态下垂 2.6° 应可接受
check("重力稳态下垂 2.6° 不拒绝", p is not None, why or "")
p, why = vm({"cmd": "frobnicate", "axes": {}})
check("未知指令", p is None and "未知指令" in why)
p, why = CH.validate_move("not a dict", q_rad(), q_rad(), LIM, "HOLD", False, False)
check("非 dict 指令", p is None, why)

print("== 软限位：实测已在标称范围外（左肘 88.23° > 标称 84.8°，安全审查 M11） ==")
qm = q_rad({4: 88.23 - 80.592})
p, why = CH.validate_move({"cmd": "move", "axes": {"left_arm": [0.031, 4.081, -0.236, 90.0, -0.051, 0.339, -0.117]},
                           "expect_now_deg": {"left_arm": [Q_DEG[1], Q_DEG[2], Q_DEG[3], 88.23, Q_DEG[5], Q_DEG[6], Q_DEG[7]]}},
                          qm, qm, LIM, "HOLD", False, False)
check("更往外（90°）拒绝", p is None and "超出允许范围" in why, why)
p, why = CH.validate_move({"cmd": "move", "axes": {"left_arm": [0.031, 4.081, -0.236, 80.0, -0.051, 0.339, -0.117]},
                           "expect_now_deg": {"left_arm": [Q_DEG[1], Q_DEG[2], Q_DEG[3], 88.23, Q_DEG[5], Q_DEG[6], Q_DEG[7]]}},
                          qm, qm, LIM, "HOLD", False, False)
check("往范围内（80°）允许", p is not None, why or "")

print("== smooth_profile ==")
sp = CH.smooth_profile
check("端点 0/1", sp(-1, "smooth") == 0.0 and sp(0, "smooth") == 0.0 and sp(1, "smooth") == 1.0 and sp(2, "smooth") == 1.0)
check("中点 0.5、对称", sp(0.5, "smooth") == 0.5 and abs(sp(0.25, "smooth") + sp(0.75, "smooth") - 1.0) < 1e-12)
rs = np.linspace(0, 1, 1001)
ys = np.array([sp(r, "smooth") for r in rs])
check("单调递增", np.all(np.diff(ys) >= -1e-12))
check("峰值斜率 1.5（即峰值速度 = 1.5×平均）", abs(np.max(np.diff(ys) / np.diff(rs)) - 1.5) < 1e-2)
check("线性 profile", sp(0.3, "linear") == 0.3)

print("== take_cmd_file：原子取走 ==")
d = tempfile.mkdtemp()
f = os.path.join(d, "hold.cmd")
check("不存在 → None", CH.take_cmd_file(f) is None)
json.dump({"id": 5, "cmd": "move"}, open(f, "w"))
c = CH.take_cmd_file(f)
check("读到并删除", c == {"id": 5, "cmd": "move"} and not os.path.exists(f))
open(f, "w").write("{bad json")
c = CH.take_cmd_file(f)
check("坏 JSON → 标记且删除", c.get("cmd") == "<JSON 解析失败>" and not os.path.exists(f))
json.dump([1, 2], open(f, "w"))
c = CH.take_cmd_file(f)
check("非对象 JSON → 标记", c.get("cmd") == "<非对象 JSON>")
json.dump({"id": 6, "cmd": "stop"}, open(f, "w"))
c1 = CH.take_cmd_file(f)
json.dump({"id": 7, "cmd": "stop"}, open(f, "w"))       # 取走后客户端又写下一条
c2 = CH.take_cmd_file(f)
check("先取走再写入的第二条不丢", c1["id"] == 6 and c2["id"] == 7)
check("目录内无残留", os.listdir(d) == [])

print("== 代码静态检查：软件不切状态机 ==")
src = open(os.path.join(HERE, "ctrl_hold.py"), encoding="utf-8").read()
check("无 SetFsmId 调用", "SetFsmId" not in src.replace("# ", "") or src.count('"SetFsmId"') == 0,
      '出现 "SetFsmId" 字面量 %d 次' % src.count('"SetFsmId"'))
check("不写 rt/lower/cmd", '"rt/lower/cmd"' not in src)
check("唯一 writer 话题 = rt/upper/cmd（或自测话题）", src.count("DataWriter(rb.dp") == 1)

n_fail = sum(1 for _, ok in results if not ok)
print("\n合计 %d 项，失败 %d 项" % (len(results), n_fail))
sys.exit(1 if n_fail else 0)
