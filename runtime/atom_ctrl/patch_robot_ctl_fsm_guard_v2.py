# -*- coding: utf-8 -*-
"""修正版：给 robot_ctl.py 的 `fsm 2` 加默认拦截，并用不联网的单元测试验证。

- 从备份 robot_ctl.py.bak_20261203_20* 还原（取最新一个）
- 守卫放在 `if ... cur_fsm != 1` 块之后、函数级缩进
- 验证：把模块内 _rpc_call 换成记录器（零网络 I/O），覆盖 4 种情形
"""
import argparse
import glob
import importlib.util
import os
import py_compile
import shutil
import sys
import time

P = os.path.expanduser("~/atom_sorting/scripts/robot_ctl.py")
baks = sorted(glob.glob(P + ".bak_20261203_20*"))
if not baks:
    print("[ABORT] 找不到备份")
    sys.exit(3)
shutil.copy2(baks[-1], P)
src = open(P, encoding="utf-8").read()

A1 = '''    if int(fsm_id) == 2 and cur_fsm is not None and cur_fsm != 1:
        raise SystemExit(
            f"[SAFETY BLOCK] 官方要求必须先进入阻尼态(FSM=1，下肢抱闸锁死)再切调试态(FSM=2)，当前 FSM={cur_fsm}。\\n"
            "  请先按手柄 LB+A 或执行 `robot_ctl.py fsm 1 --confirm`。"
        )
'''
G1 = '''    if int(fsm_id) == 2 and not getattr(args, "accept_lift_release", False):
        # 2026-12-03 19:54 实测：RPC SetFsmId(2) 后 PC1 会把升降 3 轴置为 servo_state=3（机械抱闸松开）。
        raise SystemExit(
            "[SAFETY BLOCK] 实测(2026-12-03 19:54)：RPC SetFsmId(2) 切调试态后，PC1 会把升降 3 轴上使能\\n"
            "  （lift enabled=3/3，机械抱闸松开，由 PC1 托举）。要求下肢保持抱闸时请改用 F710 手柄 LT+RT。\\n"
            "  确认知晓并已安排升降托举/监护，请显式追加 --accept-lift-release。"
        )
'''
A2 = '''    p_fsm.add_argument("--confirm", action="store_true")
'''
G2 = '''    p_fsm.add_argument("--accept-lift-release", action="store_true",
                       help="fsm 2 必填：确认知晓 RPC 进调试态会使升降 3 轴抱闸松开（2026-12-03 实测）")
'''

for name, a in (("A1", A1), ("A2", A2)):
    if src.count(a) != 1:
        print("[ABORT] 锚点 %s 出现 %d 次（应为 1）" % (name, src.count(a)))
        sys.exit(3)
open(P, "w", encoding="utf-8").write(src.replace(A1, A1 + G1).replace(A2, A2 + G2))
py_compile.compile(P, doraise=True)
print("[OK] 已写入并编译通过：%s（源备份 %s）" % (P, os.path.basename(baks[-1])))

# ---------------- 不联网单元测试 ----------------
spec = importlib.util.spec_from_file_location("robot_ctl", P)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

calls = []


def fake_rpc(ip, port, method, params, timeout=2.0):
    calls.append((method, dict(params or {})))
    if method == "GetFsmId":
        return {"result": FAKE_FSM[0]}
    return {"result": 0}


m._rpc_call = fake_rpc


def run(fsm_id, cur, accept):
    del calls[:]
    FAKE_FSM[0] = cur
    ns = argparse.Namespace(confirm=True, accept_lift_release=accept)
    try:
        m.cmd_fsm("192.168.8.234", fsm_id, ns)
        return "ok", [c[0] for c in calls]
    except SystemExit as e:
        return "BLOCK", [c[0] for c in calls]


FAKE_FSM = [1]
cases = [
    ("fsm 2, 当前1, 无 accept 标志 → 必须拦截，且不得发 SetFsmId", run(2, 1, False), ("BLOCK", ["GetFsmId"])),
    ("fsm 2, 当前1, 带 accept 标志 → 放行（GetFsmId + SetFsmId）", run(2, 1, True), ("ok", ["GetFsmId", "SetFsmId"])),
    ("fsm 2, 当前100（跳级）→ 原互锁拦截", run(2, 100, True), ("BLOCK", ["GetFsmId"])),
    ("fsm 1, 当前2 → 回阻尼不受影响", run(1, 2, False), ("ok", ["GetFsmId", "SetFsmId"])),
]
ok_all = True
for name, got, exp in cases:
    good = got == exp
    ok_all &= good
    print("  [%s] %s  got=%s" % ("PASS" if good else "FAIL", name, got))
if not ok_all:
    print("[FAIL] 单元测试未通过")
    sys.exit(4)
print("[PASS] 单元测试全部通过（零网络 I/O）")
print("当前实际发送的 SetFsmId 参数记录（仅记录器）：%s" % [c for c in calls])
