# -*- coding: utf-8 -*-
"""给 robot_ctl.py 的 `fsm 2` 加默认拦截（2026-12-03 19:54 实测 RPC 进调试态会使升降抱闸松开）。

- 先备份为 robot_ctl.py.bak_<时间戳>
- 锚点必须恰好出现一次，否则不修改并退出
"""
import os
import shutil
import sys
import time

P = os.path.expanduser("~/atom_sorting/scripts/robot_ctl.py")
src = open(P, encoding="utf-8").read()

A1 = '''    if int(fsm_id) == 2 and cur_fsm is not None and cur_fsm != 1:
        raise SystemExit(
            f"[SAFETY BLOCK] 官方要求必须先进入阻尼态(FSM=1，下肢抱闸锁死)再切调试态(FSM=2)，当前 FSM={cur_fsm}。\\n"
            "  请先按手柄 LB+A 或执行 `robot_ctl.py fsm 1 --confirm`。"
        )
'''
N1 = A1 + '''        # 2026-12-03 19:54 实测：RPC SetFsmId(2) 后 PC1 会把升降 3 轴置为 servo_state=3（机械抱闸松开）。
        if not getattr(args, "accept_lift_release", False):
            raise SystemExit(
                "[SAFETY BLOCK] 实测(2026-12-03 19:54)：RPC SetFsmId(2) 切调试态后，PC1 会把升降 3 轴上使能\\n"
                "  （lift enabled=3/3，机械抱闸松开，由 PC1 托举）。要求下肢保持抱闸时请改用 F710 手柄 LT+RT。\\n"
                "  确认知晓并已安排升降托举/监护，请显式追加 --accept-lift-release。"
            )
'''
A2 = '''    p_fsm.add_argument("--confirm", action="store_true")
'''
N2 = A2 + '''    p_fsm.add_argument("--accept-lift-release", action="store_true",
                       help="fsm 2 必填：确认知晓 RPC 进调试态会使升降 3 轴抱闸松开（2026-12-03 实测）")
'''

for name, a in (("A1", A1), ("A2", A2)):
    n = src.count(a)
    if n != 1:
        print("[SKIP] 锚点 %s 出现 %d 次（应为 1），不做修改" % (name, n))
        sys.exit(3)

bak = P + ".bak_" + time.strftime("%Y%m%d_%H%M%S")
shutil.copy2(P, bak)
out = src.replace(A1, N1).replace(A2, N2)
open(P, "w", encoding="utf-8").write(out)
print("[OK] 已修改 %s，备份 %s" % (P, bak))
