# -*- coding: utf-8 -*-
"""一次性探针（不参与交付）：验证"拇指预置伸展量 pre_q4 是否是深进时的碰撞前锋"。

对比三组：
  cur   —— 现行 pinch：pre_f=140, pre_q4=53.6（最大伸展）, pre_q5=90, side 进入
  ret40 —— 拇指预收：pre_q4=40
  ret30 —— 拇指预收更多：pre_q4=30
在 X_w 165~205（含超出原窗口的深进）范围内看 entry_touch / 夹住与否。

用法：python -I -X utf8 thumb_probe.py <model_dir>
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import strategy_scan as ss                                   # noqa: E402
from pose_sim import run_one                                 # noqa: E402

F102, P38 = ("fingers", 102), ("press", 38)
VARIANTS = {
    "cur":   ss.strat(pre_f=140, pre_q4=53.6, pre_q5=90, entry="side", seq=[F102, P38]),
    "ret40": ss.strat(pre_f=140, pre_q4=40.0, pre_q5=90, entry="side", seq=[F102, P38]),
    "ret30": ss.strat(pre_f=140, pre_q4=30.0, pre_q5=90, entry="side", seq=[F102, P38]),
    "ret40f": ss.strat(pre_f=140, pre_q4=40.0, pre_q5=90, entry="front", seq=[F102, P38]),
}
KF, KB = 0.587, 0.5166          # M1（主假设），与既有结论同源


def main():
    data = sys.argv[1]
    model = ss.Model(data)
    mp = ss.Map(kf=KF, kb=KB)
    print("%-7s %5s %4s %4s | %-9s %-6s %-5s %-6s %-6s %s" % (
        "变体", "X_w", "Y_w", "zt", "进入碰瓶", "分类", "四指", "拇指", "掌心", "瓶位移(x,y)"))
    print("-" * 96)
    for name, st in VARIANTS.items():
        for xw in (165, 175, 185, 195, 205):
            for yw in (25, 35):
                for zt in (85, 95):
                    r = run_one(model, mp, st, xw, yw, zt)
                    print("%-7s %5d %4d %4d | %-9s %-6s %-5d %-6s %-6s %s" % (
                        name, xw, yw, zt,
                        "撞" if r["entry_touch"] else "不碰",
                        r["cls"], r["n_finger"],
                        "是" if r["thumb_contact"] else "否",
                        "是" if r["palm_contact"] else "否",
                        "%+.0f/%+.0f" % tuple(r.get("push", (0.0, 0.0))) if "push" in r else "-"))


if __name__ == "__main__":
    main()
