# -*- coding: utf-8 -*-
"""保持器"发位姿"离线对拍（不接 DDS：不创建参与者/读写器，只用官方 IDL 类构造消息对象）。

对一份计划里的每个臂段，沿保持器的真实链路走一遍并核对：
  计划段(度) → ctrl_hold.validate_move（保持器消费指令文件时做的同一套校验与度→弧度换算）
  → 按推流循环同一公式插值（last_q = q_from + (q_to − q_from)·smooth_profile(r, "smooth")）
  → 按 make_cmd 逐字段构帧（mode=0, q, dq=0, tau=0, kp, kd；增益取官方 atomW_controlParams.json）
  → 从帧对象解码（弧度）→ 度 → FK（规划器同款运动学）→ 与规划段记录的 TCP 对拍。
用法（PC2，Atom 环境）：
  python audit_wire_pose.py <plan.json> [<plan2.json> ...]
"""
import json
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.expanduser("~/atom_ctrl"))
sys.path.insert(0, os.path.expanduser("~/atom_sorting"))
sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
import ctrl_hold as CH  # noqa: E402
from dobot_atom.msg import dds_  # noqa: E402  仅 IDL 类型，不触发 DDS
from atom_skill.kinematics import AtomKinematics  # noqa: E402

R2D = 180.0 / math.pi
kp, kd = CH.load_kp_kd()
lim = CH.load_limits()
MC, UC = dds_.MotorCmd_, dds_.UpperCmd_
kin = AtomKinematics.from_config(yaml.safe_load(open(os.path.expanduser("~/atom_sorting/config/robot_config.yaml"), encoding="utf-8")))
SAG = np.array([0.0, 1.2, 0.4, 1.8, -0.3, 2.1, 0.5]) * CH.D2R       # 真机量级的实测下垂（2026-12-03 实测 1.5~2.6°）


def frame(q_rad):
    """与 ctrl_hold.make_cmd 逐字段一致。"""
    return UC(motor_cmd=[MC(mode=0, q=float(q_rad[i]), dq=0.0, tau=0.0, kp=float(kp[i]), kd=float(kd[i])) for i in range(CH.N_ARM)])


def fk(q17_rad):
    return kin.fk_arm_pose("right_arm", [float(v) * R2D for v in q17_rad[8:15]], waist_q_deg=float(q17_rad[0]) * R2D, use_tcp=True)


def interp(q_from, q_to, r):
    return q_from + (q_to - q_from) * CH.smooth_profile(r, "smooth")     # 与推流循环同一公式


def audit(path):
    P = json.load(open(path))
    st = P["state"]
    print("=" * 100)
    print("计划 %s  kind=%s ok=%s 段数=%d%s" % (os.path.join(os.path.basename(os.path.dirname(path)), os.path.basename(path)),
                                         P.get("kind", "trial"), P.get("ok"), len(P["segments"]),
                                         "  [离线复现场景]" if P.get("offline") else ""))
    q17 = np.zeros(CH.N_ARM)
    q17[0] = float(st["waist_deg"]) * CH.D2R
    q17[8:15] = np.array([float(v) for v in st["right_arm_deg"]]) * CH.D2R
    n_bad = 0
    worst_fk = worst_rp = 0.0
    for s in P["segments"]:
        q0, q1 = [float(v) for v in s["q0_deg"]], [float(v) for v in s["q1_deg"]]
        if max(abs(a - b) for a, b in zip(q17[8:15] * R2D, q0)) > 0.05:
            n_bad += 1
            print("  FAIL %-24s 段起点与上一段终点不接" % s["name"])
        cmd = {"id": 1, "cmd": "move", "axes": {"right_arm": q1}, "expect_now_deg": {"right_arm": q0}, "dur_s": float(s["dur_s"])}
        q_meas = q17.copy()
        q_meas[8:15] += SAG
        pl, why = CH.validate_move(cmd, q17, q_meas, lim, "HOLD", False, False)
        if pl is None:
            n_bad += 1
            print("  FAIL %-24s 被保持器拒绝：%s" % (s["name"], why))
            continue
        q_to = np.array(pl["q_to"])
        mask = np.array(pl["mask"], dtype=bool)
        fr = frame(q_to)                                                       # 保持器真正写出的那一帧
        dec = np.array([float(m.q) for m in fr.motor_cmd])                     # 线上弧度
        e_unit = float(np.max(np.abs(dec[8:15] * R2D - np.array(q1))))         # 解码(度) == 规划目标(度)
        e_still = float(np.max(np.abs(((q_to - q17) * ~mask) * R2D)))           # 非运动轴参考不变
        e_field = float(max(abs(float(m.mode)) + abs(float(m.dq)) + abs(float(m.tau)) for m in fr.motor_cmd))
        e_gain = float(max(max(abs(float(m.kp) - kp[i]), abs(float(m.kd) - kd[i])) for i, m in enumerate(fr.motor_cmd)))
        e_end = float(max(np.max(np.abs(interp(q17, q_to, 0.0) - q17)), np.max(np.abs(interp(q17, q_to, 1.0) - q_to))))
        mono = all(all(np.diff([q17[i], interp(q17, q_to, 0.5)[i], q_to[i]]) * np.sign(q_to[i] - q17[i]) >= -1e-12)
                   for i in np.nonzero(mask)[0])
        e_fk = e_rp = None
        if s.get("tcp1"):
            p = fk(q_to)
            e_fk = float(np.linalg.norm(np.array(p[:3]) - np.array([float(v) for v in s["tcp1"][:3]])))
            e_rp = float(max(abs(a - b) for a, b in zip(p[3:], s["tcp1"][3:]))) if len(s["tcp1"]) >= 6 else 0.0
        ok = (e_unit < 1e-9 and e_still < 1e-9 and e_field == 0.0 and e_gain < 1e-9 and e_end < 1e-12 and mono
              and (e_fk is None or (e_fk < 0.10 and e_rp < 0.01)))      # 计划里的 TCP 记录取整到 0.1 mm → 对拍阈值 0.1 mm
        n_bad += (not ok)
        if e_fk is not None:
            worst_fk = max(worst_fk, e_fk)
            worst_rp = max(worst_rp, e_rp)
        print("  %s %-24s dur=%5.1fs v_peak=%.2f°/s | 解码↔目标 %.0e° 非运动轴 %.0e° 字段 %.0e 增益 %.0e 插值端点 %.0e 单调 %s | FK(发出位姿) vs 规划 TCP %s" % (
            "OK  " if ok else "FAIL", s["name"], pl["dur"], pl["v_peak_deg_s"], e_unit, e_still, e_field, e_gain, e_end,
            "是" if mono else "否", ("%.3f mm / %.3f°" % (e_fk, e_rp)) if e_fk is not None else "—"))
        q17 = q_to
    if worst_fk:
        print("  FK 对拍最大偏差：位置 %.4f mm，姿态 %.4f°" % (worst_fk, worst_rp))
    return n_bad, len(P["segments"])


def main():
    print("官方增益（atomW_controlParams.json 下标 12..28，保持器原样下发）：")
    for j, nm in zip([0, 8, 9, 10, 11, 12, 13, 14], ["腰", "肩俯仰", "肩横滚", "肩纵摆", "肘俯仰", "肘横滚", "腕俯仰", "腕回转"]):
        print("    %-5s kp=%5.0f N·m/rad  kd=%4.1f N·m/(rad/s)" % (nm, kp[j], kd[j]))
    bad = tot = 0
    for p in sys.argv[1:]:
        b, n = audit(p)
        bad += b
        tot += n
    print("=" * 100)
    print("合计 %d 段；编码/校验/位姿对拍失败 %d 段 → %s" % (tot, bad, "保持器发出的位姿与计划一致" if bad == 0 else "有问题"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
