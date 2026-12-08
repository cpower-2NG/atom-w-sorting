#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""完整分拣任务执行器（一次一瓶）：按 task_plan.json 把臂段交给保持器（ctrl_hold.py，同一条 100Hz 推流）、
手的动作交给 hand_ctl（只写 rt/hands/cmd）。每个相位结束自动过关卡；可设检查点暂停（保持器与手指令都不停），
现场确认后 touch 续跑文件继续。任一关卡失败立即停：空手可沿来路自动退回；手里有瓶则保持夹持指令、不自动退、不退出。

不切状态机；不写 rt/lower/cmd；臂指令只经 /tmp/atom_ctrl_hold.cmd（保持器校验后执行）；手指令只经 HandCommander。

相位
  0 预检(只读)   计划 ok 且链完整；保持器 HOLD/FSM=2/上肢 17/17/推流 ≥90Hz/仅 lift 告警；右臂参考 = 首段起点(≤3°)
  1 preshape     右手 → pinch_ready（手臂动之前拇指先全对掌）       关卡：实测四指 ±12°、拇指屈 ±12°、拇指旋 ±8°
  2 approach     lift_vert → transit → pre_approach（瓶旁 100 mm）  关卡：每段 DONE、参考到位、实测偏差 ≤5°、仍 HOLD
  3 insert       按实测关节 FK 求重力下垂量 → 原地对准（≤2 次）→ 用同一校正量重解侧入终点并执行
  4 grasp        四指合到 75° → 拇指下压 38°                         关卡：序列完成、有通道提前停住、≥2 指接触，否则不抬
  5 lift_short   竖直短抬 40 mm（持瓶包络）                           关卡：臂段到位 + 接触手指仍被瓶挡着
  6 place        倾斜上提（手斜≈29°）→ 高位平移到篮子上方 → 下放到悬停（VR 示范式；投放段手倾斜 ≤35°）  关卡：每段到位 + 仍夹着
  7 release      先停手指令保持 → 拇指松开 → 四指张开                  关卡：无 stuck、四指 ≥125°、拇指旋 ≥150°
  8 retreat      篮上竖直升回高位 → transit → lift_vert → 初始位，手回全开

用法（PC2，calib_clean 的 venv；手臂须已由保持器 HOLD、头部已在观察位、右手前方留空）：
  PY=~/atom_calib_clean/.venv/bin/python
  $PY ~/atom_ctrl/plan_task.py 由 Atom 环境运行，产出 task_plan.json（见该脚本头部）
  $PY ~/atom_ctrl/task_run.py --plan <task_plan.json>                         # dry-run：只预检，不发送任何指令
  $PY ~/atom_ctrl/task_run.py --hand-check                                   # 空手手部实测（右手 → pinch_ready，臂不动）
  $PY ~/atom_ctrl/task_run.py --plan <task_plan.json> --go --stop-after insert   # 到检查点即暂停，等 touch 续跑文件
  续跑：touch /tmp/atom_task_continue      中止：touch /tmp/atom_task_abort       （持瓶失败后退出：touch /tmp/atom_task_exit）
  --stop-after 可取 preshape / approach(瓶旁) / insert(侧入完成) / lift_short(夹住短抬) / place(篮上悬停)
  --from <相位> 从该相位续跑（配合 --stop-after 后进程意外退出的情形；持瓶续跑用运行时计划文件 task_plan_rt_*.json）
退出码：0 完成；2 预检失败（未动）；3 任务中途失败；4 被用户 Ctrl+C 中断。
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import select
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)                                        # ~/atom_ctrl：hold_cmd / ctrl_hold
CALIB = os.path.expanduser("~/atom_calib_clean")                # atom_skill.tools.hand_ctl（calib_clean 的包）
SORTING = os.path.expanduser("~/atom_sorting")                  # 规划器用的运动学（与 calib_clean 那份不同，按路径加载）
if CALIB not in sys.path:
    sys.path.insert(0, CALIB)
# 现场常忘的环变：手侧 DDS 走 calib_clean 的 cyclonedds 配置（网卡/域）。这里设默认值，shell 里已设则以 shell 为准。
os.environ.setdefault("CYCLONEDDS_URI", "file://%s/config/cyclonedds.xml" % CALIB)
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")

import hold_cmd as HCMD  # noqa: E402
import sdk_limits as SL  # noqa: E402  关节限位的唯一读取/映射入口（与 ctrl_hold/规划器共用）

ALLOWED_ALARMS = ("lift",)          # 调试态下升降被固件上使能的提示，不算故障
POSE_TOL_DEG = 7.0                  # 到位判据：实测与目标（含重力稳态下垂）的允许偏差。
                                    # 2026-12-04 真机：伸展抓取位下垂达 4.98°、对齐段实测离目标 5.04° → 5.0 会误判；
                                    # 保持器自身中止线是跟踪 8°，取 7.0 仍能拦住真异常
REF_CHAIN_TOL_DEG = 3.0             # 首段起点：保持器参考与规划起点允许偏差
HOLD_STALL_DEG = 8.0                # 抬起后"仍夹着"：接触手指实测 ≥ 目标 + 8°
KEEPALIVE_HZ = 20.0                 # 复发手指令的频率（官方 ROS2 示例 20Hz）
MAX_SEG_STEP = 60.0                 # 运行时生成段的单关节行程上限（保持器上限 100°）
PINCH_READY = [140.0, 140.0, 140.0, 140.0, 53.6, 90.0]
HAND_OPEN = [176.7] * 4 + [53.6, 165.0]
RESID_OK_MM, RESID_OK_DEG = 3.0, 1.0     # 对准后相对期望位的残余
SAG_MAX_MM, SAG_MAX_DEG = 60.0, 10.0     # 允许自动校正的模型-实测偏差上限（2026-12-03 真机实测 12~24 mm / 数度；
                                         # 2026-12-04 放宽到 60：2.5 倍余量。校正本身是闭环的——对准后按残余 ≤3 mm 复核，
                                         # 远端持瓶航点另有 fallback 护栏（高度/落点），所以偏差大不等于不可信）
ALIGN_JOINT_MAX_DEG = 10.0               # 单次对准的关节修正量上限
GRASP_ALIGN_MAX_DEG = 10.0               # 到抓取位后闭环校正的单次关节修正量上限（侧移后残余可达 10+ mm）
RT_JOINT_MAX_DEG = 12.0                  # 校正后侧入终点与规划的关节差上限（在瓶边，必须紧）
RT_FAR_JOINT_MAX_DEG = 20.0              # 校正后短抬/转运/悬停航点的关节差上限（远离瓶和桌面；位姿另有 40 mm/10° 兜底，
                                         # 离线实测 38 mm/6.3° 的偏差在伸展位需 ~12°；跳分支通常 >30°）
LIMITS = os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json")
STOP_ALIAS = {"pre": "approach", "pick": "lift_short"}


# ============================================================================ 关卡（纯函数，可离线单测）
def gate_segment(status: str, info: dict, seg: dict, st: dict, idx0: int = 8) -> tuple:
    """臂段关卡。返回 (ok, 说明)。"""
    nm = seg["name"]
    if status != "DONE":
        return False, "段 %s %s：%s" % (nm, status, info.get("reason") or info.get("note") or "")
    ref, q = st.get("ref_deg") or [], st.get("q_now_deg") or []
    if len(ref) != 17 or len(q) != 17:
        return False, "段 %s：保持器状态文件不完整" % nm
    e_ref = max(abs(ref[idx0 + k] - seg["q1_deg"][k]) for k in range(7))
    e_meas = max(abs(q[idx0 + k] - seg["q1_deg"][k]) for k in range(7))
    if e_ref > 0.3:
        return False, "段 %s：保持器参考未到目标（%.2f°）" % (nm, e_ref)
    if e_meas > POSE_TOL_DEG:
        return False, "段 %s：实测离目标 %.2f° > %.1f°" % (nm, e_meas, POSE_TOL_DEG)
    if st.get("phase") != "HOLD":
        return False, "段 %s：保持器阶段 %s" % (nm, st.get("phase"))
    if st.get("fsm") != 2:
        return False, "段 %s：FSM=%s（已离开调试态）" % (nm, st.get("fsm"))
    bad = [a for a in (st.get("alarms") or []) if a not in ALLOWED_ALARMS]
    if bad:
        return False, "段 %s：告警 %s" % (nm, bad)
    return True, "段 %s 到位（实测偏差 %.2f°）" % (nm, e_meas)


def gate_preshape(meas6, preset, tol=12.0, thumb_rot_tol=8.0) -> tuple:
    if meas6 is None:
        return False, "读不到手状态"
    d = [abs(float(meas6[i]) - float(preset[i])) for i in range(6)]
    if max(d[:4]) > tol or d[4] > tol or d[5] > thumb_rot_tol:
        return False, "预置未到位 实测 %s 目标 %s（差 %s）" % (
            [round(float(v), 1) for v in meas6], [round(float(v), 1) for v in preset], [round(v, 1) for v in d])
    return True, "预置到位 %s" % [round(float(v), 1) for v in meas6]


def gate_grasp(res: dict, cfg: dict) -> tuple:
    """夹到判据：序列完成；≥min_finger_contact 根手指提前停住；require_trapped。"""
    if not res.get("ok"):
        return False, "抓握序列被中止（状态机离开调试态或读不到手状态）"
    fc = [bool(v) for v in (res.get("finger_contact") or [False] * 4)]
    n = sum(fc)
    if cfg.get("require_trapped", True) and not res.get("trapped"):
        return False, "所有通道都到位、没有通道提前停住：没夹到（不要抬）"
    if n < int(cfg.get("min_finger_contact", 2)):
        return False, "四指只有 %d 根提前停住（要求 ≥%d）" % (n, int(cfg.get("min_finger_contact", 2)))
    return True, "夹住：四指接触 %s 拇指接触 %s" % (fc, bool(res.get("thumb_contact")))


def gate_holding(meas6, finger_q: float, contact_idx, thr=HOLD_STALL_DEG) -> tuple:
    """抬起/转运后仍夹着：接触手指里**至少 2 根**仍被瓶挡着（实测 ≥ 目标 + thr）。

    单指回闭不等于瓶掉了——2026-12-04 17:00 真机：第 0 指 74.7°、其余三指 100–109°，瓶仍在手里，
    旧判据却按“每一根都必须在”中止。改为与抓握门槛 min_finger_contact=2 对齐：被挡手指 <2 才判滑出。"""
    if meas6 is None:
        return False, "读不到手状态"
    if not contact_idx:
        return False, "没有接触手指记录"
    need = min(2, len(contact_idx))
    blocked = [i for i in contact_idx if float(meas6[i]) >= finger_q + thr]
    if len(blocked) < need:
        return False, "接触手指只剩 %d 根被挡（%s）：瓶已滑出" % (
            len(blocked), [round(float(meas6[i]), 1) for i in contact_idx])
    return True, "仍夹着（%d/%d 指被挡）%s" % (
        len(blocked), len(contact_idx), [round(float(v), 1) for v in meas6[:4]])


def gate_grasp_pose(xw, yw, zt, xw_ref=205.0, yw_ref=35.0) -> tuple:
    """闭合手指前的抓取位检查。Y_w = 瓶轴离掌面距离：偏大 = 掌心悬空、只有手指接触，闭手会把瓶挤跑
    （2026-12-04 真机：Y_w=46.8 vs 规划 35，抬起时瓶滑脱）。"""
    if abs(float(xw) - float(xw_ref)) > 15.0:
        return False, "X_w=%.1f 与规划 %.1f 差 >15 mm" % (float(xw), float(xw_ref))
    if abs(float(yw) - float(yw_ref)) > 5.0:
        return False, "Y_w=%.1f 与规划 %.1f 差 >5 mm（掌心没贴住瓶身）" % (float(yw), float(yw_ref))
    if not (70.0 <= float(zt) <= 105.0):
        return False, "zt=%.1f 超出 70~105 mm" % float(zt)
    return True, "抓取位 OK（X_w=%.1f Y_w=%.1f zt=%.1f，参考 %.1f/%.1f）" % (
        float(xw), float(yw), float(zt), float(xw_ref), float(yw_ref))


def release_stuck_is_false_alarm(stuck, meas6) -> tuple:
    """松手序列报 stuck、但最终手型已完全张开 → 视为已松手。
    2026-12-04 真机：拇指旋转在「拇指松开」一步只到 112.6°（滞后），下一步补到 164.2°，四指 140°——
    瓶子已落入篮中，但中途滞后被「连续 3 帧落后」规则误报为卡滞。最终手型才是判据。"""
    if not stuck:
        return True, ""
    okg, why = gate_released(meas6)
    if okg:
        return True, "通道 %s 滞后但最终手型已张开（%s）" % (list(stuck), why)
    return False, "通道 %s 未张开（%s）" % (list(stuck), why)


def gate_released(meas6, min_finger=125.0, min_thumb_rot=150.0) -> tuple:
    if meas6 is None:
        return False, "读不到手状态"
    if min(float(v) for v in meas6[:4]) < min_finger or float(meas6[5]) < min_thumb_rot:
        return False, "手未完全张开 %s" % [round(float(v), 1) for v in meas6]
    return True, "已松开 %s" % [round(float(v), 1) for v in meas6]


def check_plan_chain(plan: dict) -> tuple:
    """计划链完整性：kind=task、ok、各臂段检查通过、相位里引用的段都存在、相邻臂段首尾相接。
    手部动作期间臂不动，所以臂关节链全程连续（不能在手部相位处断开）。"""
    if plan.get("kind") != "task":
        return False, "不是 task 计划（kind=%s）" % plan.get("kind")
    if not plan.get("ok"):
        return False, "计划 ok=false"
    segs = {s["name"]: s for s in plan.get("segments", [])}
    if not segs:
        return False, "计划没有臂段"
    for s in segs.values():
        if not (s.get("check") or {}).get("ok"):
            return False, "段 %s 路径检查未通过" % s["name"]
        if len(s["q0_deg"]) != 7 or len(s["q1_deg"]) != 7 or not s.get("dur_s"):
            return False, "段 %s 字段不全" % s["name"]
        if max(abs(a - b) for a, b in zip(s["q0_deg"], s["q1_deg"])) > MAX_SEG_STEP + 0.5:
            return False, "段 %s 单关节行程 %.1f° > %.0f°（未拆分）" % (
                s["name"], max(abs(a - b) for a, b in zip(s["q0_deg"], s["q1_deg"])), MAX_SEG_STEP)
    prev = None
    for ph in plan.get("phases", []):
        for nm in ph.get("segments", []):
            if nm not in segs:
                return False, "相位 %s 引用了不存在的段 %s" % (ph["name"], nm)
            s = segs[nm]
            if prev is not None and max(abs(a - b) for a, b in zip(prev, s["q0_deg"])) > 0.05:
                return False, "段 %s 起点与上一臂段终点不接" % nm
            prev = s["q1_deg"]
    return True, "计划链完整（%d 段，%d 相位）" % (len(segs), len(plan.get("phases", [])))


# ============================================================================ 小工具（纯函数）
def smooth(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def seg_dur(q0, q1, speed):
    """与 plan_task.py 相同的时长公式：smooth 峰值 = 1.5×均值，留 2% 余量，向上取整到 10 ms。"""
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    return mx, math.ceil(max(1.2, 1.5 * mx / speed) * 1.02 * 100) / 100.0


# ---- 速度档位：策略表由 plan_task.py 写进计划（单一来源），执行器只按名字查表 ----
def motion_class_for(name, plan):
    """段名 → 速度档位。运行时生成的段带 "(c)" 后缀，先去掉再查表。

    计划里没有 speed_policy（老计划）时一律 fine —— 老计划本来就按 3°/s 排的时长，行为不变。"""
    g = (plan or {}).get("geometry") or {}
    sp = g.get("speed_policy") or {}
    fines = tuple(sp.get("fine_names") or ())
    trans = tuple(sp.get("transit_prefixes") or ())
    n = str(name).split("#")[0].replace("(c)", "")
    carries = tuple(sp.get("carry_names") or ()) + tuple(sp.get("carry_prefixes") or ())
    if n in fines:
        return "fine"
    if carries and (n in carries or any(n.startswith(p) for p in carries)):
        return "carry"
    if any(n.startswith(p) for p in trans):
        return "transit"
    return "fine"


def speed_for_class(mclass, plan):
    """档位 → 计划里的峰值角速度。transit 缺省回落到 fine（老计划没有该字段）。"""
    g = (plan or {}).get("geometry") or {}
    fine = float(g.get("speed_deg_s") or 3.0)
    if mclass == "transit":
        return float(g.get("transit_speed_deg_s") or fine)
    if mclass == "carry":
        return float(g.get("carry_speed_deg_s") or fine)
    return fine


def hand_frame_grasp(bx, by, wx, wy, psi_deg):
    """把"瓶轴 − 腕轴"的基座系差旋回手系，返回 (X_w, Y_w)。ψ=0 时就是 (Δx, Δy)。

    与 plan_task.bottle_in_hand_frame 同一套约定（右臂 y_sign=+1）。
    闭手前的抓取位检查必须用它，否则斜向进近时会把合法位姿判成超差。"""
    c, s = math.cos(math.radians(float(psi_deg))), math.sin(math.radians(float(psi_deg)))
    dx, dy = float(bx) - float(wx), float(by) - float(wy)
    return c * dx + s * dy, -s * dx + c * dy


def _looks_like_speed_reject(why):
    """保持器拒收原因是否属于"这条指令太快/不认这个档位"（可安全降速重发）。"""
    t = str(why or "")
    return ("峰值角速度" in t) or ("motion_class" in t) or ("未知" in t and "档" in t)


def split_path(q0, q1, max_step=MAX_SEG_STEP):
    """关节空间直线按 smoothstep 曲线取子航点，使每段单关节行程 ≤ max_step（各段几何路径不变）。"""
    mx = float(np.max(np.abs(np.array(q1) - np.array(q0))))
    k = int(math.ceil(mx / max_step))
    if k <= 1:
        return [[float(v) for v in q0], [float(v) for v in q1]]
    return [[float(a + (b - a) * smooth(i / k)) for a, b in zip(q0, q1)] for i in range(k + 1)]


def sdk_limits_bad(q7_deg, j0=20, arm="right_arm"):
    """官方 jointLimit.json 检查 7 关节（留 0.5° 余量）。j0 保留兼容旧调用；实际按 arm 查 13–19/20–26。

    左/右臂限位并不镜像（左肘 [−90°,84.8°]、右肘 [−25.2°,206.3°]），所以必须按臂取；
    映射与镜像统一在 sdk_limits.py，和 ctrl_hold / 规划器同一份逻辑。"""
    try:
        raw = SL.load_raw(LIMITS)
    except FileNotFoundError:
        raw = SL.load_raw()          # 退回 ATOM_SDK_CFG / PC2 默认路径
    pairs = SL.arm_pairs_deg(arm, raw=raw)
    if j0 == 13 and not str(arm).lower().startswith("left"):
        pairs = SL.arm_pairs_deg("left_arm", raw=raw)
    elif j0 == 20 and str(arm).lower().startswith("left"):
        pairs = SL.arm_pairs_deg("left_arm", raw=raw)
    return SL.check_deg(q7_deg, pairs)


def rot_deg(R):
    c = (float(np.trace(R)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def pos_mm(T):
    return [round(float(v) * 1000.0, 1) for v in T[:3, 3]]


def r6(v):
    return None if v is None else [round(float(x), 1) for x in v]


# ============================================================================ 臂：规划器同款运动学（FK / IK）
class Arm(object):
    def __init__(self, waist_deg, speed_deg_s, arm="right_arm"):
        self.arm_name = arm
        import importlib.util
        import yaml
        path = os.path.join(SORTING, "atom_skill", "kinematics.py")
        spec = importlib.util.spec_from_file_location("atom_sorting_kin", path)
        self.K = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = self.K
        spec.loader.exec_module(self.K)
        cfg = yaml.safe_load(open(os.path.join(SORTING, "config", "robot_config.yaml"), encoding="utf-8"))
        self.kin = self.K.AtomKinematics.from_config(cfg)
        self.waist = float(waist_deg)
        self.speed = float(speed_deg_s)

    def fk(self, q7, use_tcp=True):
        """关节角(deg) → 基座系 4x4（m）。"""
        return self.kin.fk_arm_se3(self.arm_name, np.radians([float(v) for v in q7]), waist_q_rad=math.radians(self.waist),
                                   use_tcp=use_tcp)

    def se3(self, p6):
        return self.K.pose6d_mm_deg_to_se3([float(v) for v in p6])

    def ik(self, T, seed, max_iters=200):
        """位姿 → 关节角(deg)。返回 (q7, 失败原因)；用 FK 复核残差并查官方限位。"""
        if seed is None:
            return None, "IK 种子为空（上一步没有解）"
        r = self.kin.ik_arm(self.arm_name, [float(v) for v in self.K.se3_to_pose6d_mm_deg(T)], q_seed_deg=[float(v) for v in seed],
                            waist_q_deg=self.waist, use_tcp=True, position_only=False, max_iters=max_iters)
        if not getattr(r, "success", False):
            return None, "IK 不收敛"
        q = [float(v) for v in r.q_deg]
        T2 = self.fk(q)
        dp = float(np.linalg.norm(T2[:3, 3] - T[:3, 3])) * 1000.0
        dr = rot_deg(T2[:3, :3].T @ T[:3, :3])
        if dp > 1.0 or dr > 0.5:
            return None, "IK 残差过大（%.1f mm / %.1f°）" % (dp, dr)
        bad = sdk_limits_bad(q, arm=self.arm_name)
        if bad:
            return None, "解超官方限位 %s" % bad
        return q, None

    def ik_best(self, T, seeds, ref=None, max_iters=300):
        """多初值 IK：在所有收敛且残差合格的解里，取与 ref（默认第一个种子）关节差最小的。
        7 自由度冗余臂近奇异时单初值会不收敛或跳到远处解（可达 80°），这里用"规划解 + 上一航点"两个初值兜住。"""
        ref = [float(v) for v in (ref if ref is not None else seeds[0])]
        best, best_d, why, tried = None, 1e9, "没有可用种子", []
        for sd in seeds:
            if sd is None:
                continue
            key = [round(float(v), 3) for v in sd]
            if any(max(abs(a - b) for a, b in zip(key, t)) < 0.5 for t in tried):
                continue
            tried.append(key)
            q, w = self.ik(T, sd, max_iters=max_iters)
            if q is None:
                why = w
                continue
            d = max(abs(a - b) for a, b in zip(q, ref))
            if d < best_d:
                best, best_d = q, d
        if best is None:
            return None, why
        return best, None


# ============================================================================ 手（hand_ctl 封装）
class Hand(object):
    """只动 side 指定的那只手。状态读取过滤 cyclonedds 0.10 的 InvalidSample；若状态左右两半是复制出来的
    （镜像），另一只手的指令固定为启动时的读数，不跟着这只手变。"""

    def __init__(self, log_dir, side="right"):
        from atom_skill.tools.calibrate_a2 import ReadOnlyAtomDDS
        from atom_skill.tools import hand_ctl as HCTL
        self.H = HCTL
        self.side = "left" if side == "left" else "right"
        self.side_slice = slice(6, 12) if self.side == "left" else slice(0, 6)    # 状态/指令按 right-first 排列
        self.other_slice = slice(0, 6) if self.side == "left" else slice(6, 12)
        self.dds = ReadOnlyAtomDDS()
        time.sleep(0.5)
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime("hand_%Y%m%d_%H%M%S.jsonl"))
        self.other_hold = None           # 非 None：另一只手的指令固定值（状态镜像时）
        self.mirrored = False
        self._install_readers()
        self.cmder = HCTL.HandCommander(self.dds, HCTL.GAINS["sdk"], self.log_path, allow_fsm1=False, layout="right-first")
        self.keep_q12 = None
        self._keep_stop = threading.Event()
        self._keep_thread = None
        self.keep_error = None
        self.active = False              # 是否已向手发过指令

    # ---- 状态读取 ----
    def raw12(self, timeout_s=2.0):
        t0 = time.time()
        while True:
            xs = [m for m in self.dds._r_ha.take(64) if m is not None and hasattr(m, "hands")]
            if xs:
                return np.array([math.degrees(float(h.q)) for h in xs[-1].hands]), time.time()
            if time.time() - t0 >= timeout_s:
                return None, 0.0
            time.sleep(0.02)

    def _install_readers(self):
        hand = self

        def fresh(dds, timeout_s=2.0):
            q, t = hand.raw12(timeout_s)
            if q is None:
                return None, 0.0
            if hand.other_hold is not None:
                q[hand.other_slice] = hand.other_hold
            return q, t

        def latest(dds):
            q, _ = hand.raw12(0.25)
            if q is None:
                return None
            if hand.other_hold is not None:
                q[hand.other_slice] = hand.other_hold
            return q

        self.H.fresh_hands_q_deg = fresh
        self.H.latest_hands_q_deg = latest

    def detect_mirror(self, n=6):
        S = []
        for _ in range(n):
            q, _ = self.raw12()
            if q is not None:
                S.append(q)
            time.sleep(0.15)
        if len(S) < 3:
            return None
        S = np.array(S)
        dev = float(np.max(np.abs(S[:, :6] - S[:, 6:])))
        info = {"mirror_dev_deg": round(dev, 2), "jitter_deg": round(float(np.max(np.max(S, 0) - np.min(S, 0))), 2),
                "samples": len(S), "right": r6(S[-1, :6]), "left": r6(S[-1, 6:]), "mirrored": dev < 0.5}
        if dev < 0.5:
            self.mirrored = True
            self.other_hold = np.median(S[:, self.other_slice], axis=0).copy()
        return info

    def fsm(self):
        return int(self.dds.snapshot().fsm_id)

    def measured6(self):
        return self.cmder.measured6(self.side)

    def preshape(self, q6, speed=40.0, what="预置 pinch_ready"):
        self.active = True
        return self.cmder.move6(self.side, q6, speed_deg_s=speed, hold_s=0.5, what=what)

    def grasp(self, profile_name):
        self.active = True
        return self.cmder.grasp_sequence(self.side, profile_name, speed_deg_s=40.0, hold_s=0.5)

    def release(self):
        return self.cmder.release_sequence(self.side, speed_deg_s=40.0, hold_s=0.4)

    def grasp_q12(self):
        """夹住后的保持指令（本手 6 通道 + 另一只手保持值）。"""
        q, _ = self.raw12()
        if q is None:
            raise RuntimeError("读不到手状态")
        q = q.copy()
        q[self.side_slice] = [self.H.clamp_role(i, v) for i, v in enumerate(self.plan_grasp_r6)]
        if self.other_hold is not None:
            q[self.other_slice] = self.other_hold
        return [float(v) for v in q]

    # ---- 指令保持：把 12 通道目标持续重发 ----
    def keepalive_start(self, q12=None):
        if q12 is None:
            last = self.cmder.last
            if not last or not last.get("target_deg"):
                raise RuntimeError("没有可保持的手指令")
            q12 = [float(v) for v in last["target_deg"]]
        if self._keep_thread is not None and self._keep_thread.is_alive():
            self.keepalive_stop()
        self.keep_q12 = [float(v) for v in q12]
        self._keep_stop.clear()
        self.keep_error = None

        def _loop():
            period = 1.0 / KEEPALIVE_HZ
            while not self._keep_stop.is_set():
                try:
                    self.cmder._require_debug_state()
                    self.cmder.publish(self.keep_q12)
                except Exception as ex:            # 离开调试态等：停止重发，记录原因
                    self.keep_error = "%s: %s" % (type(ex).__name__, ex)
                    return
                time.sleep(period)

        self._keep_thread = threading.Thread(target=_loop, daemon=True)
        self._keep_thread.start()

    def keepalive_stop(self):
        self._keep_stop.set()
        if self._keep_thread:
            self._keep_thread.join(timeout=2.0)
            self._keep_thread = None

    def close(self):
        self.keepalive_stop()
        self.cmder.close()
        self.dds.close()


# ============================================================================ 执行器
class TaskRun(object):
    def __init__(self, args):
        self.args = args
        self.plan = json.load(open(args.plan)) if args.plan else None
        self.side = getattr(args, "arm", "right")
        self.arm_name = "left_arm" if self.side == "left" else "right_arm"
        self.IDX0 = 1 if self.side == "left" else 8          # 17 轴状态：0=waist，1..7=左臂，8..14=右臂
        self.ysign = -1.0 if self.side == "left" else 1.0    # 左臂世界 = 右臂世界镜像（y→−y）
        self.cmd_file, self.state_file = HCMD.paths(False)
        os.makedirs(args.log_dir, exist_ok=True)
        self.run_log = os.path.join(args.log_dir, time.strftime("task_run_%Y%m%d_%H%M%S.jsonl"))
        self.t0 = time.time()
        self.hand = None
        self.arm = None
        self.holding = False          # 手里是否有瓶（True 时失败也保持夹持指令、不自动退）
        self.contact_idx = []         # 夹住时被瓶挡住的手指下标
        self.done_segs = []           # 已完成的臂段名（回撤用）
        self.interrupted = False
        self.rt_path = None           # 运行时（校正后）计划文件

    # ---- 日志 ----
    def log(self, event, **kw):
        rec = {"t": round(time.time() - self.t0, 2), "event": event}
        rec.update(kw)
        with open(self.run_log, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
        print("[%6.1fs] %s %s" % (rec["t"], event, " ".join("%s=%s" % (k, v) for k, v in kw.items() if k != "ok") if kw else ""),
              flush=True)

    def say(self, ok, msg):
        self.log("GATE-PASS" if ok else "GATE-FAIL", ok=ok, msg=msg)
        return ok

    # ---- 查表 ----
    def hold_state(self, tries=3, dt=0.12):
        """读保持器状态。状态文件可能正被重写（读到半截 JSON）→ 多试几次；
        返回 {} 或字段不全表示确实读不到。2026-12-04 真机检查点曾因瞬时读失败被误判为“手柄切走”。"""
        st = {}
        for i in range(max(1, tries)):
            st = HCMD.read_state(self.state_file) or {}
            if st.get("phase") is not None and st.get("fsm") is not None:
                return st
            if i + 1 < tries:
                time.sleep(dt)
        return st

    def seg(self, name):
        return next(s for s in self.plan["segments"] if s["name"] == name)

    def phase(self, name):
        return next(p for p in self.plan["phases"] if p["name"] == name)

    def start_index(self):
        if not self.args.from_:
            return 0
        names = [p["name"] for p in self.plan["phases"]]
        if self.args.from_ not in names:
            raise SystemExit("[ABORT] --from %s 不是计划里的相位（有：%s）" % (self.args.from_, names))
        return names.index(self.args.from_)

    def first_arm_phase(self, start_idx):
        for ph in self.plan["phases"][start_idx:]:
            if ph.get("segments"):
                return ph
        return None

    # ---- 预检 ----
    def precheck(self, start_idx):
        ok, why = check_plan_chain(self.plan)
        if not self.say(ok, "计划：" + why):
            return False
        if self.plan.get("offline"):
            # 离线复现场景的计划：场景/位姿来自旧采集，可能早已变化，绝不上机
            return self.say(False, "这是离线复现场景的计划（offline=true，采集目录 %s），不能上机执行；请现场重新规划"
                            % self.plan.get("capture_dir"))
        plan_arm = self.plan.get("arm") or (
            "left" if any(s.get("group") == "left_arm" for s in self.plan.get("segments", [])) else "right")
        if plan_arm != self.side:
            return self.say(False, "计划属于%s臂（arm=%s），但当前 --arm %s；用错臂会把一条臂的关节角发给另一条"
                            % ("左" if plan_arm == "left" else "右", plan_arm, self.side))
        st = self.hold_state()
        if not st:
            return self.say(False, "读不到保持器状态文件（保持器未运行）")
        age = time.time() - float(st.get("updated", 0))
        probs = []
        if age > 1.5:
            probs.append("状态 %.1fs 未更新" % age)
        if st.get("phase") != "HOLD":
            probs.append("阶段 %s≠HOLD" % st.get("phase"))
        if st.get("fsm") != 2:
            probs.append("FSM=%s≠2" % st.get("fsm"))
        if st.get("upper_enabled") != 17:
            probs.append("上肢使能 %s/17" % st.get("upper_enabled"))
        bad = [a for a in (st.get("alarms") or []) if a not in ALLOWED_ALARMS]
        if bad:
            probs.append("告警 %s" % bad)
        if float(st.get("rate_hz") or 0) < 90:
            probs.append("推流频率 %s Hz" % st.get("rate_hz"))
        hips_plan = (self.plan.get("state") or {}).get("hips_height_mm")
        try:
            if hips_plan is not None and abs(float(hips_plan) - float(st.get("hips_mm"))) > 5.0:
                probs.append("升降高度 %.1f 与规划时 %.1f 差 >5 mm（请重新规划）" % (float(st.get("hips_mm")), float(hips_plan)))
        except (TypeError, ValueError):
            pass
        ph = self.first_arm_phase(start_idx)
        if ph is None:
            probs.append("计划里（从起始相位起）没有臂段")
        else:
            ref = st.get("ref_deg") or []
            if len(ref) != 17:
                probs.append("保持器状态里没有 17 轴参考")
            else:
                q0 = self.seg(ph["segments"][0])["q0_deg"]
                dev = max(abs(ref[self.IDX0 + k] - q0[k]) for k in range(7))
                if dev > REF_CHAIN_TOL_DEG:
                    probs.append("右臂参考与首段（%s）起点偏差 %.2f° > %.1f°（姿态变了，请重新规划）" % (
                        ph["segments"][0], dev, REF_CHAIN_TOL_DEG))
        if probs:
            return self.say(False, "保持器：" + "；".join(probs))
        self.log("PRECHECK", hold="ok", pid=st.get("pid"), hips_mm=st.get("hips_mm"), from_phase=self.args.from_,
                 stop_after=self.args.stop_after)
        return True

    def hand_precheck(self):
        if self.hand.fsm() != 2:
            return self.say(False, "手：FSM=%d≠2" % self.hand.fsm())
        m = self.hand.measured6()
        if m is None:
            return self.say(False, "手：读不到 rt/hands/state")
        info = self.hand.detect_mirror()
        if info is None:
            return self.say(False, "手：采不到稳定的 rt/hands/state")
        self.log("HAND-STATUS", **info)
        if self.hand.mirrored:
            other = "左手" if self.hand.side == "right" else "右手"
            print("  [注意] 手状态左右两半完全相同（最大差 %.2f°）：按\"镜像\"处理，%s指令固定为启动读数 %s，不跟着%s变；"
                  "请现场确认动的是%s。" % (info["mirror_dev_deg"], other, r6(self.hand.other_hold),
                                          "右手" if other == "左手" else "左手", "右手" if self.hand.side == "right" else "左手"))
        m_cn = "右手" if self.hand.side == "right" else "左手"
        return self.say(True, "手：FSM=2，%s实测 %s，%d 个采样抖动 %.2f°" % (m_cn, r6(m), info["samples"], info["jitter_deg"]))

    # ---- 臂段 ----
    def arm_move(self, seg):
        nm = seg["name"]
        st = self.hold_state()
        ref = st.get("ref_deg") or []
        if len(ref) == 17:
            dev = max(abs(ref[self.IDX0 + k] - seg["q0_deg"][k]) for k in range(7))
            if dev > REF_CHAIN_TOL_DEG:
                return False, "段 %s：保持器参考与段起点偏差 %.2f°（顺序不对或臂被移动过）" % (nm, dev), st
        cmd = {"id": int(time.time() * 1000) % 1000000000, "cmd": "move", "axes": {self.arm_name: [float(v) for v in seg["q1_deg"]]},
               "expect_now_deg": {self.arm_name: [float(v) for v in seg["q0_deg"]]}, "dur_s": float(seg["dur_s"])}
        # 速度档位原样转发：transit 需要新版 ctrl_hold（MOVE_PEAK_TRANSIT_DEG_S）；
        # 老版保持器会忽略该字段但仍按 3°/s 校验时长，所以计划侧不会因此变快也不会被误拒。
        if seg.get("motion_class"):
            cmd["motion_class"] = str(seg["motion_class"])
        HCMD.write_cmd(cmd, self.cmd_file)
        self.log("ARM-START", seg=nm, dur_s=seg["dur_s"], dmax_deg=seg.get("dmax_deg"), holding=bool(seg.get("holding")),
                 runtime=bool(seg.get("runtime")), motion_class=cmd.get("motion_class", "fine"))
        status, info = HCMD.wait_result(cmd["id"], max(10.0, seg["dur_s"] + 15.0), self.state_file)
        # 等状态文件刷新到"终态后的实测"。保持器每轮循环都会 save_state（100 Hz），但 wait_result 返回时
        # 文件可能还是运动末尾的一帧；默认 0.4 s 是保守值。真机上可按 --settle-s 压低（0.15~0.3），
        # 这里把实际等待记进日志，便于现场统计。
        _t_settle0 = time.time()
        time.sleep(max(0.0, float(getattr(self.args, "settle_s", 0.4))))
        self.log("ARM-SETTLE", seg=nm, settle_s=round(float(getattr(self.args, "settle_s", 0.4)), 3),
                 wait_s=round(time.time() - _t_settle0, 3))
        st = self.hold_state()
        ok, why = gate_segment(status, info, seg, st, self.IDX0)
        # 保持器档位不匹配时的自动降级：新计划按 6/12°/s 排的段，遇到还没升级的 ctrl_hold（上限 3°/s，
        # 或压根不认 motion_class）会被"峰值角速度超上限"拒收。此时参考没有被改动（validate_move 先拒后改），
        # 可以原地把速度减半重发；最多两次（6→3→1.5），不猜对方上限是多少。
        tries = 0
        while (not ok) and _looks_like_speed_reject(why) and tries < 2:
            tries += 1
            cur = float(seg.get("speed_deg_s") or speed_for_class("fine", self.plan))
            spd = max(1.0, cur / 2.0)
            mx, dur = seg_dur(seg["q0_deg"], seg["q1_deg"], spd)
            cmd2 = dict(cmd)
            cmd2["id"] = (int(time.time() * 1000) + tries) % 1000000000
            cmd2["dur_s"] = dur
            cmd2.pop("motion_class", None)          # 退回到老协议：不带档位字段，只给时长
            self.log("SPEED-FALLBACK", seg=nm, reason=why, from_deg_s=round(cur, 2),
                     to_deg_s=round(spd, 2), dur_s=dur, attempt=tries)
            HCMD.write_cmd(cmd2, self.cmd_file)
            status, info = HCMD.wait_result(cmd2["id"], max(10.0, dur + 15.0), self.state_file)
            time.sleep(max(0.0, float(getattr(self.args, "settle_s", 0.4))))
            st = self.hold_state()
            seg = dict(seg, dur_s=dur, motion_class="fine", speed_deg_s=spd, dmax_deg=round(mx, 2))
            ok, why = gate_segment(status, info, seg, st, self.IDX0)
        return ok, why, st

    def do_segments(self, names, check_holding=False):
        for nm in names:
            ok, why, st = self.arm_move(self.seg(nm))
            if not self.say(ok, why):
                return False
            if check_holding:
                okh, whyh = gate_holding(self.hand.measured6(), self.plan["hand"]["finger_q"], self.contact_idx)
                if not self.say(okh, whyh):
                    return False
            self.done_segs.append(nm)
        return True

    # ---- 手部动作 ----
    def do_preshape(self, ph):
        preset = self.plan["hand"]["preshape"]
        ok, why = gate_preshape(self.hand.preshape(preset), preset)
        if not self.say(ok, why):
            return False
        raw, _ = self.hand.raw12()
        self.log("HAND-AFTER-PRESHAPE", right=None if raw is None else r6(raw[:6]), left=None if raw is None else r6(raw[6:]),
                 mirrored=self.hand.mirrored)
        if self.hand.mirrored and raw is not None:
            follow = max(abs(float(a) - float(b)) for a, b in zip(raw[:6], raw[6:]))
            self.log("NOTE", msg="预置后左右读数最大差 %.2f°：%s" % (follow, "仍是镜像（另一只手读数跟着本手变）" if follow < 0.5 else "不再相同"))
        self.hand.keepalive_start()                       # 臂运动/检查点期间持续重发 pinch_ready
        return True

    def do_grasp(self, ph):
        if self.hand.fsm() != 2:
            return self.say(False, "抓握前 FSM≠2")
        self.hand.keepalive_stop()                        # 抓握序列自己发指令，保持线程必须先停
        res = self.hand.grasp(ph.get("profile", "pinch"))
        fc = [bool(v) for v in res.get("finger_contact", [])]
        self.log("GRASP", ok=res.get("ok"), finger_contact=fc, thumb_contact=res.get("thumb_contact"), trapped=res.get("trapped"),
                 steps=[{"name": s["name"], "measured6": s.get("measured6"), "cmd6": s.get("cmd6")} for s in res.get("steps", [])])
        ok, why = gate_grasp(res, ph.get("gate", {}))
        if not ok:
            # 没夹到：张回 pinch_ready（拇指保持对掌，不扫瓶），不抬
            self.hand.preshape(self.plan["hand"]["preshape"], what="未夹到，张回 pinch_ready")
            self.hand.keepalive_start()
            return self.say(False, why)
        self.contact_idx = [i for i in range(4) if fc[i]]
        self.holding = True
        self.hand.keepalive_start()                       # 夹住了：从现在起持续重发夹持指令
        time.sleep(0.5)
        if self.hand.keep_error:
            return self.say(False, "夹持指令保持失败：%s" % self.hand.keep_error)
        return self.say(True, why)

    def do_lift_short(self, ph):
        ok = self.do_segments(ph["segments"], check_holding=True)
        if not ok and self.hand.keep_error:
            self.log("NOTE", msg="手保持指令已停：%s" % self.hand.keep_error)
        return ok

    def do_release(self, ph):
        self.hand.keepalive_stop()                        # 必须先停：否则 20Hz 线程在松手期间还在发闭合指令
        try:
            ok = self.hand.release()
        except RuntimeError as ex:
            self.hold_grip()
            return self.say(False, "释放被拒：%s" % ex)
        if not ok:
            self.hold_grip()
            return self.say(False, "释放序列被中止（状态机离开调试态或读不到手状态）")
        stuck = (self.hand.cmder.last_release or {}).get("stuck") or []
        if stuck:
            # 最终手型若已完全张开，说明只是张开过程中通道滞后（拇指旋转常见），瓶子并未钩住（2026-12-04 真机）
            okfb, whyfb = release_stuck_is_false_alarm(stuck, self.hand.measured6())
            if okfb:
                self.log("RELEASE-STUCK-IGNORED", stuck=stuck, note=whyfb)
                print("  [注意] 松手过程报通道 %s 滞后，但最终手型已完全张开：%s —— 按已松手处理" % (stuck, whyfb), flush=True)
            else:
                self.hand.keepalive_start()               # 保持松手指令（已张开的通道不再动）
                self.log("RELEASE-STUCK", stuck=stuck, note=whyfb)
                return self.say(False, "释放卡滞（瓶钩在手指上或手蹭到篮沿）通道 %s：不撤退，停在篮上方等人工目视确认" % stuck)
        okg, why = gate_released(self.hand.measured6())
        if not okg:
            self.hand.keepalive_start()
            return self.say(False, why + "：不撤退，等人工目视确认")
        self.holding = False
        self.hand.keepalive_start()                       # 回程期间保持松开后的手型
        return self.say(True, why)

    def hold_grip(self):
        """持瓶状态下出错：确保夹持指令仍在重发（进程不退出、不撤退）。"""
        if self.holding and self.hand.keep_error is None:
            try:
                self.hand.keepalive_start()
            except RuntimeError:
                pass

    # ---- 侧入：按实测关节做重力下垂校正，再重解侧入终点并执行 ----
    def measure(self, T_des):
        """返回 (S, R, q_m, q_r)：S = 指令系下的模型-实测偏差（inv(T_cmd)·T_act），R = 相对期望位的残余。"""
        st = self.hold_state()
        q_m, q_r = [float(v) for v in st["q_now_deg"][self.IDX0:self.IDX0 + 7]], [float(v) for v in st["ref_deg"][self.IDX0:self.IDX0 + 7]]
        T_cmd, T_act = self.arm.fk(q_r), self.arm.fk(q_m)
        return np.linalg.inv(T_cmd) @ T_act, np.linalg.inv(T_des) @ T_act, q_m, q_r

    def expected_waypoints(self):
        names = ["pre_approach", "grasp", "lift_short"]
        if any(p["name"] == "place" for p in self.plan["phases"]):
            names += ["transit_high", "hover"]
        return names

    def tail_spec(self):
        """place 段的 [段名, 终点航点] 列表。新版计划带 place_chain（VR 示范式：short->rise → rise->over → over->hover）；
        旧版计划没有这个字段，按 short->over / over->hover。"""
        return self.plan.get("place_chain") or [["short->over", "transit_high"], ["over->hover", "hover"]]

    def planned_q(self, name):
        """航点 name 的规划关节解：对应相位里最后一个以该段名开头的臂段终点（对准段名不同，不会被误取）。"""
        if name in ("rise", "transit_high", "hover"):
            seg_name = next(s for s, w in self.tail_spec() if w == name)
            return self.seg([n for n in self.phase("place")["segments"] if n.startswith(seg_name)][-1])["q1_deg"]
        src = {"pre_approach": ("approach", "transit->pre_approach"), "grasp": ("insert", "pre->grasp"),
               "lift_short": ("lift_short", "grasp->lift_short")}[name]
        return self.seg([n for n in self.phase(src[0])["segments"] if n.startswith(src[1])][-1])["q1_deg"]

    def solve_corrected(self, S, wp):
        """按模型-实测偏差 S 重解侧入终点及其后的持瓶航点（规划位姿·inv(S)）。以各航点的规划关节解为种子：
        7 自由度冗余下同一位置能解出差近 10° 的关节解，只有以规划解为种子，校正才只是一个小增量。
        全部解出且与规划差 ≤ RT_JOINT_MAX_DEG 才返回 (q_g, {航点: q}, None)，否则 (None, None, 原因)。臂不动。"""
        A = self.arm
        S_inv = np.linalg.inv(S)
        q_g, why = A.ik(A.se3(wp["grasp"]) @ S_inv, seed=self.planned_q("grasp"))
        if q_g is None:
            return None, None, "校正后侧入终点：" + why
        d_g = max(abs(a - b) for a, b in zip(q_g, self.planned_q("grasp")))
        if d_g > RT_JOINT_MAX_DEG:
            return None, None, "校正后侧入终点与规划差 %.1f° 超过上限 %.0f°" % (d_g, RT_JOINT_MAX_DEG)
        qs, notes, prev = {}, [], q_g
        for k in ("lift_short", "transit_high", "hover"):
            if k not in wp:
                continue
            qp = self.planned_q(k)
            qq, why = A.ik_best(A.se3(wp[k]) @ S_inv, [qp, prev], ref=qp)
            if qq is not None:
                dq = max(abs(a - b) for a, b in zip(qq, qp))
                lim_ = RT_JOINT_MAX_DEG if k == "lift_short" else RT_FAR_JOINT_MAX_DEG
                if dq <= lim_:
                    qs[k] = qq
                    prev = qq
                    continue
                why = "校正解与规划差 %.1f° 超过上限 %.0f°" % (dq, lim_)
            # 解不出或跳太远：远端持瓶航点允许"按规划解执行"，但先按 fk(规划解)·S 推算实际位姿，
            # 确认仍在安全范围（高度/落点）。侧入终点绝不兜底——它决定抓不抓得到瓶。
            okf, msg = self.far_fallback_ok(k, qp, S)
            if not okf:
                return None, None, "校正后航点 %s：%s；兜底也不行：%s" % (k, why, msg)
            qs[k] = qp
            notes.append({"waypoint": k, "reason": why, "fallback": msg})
            prev = qp
        self.log("CORRECTED", grasp_dq_deg=round(d_g, 2), waypoints={k: round(max(abs(a - b) for a, b in zip(v, self.planned_q(k))), 2)
                                                              for k, v in qs.items()}, fallback=notes)
        return q_g, qs, None

    def far_fallback_ok(self, key, qp, S):
        """远端持瓶航点不校正时：实际 ≈ fk(qp)·S，按此推算离桌高度/落点是否仍安全。返回 (ok, 说明)。"""
        T_est = self.arm.fk(qp) @ S
        p = [float(v) * 1000.0 for v in T_est[:3, 3]]
        n, d = self.plan["table"]["normal"], self.plan["table"]["d"]
        tz = (-float(d) - float(n[0]) * p[0] - float(n[1]) * p[1]) / float(n[2])
        h = p[2] - tz
        wps = self.plan.get("waypoints_deg") or {}
        rim = float(wps.get("rim_h") or 100.0)
        if key == "lift_short":
            return (h >= 150.0), "按规划解执行，推算短抬离桌 %.0f mm（下限 150）" % h
        if key == "transit_high":
            return (h >= rim + 100.0), "按规划解执行，推算过篮离桌 %.0f mm（下限 篮沿%.0f+100）" % (h, rim)
        if key == "hover":
            floor = max(138.0, rim + 50.0)
            if h < floor:
                return False, "推算松手离桌 %.0f mm，低于下限 %.0f" % (h, floor)
            drop = wps.get("drop_xy")
            if not drop:
                return True, "按规划解执行，推算松手离桌 %.0f mm（计划无落点，未核对水平位置）" % h
            dh = math.hypot(p[0] - float(drop[0]), p[1] - float(drop[1]))
            return (dh <= 130.0), "按规划解执行，推算落点偏离篮心 %.0f mm（上限 130，近侧投放）、离桌 %.0f mm" % (dh, h)
        return False, "该航点不支持兜底"

    def do_insert(self, ph):
        """到瓶旁 100 mm 处：按实测关节 FK 求模型-实测偏差 S（重力下垂）→ 原地对准（≤2 次，每次 ≤10°）→
        用最终 S 重解侧入终点和其后持瓶航点 → 执行侧入。任何一步解不出或超限都停在这里（空手、瓶旁、无接触）。"""
        A = self.arm
        wp = self.plan.get("waypoint_tcp") or {}
        miss = [k for k in self.expected_waypoints() if k not in wp]
        if miss:
            return self.say(False, "计划缺少航点位姿 waypoint_tcp%s（请用新版 plan_task.py 重新规划）" % miss)
        # ---- 手型前提闸：approach 阶段可能跑了几十秒，期间手只靠 keepalive 重发保持。
        # 若重发中断/被状态机打断，手可能已经不在 pinch_ready，此时侧入+闭手会把瓶子捏偏或捏空。
        # 进场（会动臂）之前先确认手型；偏差超限就地复位一次，复位不到位就不进。
        # sim_exec 之类的纯臂演练没有 Hand 对象，跳过这道闸（它本来就不含手部相位）。
        if getattr(self, "hand", None) is not None:
            preset = self.plan["hand"]["preshape"]
            m0 = self.hand.measured6()
            ok_h, why_h = gate_preshape(m0, preset)
            if not ok_h:
                self.log("HAND-PREGATE", ok=False, meas=None if m0 is None else r6(m0), note=why_h)
                self.hand.preshape(preset, what="进场前手型复位")
                self.hand.keepalive_start()
                m1 = self.hand.measured6()
                ok_h, why_h = gate_preshape(m1, preset)
                if not ok_h:
                    return self.say(False, "进场前手型复位失败：%s（臂未动）" % why_h)
                self.log("HAND-PREGATE", ok=True, meas=None if m1 is None else r6(m1), note="已复位：" + why_h)
            else:
                self.log("HAND-PREGATE", ok=True, meas=None if m0 is None else r6(m0), note=why_h)
        T_pre = A.se3(wp["pre_approach"])
        S = None
        for it in (1, 2):
            S, R, q_m, q_r = self.measure(T_pre)
            rp, rr = np.linalg.norm(R[:3, 3]) * 1000.0, rot_deg(R[:3, :3])
            sp, sr = np.linalg.norm(S[:3, 3]) * 1000.0, rot_deg(S[:3, :3])
            self.log("MEASURE", iter=it, residual_mm=round(rp, 1), residual_deg=round(rr, 2), model_meas_mm=round(sp, 1),
                     model_meas_deg=round(sr, 2), meas_mm=pos_mm(A.fk(q_m)), ref_mm=pos_mm(A.fk(q_r)), q_meas=r6(q_m))
            if it == 1:                                   # 动臂之前先确认：按这个偏差校正后的整条链都能解出来
                q_g0, qs0, why = self.solve_corrected(S, wp)
                if q_g0 is None:
                    return self.say(False, why + "（臂未动）")
            if rp <= RESID_OK_MM and rr <= RESID_OK_DEG:
                break
            if sp > SAG_MAX_MM or sr > SAG_MAX_DEG:
                return self.say(False, "模型与实测偏差 %.0f mm / %.1f° 超过自动校正上限（%.0f mm / %.0f°），不做校正" % (
                    sp, sr, SAG_MAX_MM, SAG_MAX_DEG))
            q_fix, why = A.ik(T_pre @ np.linalg.inv(S), seed=q_r)
            if q_fix is None:
                return self.say(False, "对准段：" + why)
            dq = max(abs(a - b) for a, b in zip(q_fix, q_r))
            if dq > ALIGN_JOINT_MAX_DEG:
                return self.say(False, "对准修正量 %.1f° 超过上限 %.0f°" % (dq, ALIGN_JOINT_MAX_DEG))
            if dq < 0.05:
                break
            seg = self.make_seg("pre->align#%d" % it, q_r, q_fix)
            self.append_seg("approach", seg)
            ok, why, st = self.arm_move(seg)
            if not self.say(ok, why):
                return False
            self.done_segs.append(seg["name"])
        S, R, q_m, q_r = self.measure(T_pre)
        rp, rr = np.linalg.norm(R[:3, 3]) * 1000.0, rot_deg(R[:3, :3])
        if rp > 12.0 or rr > 4.0:
            return self.say(False, "对准后残余仍为 %.1f mm / %.1f°，不侧入" % (rp, rr))
        q_g, qs, why = self.solve_corrected(S, wp)
        if q_g is None:
            return self.say(False, why + "（臂在瓶旁，未侧入）")
        self.rebuild_tail(q_r, q_g, qs, S)
        ok = self.do_segments(self.phase("insert")["segments"])
        if not ok:
            return False
        # 侧移 100 mm 后"模型-实测偏差"与瓶旁不同（2026-12-04 真机：抓取位 Y_w 偏 +11.8 mm，掌心悬空 17 mm，
        # 只有手指接触，闭手时把瓶挤跑）。在抓取位再闭环校正一次，然后检查掌心是否贴住瓶面，超差就不闭手。
        T_g = A.se3(wp["grasp"])
        aligned = False
        q_after = None                 # 最后一条已执行的校正段终点（= 保持器参考）；重建短抬要从它起步才能接上
        for it in (1, 2):
            S2, R2, q_m, q_r = self.measure(T_g)
            rp2, rr2 = np.linalg.norm(R2[:3, 3]) * 1000.0, rot_deg(R2[:3, :3])
            self.log("MEASURE-GRASP", iter=it, residual_mm=round(rp2, 1), residual_deg=round(rr2, 2),
                     model_meas_mm=round(np.linalg.norm(S2[:3, 3]) * 1000.0, 1), model_meas_deg=round(rot_deg(S2[:3, :3]), 2))
            if rp2 <= 2.0 and rr2 <= 0.5:
                q_after = q_r
                break
            q_fix, why = A.ik(T_g @ np.linalg.inv(S2), seed=q_r)
            if q_fix is None:
                return self.say(False, "抓取位校正：" + why + "（未闭合手指，臂停在瓶旁）")
            dq = max(abs(a - b) for a, b in zip(q_fix, q_r))
            if dq > GRASP_ALIGN_MAX_DEG:
                return self.say(False, "抓取位校正量 %.1f° 超过上限 %.0f°（未闭合手指）" % (dq, GRASP_ALIGN_MAX_DEG))
            if dq < 0.05:
                q_after = q_r
                break
            seg = self.make_seg("grasp->align#%d" % it, q_r, q_fix)
            self.append_seg("insert", seg)
            ok, why, st = self.arm_move(seg)
            if not self.say(ok, why):
                return False
            self.done_segs.append(seg["name"])
            q_after = q_fix
            aligned = True
        if aligned:
            # 对齐后抓取位起点变了：用实际起点重建短抬段并重算时长（否则保持器会按旧时长判峰值超限拒绝）
            P = self.plan
            segs = {s["name"]: s for s in P["segments"]}
            ph = {p["name"]: p for p in P["phases"]}
            olds = [segs[n] for n in ph["lift_short"]["segments"] if n in segs]
            chk = olds[-1].get("check") if olds else None
            lst = self.add_rt("grasp->lift_short(c)", q_after, qs["lift_short"], True, chk)
            for s in olds:
                segs.pop(s["name"], None)
            ph["lift_short"]["segments"] = [s["name"] for s in lst]
            for s in lst:
                segs[s["name"]] = s
            P["segments"] = [segs[n] for p in P["phases"] for n in p.get("segments", []) if n in segs]
            self.save_rt()
        # 闭手前的抓取位检查：X_w / Y_w / zt（Y_w 与规划差 >5 mm = 掌心没贴住瓶身 → 不闭手）
        # 斜向前伸 ψ≠0 时，必须把"瓶轴 − 腕轴"旋回手系再比；直接比基座系差会把合法抓取位判成超差。
        g = self.plan.get("geometry") or {}
        xw_ref, yw_ref = float(g.get("x_w") or 205.0), float(g.get("y_w") or 35.0)
        psi = float(g.get("approach_yaw_deg") or 0.0)
        bx, by = self.plan["target"]["axis_xy"]
        n, d = self.plan["table"]["normal"], self.plan["table"]["d"]
        Tw = A.fk(self.hold_state()["q_now_deg"][self.IDX0:self.IDX0 + 7], use_tcp=False)
        wx, wy, wz = [float(v) * 1000.0 for v in Tw[:3, 3]]
        tz = (-float(d) - n[0] * wx - n[1] * wy) / n[2]
        xw_act, yw_act = hand_frame_grasp(bx, by, wx, wy, psi)
        # 左臂是右臂的镜像：按真实左臂坐标系算出的 Y_w 与右臂约定反号，乘 ysign 回右臂约定再比 plan 的 y_w
        yw_act = self.ysign * yw_act
        okp, whyp = gate_grasp_pose(xw_act, yw_act, wz - tz, xw_ref, yw_ref)
        self.log("GRASP-POSE-ACTUAL", X_w=round(xw_act, 1), Y_w=round(yw_act, 1), zt=round(wz - tz, 1),
                 yaw_deg=round(psi, 1), ref=[xw_ref, yw_ref], ok=okp, note=whyp)
        if not okp:
            return self.say(False, "抓取位不合格：%s（未闭合手指，臂停在瓶旁）" % whyp)
        return True

    # ---- 运行时段生成 ----
    def make_seg(self, name, q0, q1, holding=False, check=None):
        A = self.arm
        mclass = motion_class_for(name, self.plan)
        spd = speed_for_class(mclass, self.plan)
        mx, dur = seg_dur(q0, q1, spd)
        return {"name": name, "group": self.arm_name, "q0_deg": [round(v, 3) for v in q0], "q1_deg": [round(v, 3) for v in q1],
                "dmax_deg": round(mx, 2), "dur_s": dur, "holding": bool(holding), "included": True, "runtime": True,
                "speed_deg_s": spd, "motion_class": mclass,
                "tcp0": [round(float(v), 1) for v in A.K.se3_to_pose6d_mm_deg(A.fk(q0))],
                "tcp1": [round(float(v), 1) for v in A.K.se3_to_pose6d_mm_deg(A.fk(q1))],
                "check": copy.deepcopy(check) if check else {"ok": True, "summary": "运行时校正段（规划路径 ±%d mm 内）" % int(SAG_MAX_MM)}}

    def add_rt(self, name, q0, q1, holding, check):
        pts = split_path(q0, q1)
        return [self.make_seg(name + ("" if len(pts) == 2 else "#%d" % (i + 1)), pts[i], pts[i + 1], holding, check)
                for i in range(len(pts) - 1)]

    def append_seg(self, phase_name, seg):
        self.phase(phase_name).setdefault("segments", []).append(seg["name"])
        self.plan["segments"].append(seg)

    def rebuild_tail(self, q_pre, q_g, qs, S):
        """用校正后的航点重生成 insert / lift_short / place / retreat 的臂段，替换规划段，并落盘运行时计划。"""
        P = self.plan
        segs = {s["name"]: s for s in P["segments"]}
        ph = {p["name"]: p for p in P["phases"]}

        def ck_of(prefix, last=False):
            c = [segs[s["name"]]["check"] for p in P["phases"] for s in [segs[n] for n in p.get("segments", []) if n in segs]
                 if s["name"].startswith(prefix)]
            return c[-1 if last else 0] if c else None

        new = {"insert": self.add_rt("pre->grasp(c)", q_pre, q_g, False, ck_of("pre->grasp"))}
        if "lift_short" in qs:
            new["lift_short"] = self.add_rt("grasp->lift_short(c)", q_g, qs["lift_short"], True, ck_of("grasp->lift_short"))
        if "hover" in qs:
            segs_rt, q_from = [], qs["lift_short"]
            for seg_name, key in self.tail_spec():
                q_to = qs.get(key) or self.planned_q(key)          # rise 只是过渡点，不校正；转运高点/悬停点用校正解
                segs_rt += self.add_rt(seg_name + "(c)", q_from, q_to, True, ck_of(seg_name))
                q_from = q_to
            new["place"] = segs_rt
            back = ph["retreat"]["segments"]
            rest = []
            for i, nm in enumerate(back[1:], start=1):
                s = copy.deepcopy(segs[nm])
                if i == 1:
                    s = self.make_seg(s["name"], qs["transit_high"], s["q1_deg"], s.get("holding", False), s.get("check"))
                rest.append(s)
            new["retreat"] = self.add_rt("hover->retreat(c)", qs["hover"], qs["transit_high"], False,
                                         segs[back[0]]["check"] if back and back[0] in segs else None) + rest
        for name, lst in new.items():
            ph[name]["segments"] = [s["name"] for s in lst]
        byname = {s["name"]: s for s in P["segments"]}
        for lst in new.values():
            for s in lst:
                byname[s["name"]] = s
        P["segments"] = [byname[n] for p in P["phases"] for n in p.get("segments", [])]
        P["runtime_correction"] = {"sag_mm": pos_mm(S), "sag_deg": round(rot_deg(S[:3, :3]), 2),
                                   "note": "按实测关节 FK 求得的模型-实测偏差；校正后航点 = 规划位姿 · inv(S)"}
        self.save_rt()

    def save_rt(self):
        """把当前运行时计划落盘并复核链完整性（重建后调用）。"""
        P = self.plan
        self.rt_path = os.path.join(self.args.log_dir, "task_plan_rt_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        json.dump(P, open(self.rt_path, "w"), indent=2, ensure_ascii=False)
        ok, why = check_plan_chain(P)
        rc = P.get("runtime_correction") or {}
        self.log("RT-PLAN", path=self.rt_path, sag_mm=rc.get("sag_mm"), sag_deg=rc.get("sag_deg"), chain_ok=ok, chain=why)
        return ok, why

    # ---- 检查点 / 持瓶等待 ----
    def pause(self, tag):
        c, a = self.args.continue_file, self.args.abort_file
        for f in (c, a):
            if os.path.exists(f):
                os.remove(f)                                   # 清掉上次残留
        self.log("CHECKPOINT", name=tag, holding=self.holding)
        print("\n>>> 检查点 [%s]：保持器继续 HOLD，手指令持续重发（手里%s）。\n    现场确认无误 → touch %s 继续；"
              "要中止 → touch %s\n" % (tag, "有瓶" if self.holding else "空手", c, a), flush=True)
        t_wait, k, bad = time.time(), 0, 0
        while time.time() - t_wait < self.args.pause_timeout_s:
            if os.path.exists(c):
                self.log("CHECKPOINT-CONTINUE", name=tag)
                return "continue"
            if os.path.exists(a):
                self.log("CHECKPOINT-ABORT", name=tag)
                return "abort"
            st = self.hold_state(tries=3)
            age = time.time() - float(st.get("updated") or 0.0)
            if st.get("phase") != "HOLD" or st.get("fsm") != 2 or age > 3.0:
                bad += 1
                if bad >= 8:                                   # 连续约 1.6 s 读不到/状态不对，才判定手柄切走或保持器已停
                    self.log("NOTE", msg="检查点期间保持器阶段 %s / FSM %s / 状态龄 %.1fs（连续 %d 次；手柄切走了？）" % (
                        st.get("phase"), st.get("fsm"), age, bad))
                    return "abort"
                time.sleep(0.2)
                k += 1
                continue
            bad = 0
            if self.hand.keep_error:
                self.log("NOTE", msg="手指令保持已停：%s" % self.hand.keep_error)
                return "abort"
            if k % 25 == 0:
                raw, _ = self.hand.raw12()
                qm = None if raw is None else (raw[:6] if self.hand.side == "right" else raw[6:])
                self.log("CHECKPOINT-WAIT", name=tag, hips_mm=st.get("hips_mm"), rate_hz=st.get("rate_hz"),
                         hand=None if qm is None else r6(qm))
            time.sleep(0.2)
            k += 1
        self.log("CHECKPOINT-TIMEOUT", name=tag)
        return "abort"

    def wait_release_holding(self):
        """持瓶状态下进程不能一走了之：夹持指令持续重发，直到人工取下瓶并放行。"""
        f = self.args.exit_file
        print("\n[注意] 手里有瓶：夹持指令持续重发，本进程不退出（臂停在当前位置，保持器继续推流）。\n"
              "  人工托住并取下瓶后执行：touch %s（终端前台运行时也可按回车）" % f, flush=True)
        while not os.path.exists(f):
            if self.hand.keep_error:
                print("  [注意] 手保持指令已停：%s（已离开调试态，手可能已卸力）" % self.hand.keep_error, flush=True)
                break
            if sys.stdin.isatty():
                r, _, _ = select.select([sys.stdin], [], [], 0.2)
                if r and sys.stdin.readline():
                    break
            time.sleep(0.2)
        self.hand.close()

    # ---- 主流程 ----
    def run(self):
        try:
            start_idx = self.start_index()
            if not self.precheck(start_idx):
                return 2
            phases = self.plan["phases"]
            self.log("PLAN", plan=self.args.plan, phases=[p["name"] for p in phases], segments=len(self.plan["segments"]),
                     target=self.plan["target"]["cls"], runtime_plan=bool(self.plan.get("runtime_correction")))
            self.arm = Arm(self.plan["state"]["waist_deg"], self.plan["geometry"]["speed_deg_s"], self.arm_name)
            if not self.args.go:
                print("dry-run：预检通过（含运动学加载），未发送任何指令。加 --go 才执行。")
                return 0
            self.hand = Hand(self.args.log_dir, self.side)
            if not self.hand_precheck():
                return 2
            if not self.setup_resume(start_idx):
                return 2
            for ph in phases[start_idx:]:
                nm = ph["name"]
                self.log("PHASE", name=nm)
                if nm == "preshape":
                    ok = self.do_preshape(ph)
                elif nm in ("approach", "retreat"):
                    ok = self.do_segments(ph["segments"])
                elif nm == "insert":
                    ok = self.do_insert(ph)
                elif nm == "grasp":
                    ok = self.do_grasp(ph)
                elif nm == "lift_short":
                    ok = self.do_lift_short(ph)
                elif nm == "place":
                    ok = self.do_segments(ph["segments"], check_holding=True)
                elif nm == "release":
                    ok = self.do_release(ph)
                else:
                    ok = self.say(False, "未知相位 %s" % nm)
                if not ok:
                    return self.fail("相位 %s 失败" % nm)
                if self.args.stop_after == nm:
                    if self.pause(nm) != "continue":
                        return self.fail("检查点 %s 人工中止" % nm)
            if self.hand.active:
                self.hand.preshape(HAND_OPEN, what="回位，手回全开")
            self.hand.keepalive_stop()
            self.log("TASK-DONE", ok=True)
            print("\n任务完成。")
            return 0
        except KeyboardInterrupt:
            self.interrupted = True
            return self.fail("用户中断 (Ctrl+C)")
        except Exception as ex:
            import traceback
            traceback.print_exc()
            return self.fail("异常 %s: %s" % (type(ex).__name__, ex))
        finally:
            if self.hand:
                if self.holding and self.hand.keep_error is None:
                    self.wait_release_holding()
                else:
                    self.hand.close()

    def setup_resume(self, start_idx):
        names = [p["name"] for p in self.plan["phases"][start_idx:]]
        if not names:
            return self.say(False, "--from 之后没有相位")
        if names[0] in ("place", "release"):
            m = self.hand.measured6()
            if m is None:
                return self.say(False, "续跑投放但读不到手状态")
            self.contact_idx = [i for i in range(4) if float(m[i]) >= self.plan["hand"]["finger_q"] + HOLD_STALL_DEG]
            if len(self.contact_idx) < 2:
                return self.say(False, "续跑投放但瓶不在手里：被挡住的手指 %d 根 < 2（实测 %s）" % (len(self.contact_idx), r6(m)))
            self.holding = True
            self.hand.active = True
            self.hand.plan_grasp_r6 = self.grasp_r6()
            self.hand.keepalive_start(self.hand.grasp_q12())
            self.log("RESUME-HOLDING", contact_idx=self.contact_idx, measured=r6(m))
        return True

    def grasp_r6(self):
        h = self.plan["hand"]
        return [float(h["finger_q"])] * 4 + [float(h["thumb_press"]), float(h["thumb_rot"])]

    def fail(self, reason):
        self.log("FAIL", reason=reason, holding=self.holding, done_segs=list(self.done_segs))
        print("\n[任务中止] %s" % reason)
        if self.holding:
            print("  手里有瓶：臂停在当前位置（保持器继续推流），夹持指令持续重发。处置：人工托住瓶取下后 touch %s 再退出；"
                  "或人工把瓶取下后 LB+A。" % self.args.exit_file)
            self.hold_grip()
            return 3
        if self.args.auto_retreat and self.done_segs:
            print("  空手，按 --auto-retreat 沿来路退回（手型保持不变，不在瓶旁张手）…", flush=True)
            for nm in reversed(self.done_segs):
                seg = self.seg(nm)
                rev = {"name": nm + "(反向)", "q0_deg": seg["q1_deg"], "q1_deg": seg["q0_deg"], "dur_s": seg["dur_s"],
                       "runtime": bool(seg.get("runtime"))}
                ok, why, st = self.arm_move(rev)
                if not self.say(ok, why):
                    print("  回撤中断，臂停在当前位置（保持器继续推流）。", flush=True)
                    break
            else:
                if self.hand and self.hand.active:
                    self.hand.keepalive_stop()
                    self.hand.preshape(HAND_OPEN, what="已回到起点，手回全开")
                    self.hand.keepalive_start()
        else:
            print("  臂已停在当前位置（保持器继续推流）。空手：可 LB+A，或用 hold_cmd.py 逐段 --reverse 退回。")
        return 4 if self.interrupted else 3

    # ---- 空手手部实测（臂不动）----
    def hand_check(self, move=True):
        self.hand = Hand(self.args.log_dir, self.side)
        side_cn = "右手" if self.hand.side == "right" else "左手"
        other_cn = "左手" if self.hand.side == "right" else "右手"
        info = self.hand.detect_mirror()
        if info is None:
            return self.say(False, "读不到 rt/hands/state")
        self.log("HAND-STATUS", **info)
        print("  FSM=%d  左右读数最大差 %.2f° → %s" % (self.hand.fsm(), info["mirror_dev_deg"],
                                                  "按镜像处理（%s指令固定为启动读数）" % other_cn if self.hand.mirrored else "左右独立"))
        if not move:
            return 0
        if self.hand.fsm() != 2:
            return self.say(False, "FSM=%d≠2，不动手" % self.hand.fsm())
        start6 = info["right"] if self.hand.side == "right" else info["left"]
        ok, why = gate_preshape(self.hand.preshape(PINCH_READY), PINCH_READY)
        self.say(ok, why)
        raw, _ = self.hand.raw12()
        if raw is not None:
            follow = max(abs(float(a) - float(b)) for a, b in zip(raw[:6], raw[6:]))
            self.log("HAND-AFTER-MOVE", right=r6(raw[:6]), left=r6(raw[6:]), start6=start6,
                     note="%s读数%s" % (other_cn, "跟着%s变了（状态是镜像的）" % side_cn if follow < 0.5
                                        else "没有跟着%s变（左右独立）" % side_cn))
        if self.hand.mirrored and raw is not None and max(abs(float(a) - float(b)) for a, b in zip(raw[:6], raw[6:])) >= 0.5:
            self.hand.other_hold = None                    # 实测证明不是镜像：恢复直通
        self.hand.keepalive_start()
        time.sleep(3.0)
        self.hand.keepalive_stop()
        print("  指令流已停，观察 10 s %s是否保持 pinch_ready：" % side_cn, flush=True)
        for i in range(10):
            time.sleep(1.0)
            raw, _ = self.hand.raw12()
            if raw is not None:
                q6 = raw[:6] if self.hand.side == "right" else raw[6:]
                print("    t+%2ds %s %s" % (i + 1, side_cn, r6(q6)), flush=True)
        raw, _ = self.hand.raw12()
        q_side = None if raw is None else (raw[:6] if self.hand.side == "right" else raw[6:])
        held = q_side is not None and max(abs(float(a) - b) for a, b in zip(q_side, PINCH_READY)) <= 5.0
        self.log("HOLD-AFTER-STREAM-STOP", held=bool(held), side=self.hand.side,
                 q6=None if q_side is None else r6(q_side))
        return 0 if ok else 3


def main():
    ap = argparse.ArgumentParser(description="完整分拣任务执行器（内部自动过关卡，可设检查点暂停）")
    ap.add_argument("--arm", choices=("right", "left"), default="right",
                    help="控制哪条臂（必须与计划的 arm 字段一致；默认右臂）")
    ap.add_argument("--plan", default=None, help="plan_task.py 输出的 task_plan.json")
    ap.add_argument("--go", action="store_true", help="真正执行（默认 dry-run：只预检）")
    ap.add_argument("--stop-after", default=None, help="在该相位后暂停等续跑文件：preshape/approach/insert/lift_short/place（别名 pre/pick）")
    ap.add_argument("--from", dest="from_", default=None, help="从该相位开始（默认从头）")
    ap.add_argument("--auto-retreat", action="store_true", help="空手失败时沿来路自动退回（持瓶失败不自动退）")
    ap.add_argument("--hand-check", action="store_true", help="只做空手手部实测：右手 → pinch_ready，臂不动")
    ap.add_argument("--no-move", action="store_true", help="配合 --hand-check：只读状态，不动手")
    ap.add_argument("--log-dir", default=os.path.expanduser("~/atom_ctrl/logs"))
    ap.add_argument("--continue-file", default="/tmp/atom_task_continue")
    ap.add_argument("--abort-file", default="/tmp/atom_task_abort")
    ap.add_argument("--exit-file", default="/tmp/atom_task_exit")
    ap.add_argument("--pause-timeout-s", type=float, default=3600.0)
    ap.add_argument("--settle-s", type=float, default=0.4,
                    help="每段到位后等状态文件刷新为终态的秒数（默认 0.4，日志里记 ARM-SETTLE 实际等待）。"
                         "真机确认状态文件刷新足够快后可压到 0.15~0.3，每轮省 2~4 s")
    args = ap.parse_args()
    if args.stop_after:
        args.stop_after = STOP_ALIAS.get(args.stop_after, args.stop_after)
    if not args.plan and not args.hand_check:
        ap.error("需要 --plan 或 --hand-check")
    tr = TaskRun(args)
    try:
        if args.hand_check:
            return tr.hand_check(move=not args.no_move)
        return tr.run()
    finally:
        if tr.hand:
            tr.hand.close()


if __name__ == "__main__":
    sys.exit(main())
