# -*- coding: utf-8 -*-
"""Dexterous-hand control for Dobot ATOM-W (6-motor Linker-type hands), following the official conventions.

Official sources this tool is built on
  * ATOM SDK Application Development Guide V2.1: `rt/hands/cmd` is HandsCmd_{MotorCmd_ hands[12]}, radians; the
    low-level interface takes effect in the debugging state (fsm id 2).
  * ATOM-W User Guide V1.0 / Quick Start V1.0: enter debugging with the remote controller - LB+A (damping, the
    lower-body brakes engage), then LT+RT (debugging; the robot stays damped until commanded). LB+A or any
    E-stop button recovers at any time.
  * SDK example `API.cpp::setHandPosition`: mode 1, kp 50, kd 2, tau 0.
  * ROS2 example `atom_dexterous_hands_controller.cpp`: angle limits, 20 Hz stream, smooth-step easing, the
    thumb is delayed when grasping and leads when releasing.

What this tool will and will not do
  * The ONLY topic it ever publishes is `rt/hands/cmd`. No arm, leg, waist, head, FSM or switch command.
  * Without --apply it is a dry run: it reads state and prints the plan.
  * With --apply it refuses unless the robot is in the debugging state (FSM = 2).
  * Every motion starts from the measured hand angles (the manual warns that far targets cause over-speed /
    over-current) and is rate limited; the hand that is not selected is held at its measured angles.
  * Channel roles were checked on the live robot: [0..3] fingers, [4] thumb flex, [5] thumb rotation.
    Which half is the right hand, and which finger is which, must be confirmed once with `wiggle`.

Grasp profiles (2026-12-03, from the offline URDF study - see GRASP_PROFILES below)
  * "official": fingers close first, then the thumb rotates and presses. Offline geometry says the closing
    fingers shove a free-standing bottle away before the thumb arrives, so nothing ends up between them.
  * "pinch":    the thumb is swung in BEFORE the hand enters (pose --preset pinch_ready), the fingers close
    deep (GRASP["finger_q"]) and the thumb presses. Offline: on the measured bottle profile closing to 102
    left the lower fingers closing on air; 90 or deeper clamps, and the target costs nothing geometrically.

Usage (on PC2, clean environment):
  .venv/bin/python -m atom_skill.tools.hand_ctl status
  .venv/bin/python -m atom_skill.tools.hand_ctl wiggle --index 0            # dry run
  .venv/bin/python -m atom_skill.tools.hand_ctl wiggle --index 0 --apply    # FSM = 2 required
  .venv/bin/python -m atom_skill.tools.hand_ctl grasp --hand right --apply
  .venv/bin/python -m atom_skill.tools.hand_ctl grasp --hand right --profile pinch --apply --log ~/calib_runs/hand_ctl_logs
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .calibrate_a2 import ReadOnlyAtomDDS, fsm_label_ascii

HAND_CMD_TOPIC = "rt/hands/cmd"
DEBUG_FSM_ID = 2  # official state-machine table: 2 = debugging status
FINGER, THUMB_FLEX, THUMB_ROT = "finger", "thumb_flex", "thumb_rotation"
ROLES = (FINGER, FINGER, FINGER, FINGER, THUMB_FLEX, THUMB_ROT)
ROLE_CN = {FINGER: "手指", THUMB_FLEX: "拇指弯曲", THUMB_ROT: "拇指旋转"}
# Official limits (ROS2 example `atom_dexterous_hands_controller.cpp`), degrees
LIMITS_DEG = {FINGER: (19.0, 176.7), THUMB_FLEX: (-13.0, 53.6), THUMB_ROT: (90.0, 165.0)}
GAINS = {"sdk": dict(kp=50.0, kd=2.0, tau=0.0), "ros2": dict(kp=40.0, kd=0.5, tau=0.05)}
MODE_POSITION = 1
RATE_HZ = 50.0
# Presets (degrees, per hand: 4 fingers, thumb flex, thumb rotation)
PRESETS = {
    "open": [176.7] * 4 + [53.6, 165.0],
    "preshape": [140.0] * 4 + [53.6, 165.0],  # fingers ~20-25 deg curled, thumb up: clears a standing bottle
    # 捏握预置：四指同 preshape，拇指在手臂移动前就转到全对掌 90°（165°=上翘）。
    # 离线 3D（URDF+STL 手 + Ø65×115 竖直瓶，392 个位姿）：侧向叉入前拇指预转 150/135/110/100/90°
    #   → 瓶被夹住 15/23/55/62/88 个，单调递增；拇指上翘进入后再转（官方时序）只有 0~1 个。
    #   前向叉入（瓶从指尖方向进来）各种预置都是 0：Ø65 过不了四指尖。
    "pinch_ready": [140.0] * 4 + [53.6, 90.0],
    "fist": [19.0] * 4 + [-13.0, 90.0],  # official example pose: closes to the limits, only with an empty hand
}
# Bottle grasp (O65 x 160 mm) - starting values from the geometry study, to be tuned on the real robot
# finger_q 75（原 102）：真瓶不是等径圆柱——实测 Ø64 的上瓶身到 ~115 mm，下瓶身只有 Ø50~54，收肩到 Ø29 瓶盖，总高 ~165 mm。
#   离线（实测轮廓，392 位姿）：合到 102° 只夹住 44 个、下两指从细处合空；合到 ≤90° 夹住 106 个，90~70 结果相同。
#   DDS 角与真实弯曲的比例未实测：比例取 0.50 时 102° 一个都夹不住，75° 是 0.50/0.59/0.75 三种假设下都 ≥101 的档位，
#   且最大比例下折算 76°，不超过四指一关节结构上限 80%（O6 手册 §1.5）。
GRASP = dict(finger_q=75.0, thumb_rot=90.0, thumb_press=38.0)
RELEASE_FINGER_Q = 140.0

# 抓握序列。通道顺序 [小指, 无名, 中, 食, 拇指弯曲, 拇指旋转]，deg。
#   preshape              进入前手型（手臂移动前先摆好；grasp_sequence 不负责摆，只校验）
#   finger_steps          四指逐步合拢的目标。每步结束读回实测角，|实测-指令| > contact_threshold_deg 记为碰到
#   stop_on_contact       True: 某步之后已有 >= min_contact_fingers 根手指碰到，就不再继续合（保留当前夹持力）
#   thumb_rot/thumb_press 四指之后拇指旋转、下压的目标（已在该位置则跳过）
GRASP_PROFILES = {
    "official": dict(preshape=list(PRESETS["preshape"]), finger_steps=[GRASP["finger_q"]], stop_on_contact=False,
                     thumb_rot=GRASP["thumb_rot"], thumb_press=GRASP["thumb_press"], contact_threshold_deg=8.0,
                     thumb_threshold_deg=4.0,
                     note="官方时序：四指合拢 -> 拇指旋转对掌 -> 拇指下压（离线：拇指上翘进入时四指会把瓶推走，仅作对照）"),
    # 离线容差（映射 kf.59/kb.52，四种映射假设下都成立）：等径圆柱下瓶轴在掌平面前 25~55 mm、沿手指方向距腕 175~225 mm、
    # 腕轴离桌面 55~95 mm 时 88/392 个位姿夹住；四指只合到 112° 时只剩 9 个。
    # 实测真瓶轮廓（见 GRASP 上方注释）：瓶轴 X_w 185~235 / Y_w 25~55，腕高 55~105 mm，夹住 106 个；
    # 拇指下压 30° 与 38° 相当。进入/合拢过程瓶会被推 20~30 mm（朝腕一侧），臂不需要跟。
    "pinch": dict(preshape=list(PRESETS["pinch_ready"]), finger_steps=[GRASP["finger_q"]], stop_on_contact=False,
                  thumb_rot=GRASP["thumb_rot"], thumb_press=GRASP["thumb_press"], contact_threshold_deg=8.0,
                  thumb_threshold_deg=4.0,
                  note="拇指先全对掌(90°) -> 侧向叉入 -> 四指合拢到 %.0f° -> 拇指下压 %.0f°" % (GRASP["finger_q"], GRASP["thumb_press"])),
}
DEFAULT_GRASP_PROFILE = "official"


def clamp_role(idx: int, v: float) -> float:
    lo, hi = LIMITS_DEG[ROLES[idx]]
    return min(hi, max(lo, float(v)))


def hand_slices(layout: str, hand: str) -> Tuple[slice, slice]:
    """(selected hand, other hand) index ranges of hands[12]. Official DDS doc: right hand first."""
    first, second = slice(0, 6), slice(6, 12)
    if layout == "left-first":
        first, second = second, first
    return (first, second) if hand == "right" else (second, first)


def fresh_hands_q_deg(dds: ReadOnlyAtomDDS, timeout_s: float = 2.0) -> Tuple[Optional[np.ndarray], float]:
    """Newest `rt/hands/state` sample as 12 angles in degrees (or None) and its receive time."""
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        xs = [m for m in dds._r_ha.take(64) if m is not None]
        if xs:
            return np.array([math.degrees(float(h.q)) for h in xs[-1].hands]), time.time()
        time.sleep(0.02)
    return None, 0.0


def latest_hands_q_deg(dds: ReadOnlyAtomDDS) -> Optional[np.ndarray]:
    """Newest buffered `rt/hands/state` sample as 12 angles in degrees, or None. Never blocks."""
    xs = [m for m in dds._r_ha.take(64) if m is not None]
    if not xs:
        return None
    return np.array([math.degrees(float(h.q)) for h in xs[-1].hands])


def fmt6(v: Sequence[float]) -> str:
    return "[" + ", ".join(f"{x:6.1f}" for x in v) + "]"


def role_table() -> str:
    return "每只手 6 个通道（官方限值）：[0-3] 手指 19~176.7°（大=张开）  [4] 拇指弯曲 -13~53.6°  [5] 拇指旋转 90~165°"


def contact_rows(cmd6: Sequence[float], meas6: Sequence[float], threshold_deg: float) -> List[dict]:
    """Per-channel comparison of the command with the measured angle, one dict per channel.

    A channel that ended more than `threshold_deg` away from its command stopped early, i.e. it is pushing
    against something. The sign is ignored on purpose: every closing motion (fingers, thumb flex, thumb
    rotation) LOWERS the channel value, so a blocked channel reads HIGH and an earlier check of the form
    `target - measured > thr` could never fire. Free-space tracking error on this hand is ~0.1 deg
    (exec_side.log 2026-12-03), so 8 deg is a safe threshold.
    """
    rows = []
    for i in range(6):
        err = float(meas6[i]) - float(cmd6[i])
        rows.append({"ch": i, "role": ROLES[i], "cmd_deg": round(float(cmd6[i]), 1),
                     "measured_deg": round(float(meas6[i]), 1), "err_deg": round(err, 1),
                     "contact": bool(abs(err) > threshold_deg)})
    return rows


def print_contact_rows(rows: Sequence[dict], threshold_deg: float, title: str = "接触检查") -> None:
    print("%s（|实测-指令| > %.0f° 记为提前停住；状态里的力矩字段是脏数据，不能用）：" % (title, threshold_deg))
    for r in rows:
        print("  ch%d %-6s: 指令 %6.1f° 实测 %6.1f° 差 %+5.1f°  %s"
              % (r["ch"], ROLE_CN[r["role"]], r["cmd_deg"], r["measured_deg"], r["err_deg"],
                 "提前停住（碰到物体）" if r["contact"] else "到达目标（无接触）"))


def contact_report(sel: slice, target6: Sequence[float], dds: ReadOnlyAtomDDS, threshold_deg: float,
                   verbose: bool = True) -> List[dict]:
    """Compare `target6` with what the hand actually reached. Returns contact_rows(); [] if no state."""
    q, _ = fresh_hands_q_deg(dds)
    if q is None:
        return []
    rows = contact_rows(target6, q[sel], threshold_deg)
    if verbose:
        print_contact_rows(rows, threshold_deg)
    return rows


class HandCommander:
    """Publishes smooth, rate-limited position streams on rt/hands/cmd. Nothing else."""

    def __init__(self, dds: ReadOnlyAtomDDS, gains: dict, log_path: Optional[Path] = None, allow_fsm1: bool = False,
                 layout: str = "right-first") -> None:
        from cyclonedds.pub import DataWriter
        from cyclonedds.topic import Topic
        from dobot_atom.msg import dds_

        self.dds, self.g, self._dds_ = dds, gains, dds_
        self.allow_fsm1 = bool(allow_fsm1)
        self.layout = layout
        self._warned_fsm1 = False
        self._writer = DataWriter(dds._dp, Topic(dds._dp, HAND_CMD_TOPIC, dds_.HandsCmd_))
        self._log = open(log_path, "a", encoding="utf-8") if log_path else None
        self.published = 0
        self.last = None  # 最近一次 move 的指令/实测（dict），执行器可读
        self.last_release = None  # 最近一次 release_sequence 的 {"hand","stuck","ok","t"}

    def close(self) -> None:
        if self._log:
            self._log.close()

    def _require_debug_state(self) -> None:
        st = self.dds.snapshot()
        fsm = int(st.fsm_id)
        if fsm == DEBUG_FSM_ID:
            return
        if fsm == 1 and self.allow_fsm1:
            # 官方文档要求调试态；但实测（2026-12-03）队友的上肢指令在阻尼态已生效，头部可动。
            if not self._warned_fsm1:
                print("[警告] 阻尼态(FSM=1)下发生手部指令（官方文档建议 FSM=2；实测上肢指令在阻尼态已生效）。")
                self._warned_fsm1 = True
            return
        raise RuntimeError(f"状态机不是调试态（当前 {fsm_label_ascii(st.fsm_id)}），已停止下发。")

    def publish(self, q12_deg: np.ndarray) -> None:
        g = self.g
        msg = self._dds_.HandsCmd_(hands=[
            self._dds_.MotorCmd_(mode=MODE_POSITION, q=float(math.radians(float(v))), dq=0.0, tau=g["tau"], kp=g["kp"], kd=g["kd"])
            for v in q12_deg
        ])
        self._writer.write(msg)
        self.published += 1
        if self._log:
            self._log.write(json.dumps({"t": round(time.time(), 3), "cmd": [round(float(v), 2) for v in q12_deg]}) + "\n")

    def move(self, target12: np.ndarray, speed_deg_s: float, hold_s: float, what: str,
             contact_stop: Optional[dict] = None) -> bool:
        """Smooth-step interpolation from the measured pose to `target12`, then hold. Returns True if completed.

        contact_stop (optional, closing motions only):
            {"offset": sel.start, "channels": [0, 1, 2, 3], "threshold_deg": 8.0, "min_frames": 3, "squeeze_deg": None}
            While streaming, a listed channel is "in contact" when either
              lag   - its measured angle lags its command by more than threshold_deg for min_frames frames, or
              stall - its measured angle moved less than 0.5 deg over the last 10 frames while the command
                      moved at least 2 deg (same 3 frames) - needed if the position loop is stiff and a
                      blocked joint shows almost no position error.
            With squeeze_deg=None (default) this is detection only: the channel still goes to its target.
            With a number, a channel in contact is held at (measured - squeeze_deg) for the rest of the
            motion; every other channel finishes its original smooth-step trajectory (no step command).
            Details land in self.last["contact_stop"] (None if nothing was detected).
        """
        q_now, _ = fresh_hands_q_deg(self.dds)
        if q_now is None:
            raise RuntimeError("2 s 内没有收到 rt/hands/state，拒绝运动（无法从实测位置起步）。")
        start = q_now.copy()
        target12 = np.asarray(target12, float).copy()
        delta = target12 - start
        dur = max(0.4, float(np.max(np.abs(delta))) / speed_deg_s)
        n = max(2, int(round(dur * RATE_HZ)))
        print(f"[{what}] 起点 {fmt6(start)}\n[{what}] 终点 {fmt6(target12)}  最大变化 {np.max(np.abs(delta)):.1f}°  用时 {dur:.2f} s  保持 {hold_s:.2f} s")
        cs = None
        if contact_stop:
            off = int(contact_stop.get("offset", 0))
            chs = [int(c) for c in contact_stop.get("channels", [])]
            sq = contact_stop.get("squeeze_deg")
            cs = {"idx": [off + c for c in chs], "thr": float(contact_stop.get("threshold_deg", 8.0)),
                  "need": max(1, int(contact_stop.get("min_frames", 3))),
                  "squeeze": None if sq is None else float(sq), "cnt": [0] * len(chs), "scnt": [0] * len(chs),
                  "win": max(2, int(contact_stop.get("stall_frames", 10))), "hist": [[] for _ in chs],
                  "closing": [bool(target12[off + c] < start[off + c] - 1e-6) for c in chs]}
        stopped = None
        frozen = {}  # 触停通道 -> 保持角度（实测 - squeeze）；其余通道照原轨迹走完，不急停
        t0 = time.time()
        try:
            for k in range(n + 1):
                self._require_debug_state()
                a = k / n
                q_cmd = start + delta * (a * a * (3.0 - 2.0 * a))
                if cs is not None:
                    qm = latest_hands_q_deg(self.dds)
                    if qm is not None:
                        hit = []
                        for j, i in enumerate(cs["idx"]):
                            h = cs["hist"][j]
                            if i in frozen:
                                continue
                            # 闭合 = 角度减小，被挡住的通道实测值大于指令 -> 落后量 = 实测 - 指令
                            lag = (qm[i] - q_cmd[i]) if cs["closing"][j] else (q_cmd[i] - qm[i])
                            cs["cnt"][j] = cs["cnt"][j] + 1 if lag > cs["thr"] else 0
                            stalled = False
                            if len(h) > cs["win"]:
                                q_old, c_old = h[-1 - cs["win"]]
                                stalled = abs(qm[i] - q_old) < 0.5 and abs(q_cmd[i] - c_old) >= 2.0
                            cs["scnt"][j] = cs["scnt"][j] + 1 if stalled else 0
                            if cs["cnt"][j] >= cs["need"] or cs["scnt"][j] >= cs["need"]:
                                hit.append((i, "lag" if cs["cnt"][j] >= cs["need"] else "stall"))
                            h.append((float(qm[i]), float(q_cmd[i])))
                        if hit:
                            if stopped is None:
                                stopped = {"frame": k, "t": round(time.time() - t0, 2), "channels": [], "why": [],
                                           "cmd_deg": [], "measured_deg": [], "hold_deg": []}
                                print(f"[{what}] 触停：有通道碰到物体（实测落后指令 > {cs['thr']:.0f}° 或实测停住不走），"
                                      f"{'保持 实测-%.0f°' % cs['squeeze'] if cs['squeeze'] is not None else '仍走到目标（只检测）'}")
                            for i, why in hit:
                                stopped["channels"].append(i)
                                stopped["why"].append(why)
                                stopped["cmd_deg"].append(round(float(q_cmd[i]), 1))
                                stopped["measured_deg"].append(round(float(qm[i]), 1))
                                if cs["squeeze"] is not None:
                                    frozen[i] = clamp_role(i % 6, qm[i] - cs["squeeze"])
                                    stopped["hold_deg"].append(round(float(frozen[i]), 1))
                    for i, v in frozen.items():
                        q_cmd[i] = v
                self.publish(q_cmd)
                time.sleep(1.0 / RATE_HZ)
            for i, v in frozen.items():
                target12[i] = v
            for _ in range(max(1, int(round(hold_s * RATE_HZ)))):
                self._require_debug_state()
                self.publish(target12)
                time.sleep(1.0 / RATE_HZ)
        except KeyboardInterrupt:
            print(f"[{what}] 用户中断：已停止下发（手保持在当前角度）。")
            return False
        except RuntimeError as exc:
            print(f"[{what}] 中止：{exc}")
            return False
        q_end, _ = fresh_hands_q_deg(self.dds)
        self.last = {"what": what, "t": round(time.time(), 3), "dur_s": round(time.time() - t0, 2),
                     "target_deg": [round(float(v), 2) for v in target12],
                     "measured_deg": None if q_end is None else [round(float(v), 2) for v in q_end],
                     "contact_stop": stopped}
        if self._log:
            self._log.write(json.dumps(dict(self.last, event="move_done"), ensure_ascii=False) + "\n")
            self._log.flush()
        if q_end is not None:
            print(f"[{what}] 完成，用时 {time.time() - t0:.1f} s，实测 {fmt6(q_end)}")
        return True

    def measured6(self, hand: str = "right") -> Optional[np.ndarray]:
        q, _ = fresh_hands_q_deg(self.dds)
        if q is None:
            return None
        sel, _ = hand_slices(self.layout, hand)
        return q[sel].copy()

    def move6(self, hand: str, q6_deg: Sequence[float], speed_deg_s: float = 40.0, hold_s: float = 0.5,
              what: str = "hand", contact_stop: Optional[dict] = None) -> Optional[np.ndarray]:
        """Move one hand to q6 (deg, clamped by role); the other hand holds its measured angles.

        Returns the measured q6 after the move, or None if the move was refused / aborted.
        """
        q_now, _ = fresh_hands_q_deg(self.dds)
        if q_now is None:
            raise RuntimeError("读不到 rt/hands/state，拒绝运动")
        sel, _ = hand_slices(self.layout, hand)
        target = q_now.copy()
        target[sel] = [clamp_role(i, float(v)) for i, v in enumerate(q6_deg)]
        ok = self.move(target, speed_deg_s, hold_s, what, contact_stop=contact_stop)
        return self.measured6(hand) if ok else None

    def grasp_sequence(self, hand: str = "right", profile: Optional[object] = None, speed_deg_s: float = 40.0,
                       hold_s: float = 0.5) -> dict:
        """Run one GRASP_PROFILES entry on `hand`. Publishes on rt/hands/cmd only.

        The hand must already be in the profile's `preshape` (the executor sets it before the arm moves);
        a mismatch is reported but not corrected here. Returns
            {"ok", "profile", "hand", "steps": [{name, cmd6, measured6, rows, moved}],
             "finger_contact": [bool] * 4, "thumb_contact": bool, "trapped": bool}
        Commands accumulate: a step only changes the channels it moves (`moved`), every other channel keeps
        the previous command, so a finger squeeze survives the thumb steps.
        `trapped` is geometric evidence that something is between thumb and fingers (a channel ended short
        of its command). It is NOT a force measurement: check it before letting the arm lift.
        """
        name = profile if isinstance(profile, str) else (profile.get("name", DEFAULT_GRASP_PROFILE) if isinstance(profile, dict) else DEFAULT_GRASP_PROFILE)
        if name not in GRASP_PROFILES:
            raise ValueError("未知抓握 profile: %r（可选 %s）" % (name, tuple(GRASP_PROFILES)))
        prof = dict(GRASP_PROFILES[name])
        if isinstance(profile, dict):
            prof.update({k: v for k, v in profile.items() if k != "name"})
        thr = float(prof.get("contact_threshold_deg", 8.0))
        thr_t = float(prof.get("thumb_threshold_deg", 4.0))  # 拇指下压全程只有 15.6°，8° 阈值判不出被挡
        min_con = int(prof.get("min_contact_fingers", 2))
        do_stop = bool(prof.get("stop_on_contact", False))
        print("抓握序列（%s 手，profile=%s）：%s" % (hand, name, prof.get("note", "")))
        res = {"ok": True, "profile": name, "hand": hand, "steps": [], "finger_contact": [False] * 4,
               "thumb_contact": False, "trapped": False, "started": time.time()}

        s6 = self.measured6(hand)
        if s6 is None:
            print("[手] 读不到 rt/hands/state，拒绝抓握。")
            res["ok"] = False
            return res
        pre = prof.get("preshape")
        if pre:
            dev = float(np.max(np.abs(np.asarray(s6[:4]) - np.asarray(pre[:4]))))
            if dev > 15.0:
                print("[警告] 当前四指 %s 与 profile 预置 %s 相差 %.0f°：进入时的手型可能不对，夹持结果不可靠。"
                      % (fmt6(s6[:4]), fmt6(pre[:4]), dev))

        # 指令状态：每步只改本步要动的通道，其余通道保持上一步的指令值。不能每步用实测值重建指令：
        # 手指压住瓶子时实测停在 121°，若把它当成新指令，下一步（拇指动作）就会把手指目标从 102° 放回 121°，夹持力被放掉。
        cmd6 = [float(v) for v in s6]
        off = hand_slices(self.layout, hand)[0].start

        def run_step(tag: str, speed: float, moved, thr_ch: float) -> Optional[list]:
            """按当前 cmd6 发一次 move6（运动中检测 moved 通道是否碰到物体），做接触检查并记入 res["steps"]。
            被拒/中止时返回 None。提前停（profile 设了 squeeze_deg）时把 cmd6 同步成实际保持的角度。"""
            cstop = {"offset": off, "channels": list(moved), "threshold_deg": thr_ch, "min_frames": 3,
                     "squeeze_deg": prof.get("squeeze_deg")}
            meas = self.move6(hand, cmd6, speed, hold_s, tag, contact_stop=cstop)
            if meas is None:
                res["ok"] = False
                res["steps"].append({"name": tag, "cmd6": [round(v, 1) for v in cmd6], "measured6": None, "rows": []})
                return None
            hit = set()
            if self.last and self.last.get("contact_stop"):
                hit = {i - off for i in self.last["contact_stop"]["channels"]}
                for i in moved:
                    cmd6[i] = float(self.last["target_deg"][off + i])
            rows = contact_rows(cmd6, meas, thr)
            for r in rows:
                r["why"] = None
            if hit:
                st = self.last["contact_stop"]
                for i, why in zip(st["channels"], st["why"]):
                    rows[i - off]["why"] = why
            for i in moved:
                rows[i]["contact"] = bool(rows[i]["contact"] or abs(rows[i]["err_deg"]) > thr_ch or i in hit)
                rows[i]["hit_moving"] = i in hit
            res["steps"].append({"name": tag, "cmd6": [round(float(v), 1) for v in cmd6],
                                 "measured6": [round(float(v), 1) for v in meas], "rows": rows, "moved": list(moved)})
            print_contact_rows(rows, thr_ch, title="  [%s] 接触检查" % tag)
            return rows

        steps_q = [float(v) for v in prof["finger_steps"]]
        for k, qf in enumerate(steps_q, 1):
            cmd6[0:4] = [clamp_role(0, qf)] * 4
            tag = ("四指合拢 %d/%d" % (k, len(steps_q))) if len(steps_q) > 1 else "四指合拢"
            rows = run_step(tag, speed_deg_s, range(4), thr)
            if rows is None:
                break
            con = [rows[i]["contact"] for i in range(4)]
            res["finger_contact"] = [a or b for a, b in zip(res["finger_contact"], con)]
            if do_stop and k < len(steps_q) and sum(con) >= min_con:
                print("  已有 %d 根手指碰到物体，按 profile 不再继续合拢（保留当前夹持力）。" % sum(con))
                break

        # 拇指两步限速 30°/s：拇指弯曲最高约 38°/s，指令快了会因速度不够而误判接触。
        for tag, ch, key, spd in (("拇指旋转对掌", 5, "thumb_rot", min(speed_deg_s, 30.0)),
                                  ("拇指下压", 4, "thumb_press", min(speed_deg_s, 30.0))):
            s6 = self.measured6(hand)
            if s6 is None:
                res["ok"] = False
                break
            tgt = clamp_role(ch, float(prof[key]))
            if s6[ch] - tgt <= 1.0:  # 已在该位置或更靠里（预置时已转进来）
                cmd6[ch] = float(s6[ch])
                print("  [%s] 已在 %.1f°（目标 %.1f°），跳过" % (tag, s6[ch], tgt))
                continue
            cmd6[ch] = tgt
            rows = run_step(tag, spd, [ch], thr_t)
            if rows is None:
                break
            res["thumb_contact"] = res["thumb_contact"] or rows[ch]["contact"]

        res["trapped"] = bool(any(res["finger_contact"]) or res["thumb_contact"])
        if self._log:
            slim = {k: v for k, v in res.items() if k != "steps"}
            slim["steps"] = [{"name": s_["name"], "contact": [r["contact"] for r in s_["rows"]]} for s_ in res["steps"]]
            self._log.write(json.dumps(dict(slim, event="grasp_done"), ensure_ascii=False) + "\n")
            self._log.flush()
        print("抓握结果：四指接触 %s  拇指接触 %s  -> %s"
              % (res["finger_contact"], res["thumb_contact"],
                 "有通道提前停住，瓶/物被挡在手里（抬之前仍需目视确认）" if res["trapped"] else
                 "所有通道都到位，没有检测到夹持（不要抬）"))
        return res

    def release_sequence(self, hand: str = "right", speed_deg_s: float = 40.0, hold_s: float = 0.4) -> bool:
        """Fingers open first, then the thumb retracts (2026-12-04 现场调整)。

        原顺序是拇指先翻（官方时序），但拇指旋转 90°→165° 时会**扭一下瓶身**，挤压使
        电机跟不上指令，触发"通道 5 张不开"误报。改成先张四指（瓶身先松）、再收拇指，
        扭矩消失后再转拇指。

        Opening is checked as well: a channel that lags its command while opening is caught on something
        (bottle still hooked on a finger, thumb against a basket rim). Those channels land in
        self.last_release["stuck"] with a printed warning; the return value only says whether the
        moves were sent to the end, so read `stuck` before retreating."""
        s6 = self.measured6(hand)
        if s6 is None:
            raise RuntimeError("读不到 rt/hands/state，拒绝运动")
        off = hand_slices(self.layout, hand)[0].start
        a = s6.copy()
        a[0:4] = max(float(np.min(a[0:4])), RELEASE_FINGER_Q)     # 第一步：只张四指，拇指保持
        b = a.copy()
        b[4] = LIMITS_DEG[THUMB_FLEX][1]                          # 第二步：四指已松开，再收拇指
        b[5] = LIMITS_DEG[THUMB_ROT][1]
        stuck, ok = [], True
        # 拇指同样限速 30°/s：指令每帧跳得比 4° 阈值快的话，空手也会被误判成张不开
        for q6, tag, chs, thr, spd in ((a, "四指张开", [0, 1, 2, 3], 8.0, speed_deg_s),
                                       (b, "拇指松开", [4, 5], 4.0, min(speed_deg_s, 30.0))):
            meas = self.move6(hand, q6, spd, hold_s, tag,
                              contact_stop={"offset": off, "channels": chs, "threshold_deg": thr, "min_frames": 3,
                                            "squeeze_deg": None})
            if meas is None:
                ok = False
                break
            st = self.last.get("contact_stop") if self.last else None
            if st:
                stuck += [i - off for i in st["channels"]]
            for r in contact_rows(q6, meas, thr):          # 运动结束时仍没张到位的通道
                if r["ch"] in chs and r["contact"]:
                    stuck.append(r["ch"])
        stuck = sorted(set(stuck))
        self.last_release = {"hand": hand, "stuck": stuck, "ok": ok, "t": round(time.time(), 3)}
        if stuck:
            print("[警告] 释放时通道 %s 张不开（实测落后指令）：瓶/物可能还挂在手上，或手蹭到了篮沿等东西。先不要后退，目视确认。"
                  % stuck)
        if self._log:
            self._log.write(json.dumps(dict(self.last_release, event="release_done"), ensure_ascii=False) + "\n")
            self._log.flush()
        return ok


def cmd_status(args: argparse.Namespace) -> int:
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    try:
        time.sleep(0.6)
        st = dds.snapshot()
        q, ts = fresh_hands_q_deg(dds)
        print(f"状态机: {fsm_label_ascii(st.fsm_id)}  机器人: {st.robot_type!r}")
        print(role_table())
        if q is None:
            print("未收到 rt/hands/state（灵巧手未使能或未接入）。")
            return 2
        names = ("右手", "左手") if args.layout == "right-first" else ("左手", "右手")
        for h, sl in zip(names, (slice(0, 6), slice(6, 12))):
            print(f"{h} hands[{sl.start}..{sl.stop - 1}]: {fmt6(q[sl])}  (deg)")
        if int(st.fsm_id) != DEBUG_FSM_ID:
            print("提示：现在不是调试态，手部指令不会生效。按遥控器 LB+A（阻尼）再按 LT+RT（调试）后才有作用。")
        return 0
    finally:
        dds.close()


def _confirm(apply: bool, yes: bool, text: str) -> bool:
    if not apply:
        print("dry-run：只打印计划，不发送任何指令。确认无误后加 --apply 才会真正下发。")
        return False
    if yes:
        return True
    return input(f"{text}\n确认请输入 yes: ").strip().lower() == "yes"


def _open_commander(args, dds: ReadOnlyAtomDDS) -> HandCommander:
    log_path = Path(args.log).expanduser() / time.strftime("hand_%Y%m%d_%H%M%S.jsonl") if args.log else None
    if log_path:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        print("指令/实测记录：%s" % log_path)
    return HandCommander(dds, GAINS[args.gains], log_path, allow_fsm1=getattr(args, "allow_fsm1", False), layout=args.layout)


def cmd_pose(args: argparse.Namespace) -> int:
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    try:
        time.sleep(0.4)
        st = dds.snapshot()
        q, _ = fresh_hands_q_deg(dds)
        if q is None:
            print("未收到 rt/hands/state，拒绝运动。")
            return 2
        sel, other = hand_slices(args.layout, args.hand)
        q6 = np.array(PRESETS[args.preset], float) if args.preset else np.array([float(v) for v in args.q6.split(",")])
        if q6.size != 6:
            print("需要 6 个角度。")
            return 2
        q6 = np.array([clamp_role(i, v) for i, v in enumerate(q6)])
        target = q.copy()
        target[sel] = q6  # the other hand keeps its measured angles (a pure hold)
        print(f"目标手: {args.hand}（hands[{sel.start}..{sel.stop - 1}]）  另一只手保持实测角度不动")
        print("指令格式: mode=1, q=rad, dq=0, " + ", ".join(f"{k}={v}" for k, v in GAINS[args.gains].items()))
        if int(st.fsm_id) != DEBUG_FSM_ID:
            print(f"当前 {fsm_label_ascii(st.fsm_id)}：不是调试态（官方要求 FSM=2；阻尼态可加 --allow-fsm1）。")
        if not _confirm(args.apply, args.yes, "将向 rt/hands/cmd 下发上述手势。手周围请留空，遥控器拿在手上。"):
            return 0
        cmder = _open_commander(args, dds)
        try:
            ok = cmder.move(target, args.speed, args.hold, f"pose {args.preset or ''}".strip())
        finally:
            cmder.close()
        return 0 if ok else 1
    finally:
        dds.close()


def cmd_wiggle(args: argparse.Namespace) -> int:
    """Move ONE channel by a few degrees and back, to identify which hand / finger it drives."""
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    try:
        time.sleep(0.4)
        st = dds.snapshot()
        q, _ = fresh_hands_q_deg(dds)
        if q is None:
            print("未收到 rt/hands/state，拒绝运动。")
            return 2
        idx = args.index if args.index is not None else (0 if args.layout == "right-first" else 6) + args.chan
        if not 0 <= idx < 12:
            print("--index 必须是 0..11")
            return 2
        half, ch = divmod(idx, 6)
        hand_cn = ("右手", "左手")[half] if args.layout == "right-first" else ("左手", "右手")[half]
        target = q.copy()
        target[idx] = clamp_role(ch, q[idx] - args.amp)  # toward closing
        print(f"将只动 hands[{idx}]（按官方文档应为：{hand_cn} {ROLE_CN[ROLES[ch]]}，通道 {ch}）")
        print(f"  该通道 {q[idx]:.1f}° -> {target[idx]:.1f}° 再回到 {q[idx]:.1f}°，其余 11 个通道保持实测角度。")
        print("  请观察并记录：动的是哪只手、哪根手指、往哪个方向。")
        if int(st.fsm_id) != DEBUG_FSM_ID:
            print(f"当前 {fsm_label_ascii(st.fsm_id)}：不是调试态（官方要求 FSM=2；阻尼态可加 --allow-fsm1）。")
        if not _confirm(args.apply, args.yes, "将向 rt/hands/cmd 下发单通道点测。"):
            return 0
        cmder = _open_commander(args, dds)
        try:
            ok1 = cmder.move(target, min(args.speed, 30.0), 0.6, f"wiggle {idx}")
            ok2 = cmder.move(q, min(args.speed, 30.0), 0.2, f"wiggle {idx} back") if ok1 else False
        finally:
            cmder.close()
        return 0 if (ok1 and ok2) else 1
    finally:
        dds.close()


def cmd_grasp(args: argparse.Namespace) -> int:
    """Run a GRASP_PROFILES sequence (default: the official fingers-first timing)."""
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    try:
        time.sleep(0.4)
        st = dds.snapshot()
        q, _ = fresh_hands_q_deg(dds)
        if q is None:
            print("未收到 rt/hands/state，拒绝运动。")
            return 2
        sel, _ = hand_slices(args.layout, args.hand)
        prof = dict(GRASP_PROFILES[args.profile])
        over = {}
        for key, arg in (("finger_steps", args.finger_q), ("thumb_rot", args.thumb_rot), ("thumb_press", args.thumb_press)):
            if arg is not None:
                over[key] = [float(arg)] if key == "finger_steps" else float(arg)
        prof.update(over)
        if args.contact_threshold is not None:
            prof["contact_threshold_deg"] = float(args.contact_threshold)
        print("抓握序列（%s 手，hands[%d..%d]，profile=%s）：%s" % (args.hand, sel.start, sel.stop - 1, args.profile, prof["note"]))
        print("  预置手型（应已摆好）: 四指 -> %s, 拇指弯/旋 -> %.1f/%.1f" % (fmt6(prof["preshape"][:4]), prof["preshape"][4], prof["preshape"][5]))
        for k, qf in enumerate(prof["finger_steps"], 1):
            print("  四指合拢 %d/%d: -> %.1f°" % (k, len(prof["finger_steps"]), qf))
        print("  拇指旋转对掌: -> %.1f°   拇指下压: -> %.1f°" % (prof["thumb_rot"], prof["thumb_press"]))
        print("  当前实测: %s" % fmt6(q[sel]))
        print("  安全提醒：手周围留空、瓶子直立在手上/桌上；遥控器拿在手上，异常时按 LB+A。")
        if int(st.fsm_id) != DEBUG_FSM_ID:
            print(f"当前 {fsm_label_ascii(st.fsm_id)}：不是调试态（官方要求 FSM=2；阻尼态可加 --allow-fsm1）。")
        if not _confirm(args.apply, args.yes, "将向 rt/hands/cmd 下发抓握序列。"):
            return 0
        cmder = _open_commander(args, dds)
        try:
            res = cmder.grasp_sequence(args.hand, prof, speed_deg_s=args.speed, hold_s=args.hold)
        finally:
            cmder.close()
        return 0 if res["ok"] else 1
    finally:
        dds.close()


def cmd_release(args: argparse.Namespace) -> int:
    """Thumb opens first, then the fingers (official timing: thumb leads when releasing)."""
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    try:
        time.sleep(0.4)
        st = dds.snapshot()
        q, _ = fresh_hands_q_deg(dds)
        if q is None:
            print("未收到 rt/hands/state，拒绝运动。")
            return 2
        sel, _ = hand_slices(args.layout, args.hand)
        t6 = q[sel].copy()
        steps = []
        s = t6.copy()
        s[4] = LIMITS_DEG[THUMB_FLEX][1]
        s[5] = LIMITS_DEG[THUMB_ROT][1]
        steps.append(("拇指松开", s))
        s = s.copy()
        s[0:4] = max(s[0:4].min(), RELEASE_FINGER_Q)
        steps.append(("四指张开", s))
        print(f"释放序列（{args.hand}手）：")
        for name, s6 in steps:
            print(f"  {name}: -> {fmt6(s6)}")
        if int(st.fsm_id) != DEBUG_FSM_ID:
            print(f"当前 {fsm_label_ascii(st.fsm_id)}：不是调试态（官方要求 FSM=2；阻尼态可加 --allow-fsm1）。")
        if not _confirm(args.apply, args.yes, "将向 rt/hands/cmd 下发释放序列。"):
            return 0
        cmder = _open_commander(args, dds)
        try:
            ok = True
            for name, s6 in steps:
                target = q.copy()
                target[sel] = s6
                ok = cmder.move(target, args.speed, args.hold, name)
                if not ok:
                    break
        finally:
            cmder.close()
        return 0 if ok else 1
    finally:
        dds.close()


def cmd_watch(args: argparse.Namespace) -> int:
    """READ-ONLY: record rt/hands/state and report every channel that moves away from its baseline.

    Used to identify the finger order: the user pushes one finger at a time, the channel that changes is that
    finger. No DDS writer is created.
    """
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    log = None
    try:
        if args.log:
            p = Path(args.log).expanduser() / time.strftime("watch_%Y%m%d_%H%M%S.jsonl")
            p.parent.mkdir(parents=True, exist_ok=True)
            log = open(p, "w", encoding="utf-8")
            print(f"记录到 {p}")
        print(f"只读监听 {args.seconds:.0f} s：基准 = 前 1 s 的中位数；|变化| > {args.threshold}° 记为一次事件。")
        t0 = time.time()
        rows: List[Tuple[float, List[float]]] = []
        baseline = None
        active: Dict[int, dict] = {}
        events: List[Tuple[int, float, float, float]] = []
        n_samples = 0
        while time.time() - t0 < args.seconds:
            for m in dds._r_ha.take(128):
                if m is None:
                    continue
                t = time.time() - t0
                q = [math.degrees(float(h.q)) for h in m.hands]
                rows.append((t, q))
                n_samples += 1
                if log:
                    log.write(json.dumps({"t": round(t, 3), "q": [round(v, 3) for v in q]}) + "\n")
            if rows:
                if baseline is None and rows[-1][0] >= 1.0:
                    baseline = np.median(np.array([r[1] for r in rows]), axis=0)
                    print(f"基准角度 (deg): {fmt6(baseline[:6])} | {fmt6(baseline[6:])}   现在可以开始按手指了")
                    if log:
                        log.flush()
                elif baseline is not None:
                    t, q = rows[-1]
                    d = np.array(q) - baseline
                    for i in range(12):
                        if i not in active and abs(d[i]) > args.threshold:
                            active[i] = {"t": t, "max": 0.0}
                            print(f"[{t:6.1f}s] hands[{i}] 开始变化 {d[i]:+.1f}°", flush=True)
                        if i in active:
                            a = active[i]
                            if abs(d[i]) > abs(a["max"]):
                                a["max"] = float(d[i])
                            if abs(d[i]) < 0.5 * args.threshold and t - a["t"] > 0.3:
                                events.append((i, a["t"], t, a["max"]))
                                print(f"[{t:6.1f}s] hands[{i}] 结束：最大 {a['max']:+.1f}°，持续 {t - a['t']:.1f}s", flush=True)
                                del active[i]
            time.sleep(0.01)
        if log:
            log.flush()
        if not rows:
            print("没有收到 rt/hands/state。")
            return 2
        arr = np.array([r[1] for r in rows])
        print(f"\n结束：{n_samples} 个样本，{arr.shape[0] / max(1e-9, rows[-1][0]):.0f} Hz。各通道统计（deg）：")
        print("  下标  角色        基准     最小     最大   最大变化  事件数")
        for i in range(12):
            half = "右" if (i < 6) == (args.layout == "right-first") else "左"
            n_ev = sum(1 for e in events if e[0] == i)
            if baseline is not None:
                print(f"  {i:>3}   {half}手{ROLE_CN[ROLES[i % 6]]:4s} {baseline[i]:7.1f} {arr[:, i].min():8.1f} {arr[:, i].max():8.1f} "
                      f"{np.max(np.abs(arr[:, i] - baseline[i])):8.1f} {n_ev:5d}")
        if events:
            print("事件顺序（按开始时间）：")
            for i, ts, te, mx in events:
                half = "右" if (i < 6) == (args.layout == "right-first") else "左"
                print(f"  hands[{i}]（按文档为{half}手 {ROLE_CN[ROLES[i % 6]]}） {ts:6.1f}–{te:6.1f}s  最大 {mx:+.1f}°")
        else:
            print("没有任何通道超过阈值：手指可能被刚性保持，推不动；这种情况要等调试态用 wiggle 点测。")
        return 0
    finally:
        if log:
            log.close()
        dds.close()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--domain-id", type=int, default=0)
    p.add_argument("--dds-xml", default=None)
    p.add_argument("--idl-pkg", dest="idl_pkg", default=None)
    p.add_argument("--layout", choices=("right-first", "left-first"), default="right-first",
                   help="官方 DDS 接口文档：右手在前 [0..5]；用 wiggle 实测确认后如相反则改为 left-first")
    p.add_argument("--gains", choices=tuple(GAINS), default="sdk", help="sdk: kp50 kd2 tau0（官方 SDK）；ros2: kp40 kd0.5 tau0.05")
    p.add_argument("--speed", type=float, default=60.0, help="最大角速度 deg/s（官方速度指标约 75 deg/s）")
    p.add_argument("--hold", type=float, default=0.5, help="到位后继续保持指令的秒数")
    p.add_argument("--apply", action="store_true", help="真正下发（需要调试态 FSM=2，或加 --allow-fsm1）；默认 dry-run")
    p.add_argument("--allow-fsm1", action="store_true", help="阻尼态(FSM=1)也允许下发（实测上肢指令在阻尼态已生效）")
    p.add_argument("--yes", action="store_true", help="跳过交互确认")
    p.add_argument("--log", default=None, help="把下发序列和每步实测记录到该目录（JSONL）")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="只读：状态机与 12 个手的电机角度")
    pw_ = sub.add_parser("watch", help="只读：监听 rt/hands/state，报告哪些通道变了（用来确认指序）")
    pw_.add_argument("--seconds", type=float, default=120.0)
    pw_.add_argument("--threshold", type=float, default=2.0, help="相对基准的变化超过多少度记为事件")
    pw_.add_argument("--log", default=None, help="把原始角度记录到该目录（JSONL）")
    pp = sub.add_parser("pose", help="单只手到指定角度")
    pp.add_argument("--hand", choices=("right", "left"), default="right")
    g = pp.add_mutually_exclusive_group(required=True)
    g.add_argument("--preset", choices=tuple(PRESETS))
    g.add_argument("--q6", help="6 个角度（deg）：手指x4, 拇指弯曲, 拇指旋转")
    pw = sub.add_parser("wiggle", help="单通道点测（动几度再回来）")
    pw.add_argument("--index", type=int, default=None, help="hands[12] 的绝对下标 0..11")
    pw.add_argument("--chan", type=int, default=0, help="手内通道 0..5（配合 --layout 推断绝对下标）")
    pw.add_argument("--amp", type=float, default=10.0, help="变化的度数（朝闭合方向）")
    pg = sub.add_parser("grasp", help="抓握序列：按 profile（默认 official=四指先合拢，拇指再对掌下压）")
    pg.add_argument("--hand", choices=("right", "left"), default="right")
    pg.add_argument("--profile", choices=tuple(GRASP_PROFILES), default=DEFAULT_GRASP_PROFILE,
                    help="official: 四指先；pinch: 拇指先对掌（进入前用 pose --preset pinch_ready）")
    pg.add_argument("--finger-q", type=float, default=None, help="覆盖四指合拢目标（默认取 profile）")
    pg.add_argument("--thumb-rot", type=float, default=None, help="覆盖拇指旋转目标")
    pg.add_argument("--thumb-press", type=float, default=None, help="覆盖拇指下压目标")
    pg.add_argument("--contact-threshold", type=float, default=None, help="覆盖四指接触阈值（实测比指令差这么多度以上即认为碰到物体；默认取 profile）")
    pr = sub.add_parser("release", help="释放序列：拇指先松，四指再张开")
    pr.add_argument("--hand", choices=("right", "left"), default="right")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    fn = {"status": cmd_status, "watch": cmd_watch, "pose": cmd_pose, "wiggle": cmd_wiggle, "grasp": cmd_grasp,
          "release": cmd_release}[args.cmd]
    try:
        return fn(args)
    except KeyboardInterrupt:
        print("中断。")
        return 130


if __name__ == "__main__":
    sys.exit(main())
