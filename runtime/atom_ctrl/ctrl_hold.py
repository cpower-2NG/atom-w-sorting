#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上肢 17 轴持续推流保持器（由开发机远程发起控制时使用）

设计依据
  - SOP：docs/operation_and_safety_sop.md §3.2（仅上肢 17 轴上使能）/ §3.4（进调试态）
  - 官方增益：~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json（数组下标 12..28）
  - 官方推流格式（API.cpp move*）：q_ref / dq_ref=0 / tau_forward=0 / kp / kd，100 Hz
  - 与上次真机实际运行的 exec_to_side.py / arm_park.py / lift_now.py 同一 MotorCmd 格式

单位约定（官方 sdk/example/API.md §角度与单位、common/motor_command.h）
  - 总线 rt/upper/cmd 与 rt/upper/state：q 弧度 rad，dq rad/s，tau N·m，kp N·m/rad，kd N·m/(rad/s)
  - jointLimit.json：弧度；atomW_controlParams.json：kp/kd 同上
  - 本程序内部参考 last_q/q_lock 一律弧度（取自实测 m.q），下发的 q 即该值，不做任何单位换算
  - 命令行 --head-*-deg 与运行中指令文件（/tmp/atom_ctrl_hold.cmd）里的角度一律是度，进入后 ×π/180
  - 运行中指令文件里的时长单位秒、速度上限 °/s（MOVE_*_DEG_S）

关键时序（消除"切到调试态却无人推流"的空窗）
  前置：FSM=1 阻尼、上肢 17 轴已使能、升降 0/3 抱闸锁死、零报错
    1) 本进程先开始 100 Hz 推流，目标 = 实时实测
       （目标恒等于实测 → 位置误差恒为 0 → 不产生位置力矩，等价于阻尼，不可能引起运动）
    2) 现场用 F710 手柄 LT+RT 把 FSM 切 1→2
    3) 本进程在看到 FSM==2 的第一帧锁定 q_lock = 当时实测，此后固定目标持续推流
       （可选 --head-pitch-deg / --head-yaw-deg：锁定后按官方 moveHead 方式线性过渡头部，双臂不动）
  全程不写 rt/lower/cmd，不给升降 3 轴使能。

⚠ 本工具不切换状态机（2026-12-03 用户规定）
  - 不发送任何 SetFsmId；进出调试态一律由现场手柄完成（LT+RT 进，LB+A 出）。
  - 只读 RPC 仅 GetFsmId。
  - 2026-12-03 19:54 实测：RPC `robot_ctl.py fsm 2 --confirm`（SetFsmId）会让 PC1 把升降 3 轴置为
    servo_state=3（机械抱闸松开，由 PC1 托举），与"下肢保持抱闸"冲突。
  - HOLD 阶段若检测到升降抱闸松开（servo_state=3，检测延迟 ≤ ~0.25s）或下沉超限：
    只告警（日志 + 状态文件 + 每 5s 重复），继续推流保持上肢，由现场按 LB+A 处理。
  FSM 离开 2（如手柄 LB+A 回阻尼）→ 本进程自动停止推流并退出。

子命令
  preflight   只读预检（不创建 writer），全部通过才允许 run
  start       后台常驻启动 run（独立会话，不依赖 SSH 连接），日志写 ~/atom_ctrl/logs/
  run         前台执行（预检 → 推流）
  status      查看保持进程与当前机器人状态（只读）
  exit        --confirm：不切状态机。提示现场按 LB+A；等保持器自行停推退出后清理并打印状态
  stop        只停推流进程；FSM=2 时必须加 --arms-go-limp（停推后上肢失去保持）
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time

import numpy as np

# -I（隔离模式）不把脚本目录放进 sys.path；load_limits 要导入同目录的 sdk_limits，先把它加回去。
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

CONTROL_DT = 0.01                      # 官方 control_dt = 0.01 s（API.cpp）
N_ARM = 17
RPC_IP = "192.168.8.234"
RPC_PORT = 51234
PARAMS = os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json")
LIMITS = os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json")
PID_FILE = "/tmp/atom_arm_hold.pid"    # 与 exec_to_side.py / arm_park.py / lift_now.py 共用
STATE_FILE = "/tmp/atom_ctrl_hold.json"
CMD_TOPIC = "rt/upper/cmd"
# 自测模式：指令发到无人订阅的话题、独立 PID/状态文件，完全不碰机器人
CMD_TOPIC_TEST = "rt/upper/cmd_selftest"
PID_FILE_TEST = "/tmp/atom_ctrl_hold_selftest.pid"
STATE_FILE_TEST = "/tmp/atom_ctrl_hold_selftest.json"
# 运行中动作指令（一次性 JSON 文件；客户端原子写入 tmp→rename，保持器 rename 走后读，见 validate_move）
CMD_FILE = "/tmp/atom_ctrl_hold.cmd"
CMD_FILE_TEST = "/tmp/atom_ctrl_hold_selftest.cmd"
LOG_DIR = os.path.expanduser("~/atom_ctrl/logs")
# ---- 运行中动作段的安全约束（与 plan_task 的 --speed / --transit-speed 配套） ----
MOVE_GROUPS = {"head": (15, 17), "left_arm": (1, 8), "right_arm": (8, 15)}   # 腰不开放
MOVE_MAX_STEP_DEG = 100.0       # 单条指令单关节最大行程
# 档位上限默认 = 12-04 真机验证值；真机分级试验时可用环境变量临时抬高（重启保持器生效），默认不变。
# 抬高前先看 bench/speed_sweep.py：全段动力学 <0.1g，真正的限制是贴瓶/贴桌段的跟踪误差
# （Y_w 闸门 ±5 mm）与 j2 过载，不是惯性。
#   ATOM_PEAK_FINE / ATOM_PEAK_TRANSIT / ATOM_PEAK_CARRY / ATOM_PEAK_ABS
MOVE_PEAK_DEG_S = float(os.environ.get("ATOM_PEAK_FINE", "8.0"))              # 精动作（贴桌/侧入/持瓶）
MOVE_PEAK_TRANSIT_DEG_S = float(os.environ.get("ATOM_PEAK_TRANSIT", "16.0"))  # 空手、高位、远离桌面
MOVE_PEAK_CARRY_DEG_S = float(os.environ.get("ATOM_PEAK_CARRY", "12.0"))      # 持瓶高位搬运 rise->over
MOVE_PEAK_ABS_DEG_S = float(os.environ.get("ATOM_PEAK_ABS", "20.0"))          # 任何档位硬上限
MOVE_TRANSIT_GROUPS = ("left_arm", "right_arm")   # transit 只放开双臂；头部/升降不走这条
MOVE_HEAD_LIN_DEG_S = 10.0      # 仅头部允许线性插值（官方 moveHead ≈ 25°/3s ≈ 8.3°/s）
MOVE_TRACK_ABORT_DEG = 8.0      # 运动轴跟踪误差 > 此值 → 中止并原地保持
MOVE_STILL_ABORT_DEG = 3.0      # 非运动轴漂移 > 此值 → 中止并原地保持
MOVE_SETTLE_DEG = 8.0           # 接受指令前，实测与当前参考的最大允许偏差（含重力稳态下垂）。
#   2026-12-04 用户批准 5.0→8.0：伸展持瓶位实测下垂 5.13°，5° 会拒绝下放；8° 与保持器跟踪中止线同级
MOVE_EXPECT_TOL_DEG = 5.0       # 臂运动：实测起点与规划假定起点允许偏差（含重力稳态下垂）
MOVE_DROP_ABORT_MM = 5.0        # 动作段期间升降下沉 > 此值 → 中止（升降被固件上使能、PC1 托举的工况下）
D2R = math.pi / 180.0
STALE_S = 1.0                          # rt/upper/state 超过 1 s 无新样本 = 状态中断
MON_S = 0.5                            # 监控周期
LOG_S = 5.0                            # 保持日志周期
HEAD_PITCH_MAX_RAD = 0.61              # 官方软上限 +34.95°（SDK 开发指南 p.11）
R2D = 180.0 / math.pi

GROUPS = (("waist", 0, 1), ("left_arm", 1, 8), ("right_arm", 8, 15), ("head", 15, 17))


def log(msg: str):
    print("%s %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


# ----------------------------------------------------------------------------- DDS / RPC
def setup_dds_env() -> str:
    sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
    prefix = ".".join(RPC_IP.split(".")[:3]) + "."
    iface = "enp111s0"
    try:
        out = subprocess.check_output(["ip", "-o", "-4", "addr", "show"], text=True, timeout=2.0)
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[3].startswith(prefix):
                iface = parts[1]
                break
    except Exception:
        pass
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain Id="0"><General><Interfaces>'
        f'<NetworkInterface name="{iface}" priority="default" multicast="true"/>'
        '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
        '<MaxMessageSize>65500B</MaxMessageSize>'
        '<DontRoute>true</DontRoute></General>'
        '<Discovery><EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints></Discovery>'
        '</Domain></CycloneDDS>')
    return iface


def rpc(method: str, params=None, timeout: float = 2.0):
    s = socket.create_connection((RPC_IP, RPC_PORT), timeout=timeout)
    try:
        payload = json.dumps({"jsonrpc": "2.0", "method": method, "params": params or {}, "id": 1}) + "\n"
        s.sendall(payload.encode("utf-8"))
        data = s.recv(4096).decode("utf-8", errors="replace").strip()
        return json.loads(data) if data else {"raw": data}
    finally:
        s.close()


def rpc_fsm():
    try:
        res = rpc("GetFsmId", {})
        if isinstance(res, dict) and "result" in res:
            return int(res["result"])
    except Exception:
        pass
    return None


def axis_bad(a) -> bool:
    return bool(int(a.error_code) or int(a.pos_err_code) or int(a.vel_err_code) or int(a.torque_err_code))


class Robot(object):
    """只读订阅 rt/upper/state、rt/lower/state、rt/main/nodes/state、rt/power/state。"""

    def __init__(self):
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.topic import Topic
        from cyclonedds.sub import DataReader
        from dobot_atom.msg import dds_
        self.dds_ = dds_
        self.dp = DomainParticipant(0)
        self.r_up = DataReader(self.dp, Topic(self.dp, "rt/upper/state", dds_.UpperState_))
        self.r_lo = DataReader(self.dp, Topic(self.dp, "rt/lower/state", dds_.LowerState_))
        self.r_nd = DataReader(self.dp, Topic(self.dp, "rt/main/nodes/state", dds_.MainNodesState_))
        self.r_pw = DataReader(self.dp, Topic(self.dp, "rt/power/state", dds_.PowerState_))
        self.upper_ts = 0.0
        self.upper_n = 0
        self.nd_last = None
        self.nd_ts = 0.0

    @staticmethod
    def _valid(s) -> bool:
        # cyclonedds 0.10.x：take() 对写者退出等产生的无效样本返回 InvalidSample 对象（不是 None）
        return s is not None and type(s).__name__ != "InvalidSample"

    @classmethod
    def _latest(cls, r, n=256):
        xs = [s for s in r.take(n) if cls._valid(s)]
        return xs[-1] if xs else None, len(xs)

    def upper(self):
        u, n = self._latest(self.r_up)
        if n:
            self.upper_ts = time.time()
            self.upper_n += n
        return u

    def nodes_latest(self):
        """rt/main/nodes/state（5Hz）最新一帧：有新样本就更新缓存，没新的就返回缓存。"""
        nd, n = self._latest(self.r_nd, 32)
        if nd is not None:
            self.nd_last = nd
            self.nd_ts = time.time()
        return self.nd_last

    def nodes(self):
        return self.nodes_latest()

    def power(self):
        return self._latest(self.r_pw, 32)[0]

    def lower(self):
        return self._latest(self.r_lo, 64)[0]

    @staticmethod
    def q17(u) -> np.ndarray:
        return np.array([float(m.q) for m in u.motor_state[:N_ARM]])

    @staticmethod
    def dq17(u) -> np.ndarray:
        return np.array([float(m.dq) for m in u.motor_state[:N_ARM]])

    @staticmethod
    def axes(nd):
        """返回 [(group, idx, axis_state)]，共 20 个实体关节。升降取 left_leg[0..2]。"""
        out = []
        out += [("lift", i, a) for i, a in enumerate(nd.left_leg[:3])]
        out += [("waist", 0, nd.waist)]
        out += [("left_arm", i, a) for i, a in enumerate(nd.left_arm)]
        out += [("right_arm", i, a) for i, a in enumerate(nd.right_arm)]
        out += [("head", i, a) for i, a in enumerate(nd.head)]
        return out

    @staticmethod
    def hips_mm(lo) -> float:
        q0, q1 = float(lo.motor_state[0].q), float(lo.motor_state[1].q)
        return (0.300 * math.cos(q0) + 0.400 * math.cos(q0 + q1)) * 1000.0

    def survey_upper_cmd(self, wait_s: float = 3.0):
        """只读：rt/upper/cmd 现有发布者数量与 wait_s 内的样本数。
        PC1 自身常驻 1 个 writer，只锁存 1 条默认阻尼指令（kp=0, kd=5, mode=1）。"""
        from cyclonedds.topic import Topic
        from cyclonedds.sub import DataReader
        from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
        pub_r = BuiltinDataReader(self.dp, BuiltinTopicDcpsPublication)
        cmd_r = DataReader(self.dp, Topic(self.dp, "rt/upper/cmd", self.dds_.UpperCmd_))
        time.sleep(wait_s)
        n_w = sum(1 for p in pub_r.take(256) if Robot._valid(p) and getattr(p, "topic_name", None) == "rt/upper/cmd")
        n_s = len([s for s in cmd_r.take(4096) if Robot._valid(s)])
        return n_w, n_s

    def snapshot(self):
        """只读快照（dict），供预检与 status 使用。"""
        time.sleep(0.6)
        u, nd, pw, lo = self.upper(), self.nodes(), self.power(), self.lower()
        s = {"fsm_rpc": rpc_fsm(), "t": time.time()}
        if u is not None:
            s["fsm_dds"] = int(u.fsm_id)
            s["is_upper_control"] = bool(u.is_upper_control)
            s["q"] = self.q17(u)
            s["dq"] = self.dq17(u)
        if nd is not None:
            s["axes"] = self.axes(nd)
        if pw is not None:
            s["strong_V"] = float(pw.strong_power_voltage) / 100.0
            s["weak_V"] = float(pw.weak_power_voltage) / 100.0
            s["pwr_err"] = int(pw.error_codes)
        if lo is not None:
            s["hips_mm"] = self.hips_mm(lo)
            s["hips_deg"] = [math.degrees(float(lo.motor_state[i].q)) for i in range(3)]
        return s


# ----------------------------------------------------------------------------- 增益 / 限位
def load_kp_kd():
    raw = json.load(open(PARAMS))
    kp = np.zeros(N_ARM)
    kd = np.zeros(N_ARM)
    for j in range(N_ARM):
        it = raw[j + 12]                      # 官方 C++：controlParams[j + kLegDofs]
        kp[j] = float(it["kp"])
        kd[j] = float(it["kd"])
    if not (np.all(np.isfinite(kp)) and np.all(np.isfinite(kd)) and np.all(kp > 0) and np.all(kd > 0)):
        raise RuntimeError("官方增益文件含非法值：%s" % PARAMS)
    return kp, kd


def load_limits():
    """官方 jointLimit.json（rad），头部 pitch 上限取 SOP 的 +0.61 rad（更严）。

    文件读取路径/左右臂下标统一在 sdk_limits.py（与 task_run/规划器共用），这里只做 17 轴展开。"""
    import sdk_limits as SL
    try:
        raw = SL.load_raw(LIMITS)
    except FileNotFoundError:
        raw = SL.load_raw()
    lim = [(float(raw[12 + j]["min_angle"]), float(raw[12 + j]["max_angle"])) for j in range(N_ARM)]
    lim[16] = (max(lim[16][0], -0.871), min(lim[16][1], HEAD_PITCH_MAX_RAD))
    return lim


def fmt_q(q, lo=0, hi=N_ARM):
    return "[" + ", ".join("%.2f" % (float(v) * R2D) for v in q[lo:hi]) + "]"


# ----------------------------------------------------------------------------- 运行中动作段
def validate_move(cmd, q_ref, q_meas, lim, phase, busy, head_busy):
    """纯函数（无 IO）：校验一条运行中 move 指令。返回 (plan 或 None, 拒绝原因 或 None)。

    指令格式：{"id": 12, "cmd": "move", "axes": {"head": [yaw, pitch], "right_arm": [7]},（deg）
               "expect_now_deg": {"right_arm": [7]},  臂运动必填：规划假定的起点
               "dur_s": 4.0（可省，自动按峰值速度上限取最短时长的 1 倍）, "profile": "smooth"|"linear"}
    全部通过才返回 plan（q_to/mask/dur/dmax/profile）；任何一项不过都返回拒绝原因，调用方不改参考。
    """
    if not isinstance(cmd, dict) or cmd.get("cmd") != "move":
        return None, "未知指令"
    if phase != "HOLD":
        return None, "当前阶段 %s，非 HOLD" % phase
    if busy:
        return None, "上一条动作段未结束（先 stop 或等它完成）"
    if head_busy:
        return None, "启动期头部过渡仍在进行"
    axes = cmd.get("axes")
    if not isinstance(axes, dict) or not axes:
        return None, "axes 缺失"
    unknown = [k for k in axes if k not in MOVE_GROUPS]
    if unknown:
        return None, "不允许的轴组 %s（允许：%s；腰不开放）" % (unknown, sorted(MOVE_GROUPS))
    q_to = np.array(q_ref, dtype=float).copy()
    mask = np.zeros(N_ARM, dtype=bool)
    for name, vals in axes.items():
        a, b = MOVE_GROUPS[name]
        try:
            arr = np.array([float(v) for v in vals], dtype=float)
        except Exception:
            return None, "%s 目标不是数值列表" % name
        if arr.shape != (b - a,) or not np.all(np.isfinite(arr)):
            return None, "%s 目标数量/数值非法（需 %d 个有限值）" % (name, b - a)
        if name != "head" and float(np.max(np.abs(arr))) < 5.0:
            # 单位防线：总线/内部参考是弧度（官方 API.md“角度与单位”、motor_command.h），指令文件是度。
            # 臂的目标若全部 |v|<5，只可能是把弧度值当度传进来了。
            return None, "%s 目标全部 |v|<5，像是弧度值——指令文件的角度单位是度（deg）" % name
        for k, j in enumerate(range(a, b)):
            t = arr[k] * D2R
            lo, hi = lim[j]
            m = float(q_meas[j])
            # 软限位：SDK 标称范围留 0.5° 余量。若实测已在标称范围外（实机软限位与该文件不一致，
            # 见预检 [WARN]），只允许往范围内走，不允许更往外。
            lo_eff = (lo if m < lo else lo + 0.5 * D2R)
            hi_eff = (hi if m > hi else hi - 0.5 * D2R)
            if not (lo_eff <= t <= hi_eff):
                return None, "%s[%d] 目标 %.2f° 超出允许范围 [%.2f°, %.2f°]" % (
                    name, k, arr[k], lo_eff * R2D, hi_eff * R2D)
            mask[j] = True
            q_to[j] = t
    d = q_to - np.asarray(q_ref, dtype=float)
    dmax = float(np.max(np.abs(d[mask])))
    if dmax < 0.05 * D2R:
        return None, "目标与当前参考相同"
    if dmax > MOVE_MAX_STEP_DEG * D2R:
        return None, "单关节行程 %.1f° 超过上限 %.0f°" % (dmax * R2D, MOVE_MAX_STEP_DEG)
    settle = float(np.max(np.abs(np.asarray(q_meas, dtype=float) - np.asarray(q_ref, dtype=float))))
    if settle > MOVE_SETTLE_DEG * D2R:
        return None, "当前实测与参考偏差 %.2f° > %.1f°（未处于稳定保持，有人在碰机器人？）" % (
            settle * R2D, MOVE_SETTLE_DEG)
    arm_moving = [n for n in ("left_arm", "right_arm") if n in axes]
    exp = cmd.get("expect_now_deg")
    if arm_moving:
        if not isinstance(exp, dict):
            return None, "臂运动必须提供 expect_now_deg（规划假定的起点）"
        for n in arm_moving:
            a, b = MOVE_GROUPS[n]
            try:
                e = np.array([float(v) for v in exp[n]], dtype=float)
            except Exception:
                return None, "expect_now_deg.%s 缺失或非法" % n
            if e.shape != (b - a,):
                return None, "expect_now_deg.%s 数量不对（需 %d 个）" % (n, b - a)
            dev = float(np.max(np.abs(e * D2R - np.asarray(q_meas[a:b], dtype=float))))
            if dev > MOVE_EXPECT_TOL_DEG * D2R:
                return None, "%s 实测与规划起点偏差 %.2f° > %.1f°（场景/姿态与规划时不一致）" % (
                    n, dev * R2D, MOVE_EXPECT_TOL_DEG)
    prof = cmd.get("profile", "smooth")
    if prof not in ("smooth", "linear"):
        return None, "未知 profile %s" % prof
    if prof == "linear" and set(axes) != {"head"}:
        return None, "线性插值仅允许头部"
    # 速度档位：默认 fine（MOVE_PEAK_DEG_S）。transit 只给"空手高位过渡段"用，只放开双臂。
    # 未知档位一律拒绝（fail-closed），避免拼错字段名却悄悄按快档执行。
    mclass = cmd.get("motion_class", "fine")
    if mclass not in ("fine", "transit", "carry"):
        return None, "未知 motion_class %r（只允许 'fine' / 'transit' / 'carry'）" % (mclass,)
    if mclass in ("transit", "carry"):
        if prof != "smooth":
            return None, "%s 档只允许 smooth 插值" % mclass
        bad = [n for n in axes if n not in MOVE_TRANSIT_GROUPS]
        if bad:
            return None, "%s 档不允许的轴组 %s（只允许 %s）" % (mclass, bad, list(MOVE_TRANSIT_GROUPS))
        v_cap = MOVE_PEAK_TRANSIT_DEG_S if mclass == "transit" else MOVE_PEAK_CARRY_DEG_S
    else:
        v_cap = MOVE_PEAK_DEG_S if prof == "smooth" else MOVE_HEAD_LIN_DEG_S
    # 硬上限：防止以后有人把档位常量改到超出机构/控制稳定性的范围（常量改错时 fail-closed）
    if v_cap > MOVE_PEAK_ABS_DEG_S:
        return None, "速度档位上限 %.1f°/s 超过硬上限 %.1f°/s（常量配置错误）" % (v_cap, MOVE_PEAK_ABS_DEG_S)
    dur = cmd.get("dur_s", None)
    if dur is None:
        dur = 1.5 * dmax / (v_cap * D2R) if prof == "smooth" else max(1.0, dmax / (8.0 * D2R))
    try:
        dur = float(dur)
    except Exception:
        return None, "dur_s 非法"
    if not (np.isfinite(dur) and 0.3 <= dur <= 120.0):
        return None, "dur_s=%.2f 超出 [0.3, 120]" % dur
    v_peak = (1.5 * dmax / dur) if prof == "smooth" else (dmax / dur)
    if v_peak > v_cap * D2R * 1.0001:
        return None, "峰值角速度 %.2f°/s 超过上限 %.1f°/s（dur_s=%.1f 太短%s）" % (
            v_peak * R2D, v_cap, dur, "，motion_class=%s" % mclass if mclass != "fine" else "")
    return {"q_to": q_to, "mask": mask, "dur": dur, "dmax": dmax, "profile": prof,
            "groups": sorted(axes), "motion_class": mclass, "v_peak_deg_s": v_peak * R2D}, None


def take_cmd_file(path):
    """取走一次性指令文件：先原子 rename 到本进程专属名再读（不会与客户端的 tmp→rename 竞争而丢指令）。"""
    tmp = "%s.taken.%d" % (path, os.getpid())
    try:
        os.rename(path, tmp)
    except FileNotFoundError:
        return None
    except OSError:
        return None
    try:
        raw = open(tmp).read()
    except Exception:
        raw = ""
    finally:
        try:
            os.remove(tmp)
        except OSError:
            pass
    try:
        c = json.loads(raw)
        return c if isinstance(c, dict) else {"cmd": "<非对象 JSON>"}
    except Exception:
        return {"cmd": "<JSON 解析失败>", "raw": raw[:200]}


def smooth_profile(r, prof):
    r = min(1.0, max(0.0, r))
    return r if prof == "linear" else r * r * (3.0 - 2.0 * r)


# ----------------------------------------------------------------------------- 进程管理
def read_pid(path=PID_FILE):
    try:
        return int(open(path).read().strip())
    except Exception:
        return None


def pid_alive(pid) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def read_state_file(path=STATE_FILE):
    try:
        return json.load(open(path))
    except Exception:
        return None


def save_state(d: dict, path=STATE_FILE):
    try:
        json.dump(d, open(path, "w"), indent=1, default=float)
    except Exception:
        pass


# ----------------------------------------------------------------------------- 预检
def preflight(rb: Robot, need_upper_enabled: bool = True, check_instance: bool = True,
              allow_head_pos_flag: bool = False, allow_fsm2: bool = False,
              waive_robot_state: bool = False, accept_lift_servo: bool = False,
              takeover: bool = False) -> tuple:
    """只读预检。返回 (ok, problems, snapshot)。不创建任何 writer。

    allow_fsm2          FSM 允许为 1 或 2（重连接流用：调试态中保持器掉线后立即重新接上）
    waive_robot_state   自测模式：指令发往无人订阅的话题，故不要求机器人处于任何状态（只打印）
    accept_lift_servo   重连接流且升降已被固件上使能（2026-12-03 实测：手柄 LT+RT 与 RPC SetFsmId(2) 进调试态
                        都会让升降 3/3、PC1 托举）。保持器不写 rt/lower/cmd、不改升降；只监视高度，
                        下沉超限告警，动作段下沉 > MOVE_DROP_ABORT_MM 中止。
    takeover            热接管：已有保持器在推流时，跳过"单实例"与"rt/upper/cmd 写者"两项（配合 --lock-ref 无缝接管）
    """
    problems = []
    s = rb.snapshot()
    for _ in range(3):                               # 刚建订阅时 DDS 发现可能稍慢：读不到就重试
        if "q" in s and "axes" in s:
            break
        time.sleep(1.0)
        s = rb.snapshot()
    print("=" * 78)
    print("只读预检（不创建 writer）%s" % ("  [SELFTEST 不要求机器人状态]" if waive_robot_state else ""))
    print("=" * 78)

    # 1) FSM 必须是 1（阻尼，下肢抱闸锁死）；重连接流时也接受 2
    fsm_ok = (1, 2) if allow_fsm2 else (1,)
    print("  FSM  RPC=%s  DDS=%s  is_upper_control=%s" % (
        s.get("fsm_rpc"), s.get("fsm_dds"), s.get("is_upper_control")))
    if s.get("fsm_rpc") not in fsm_ok:
        problems.append("RPC FSM=%s，必须为 %s。请先手柄 LB+A。" % (
            s.get("fsm_rpc"), " 或 ".join(str(v) for v in fsm_ok)))
    if s.get("fsm_dds") not in fsm_ok:
        problems.append("DDS FSM=%s，必须为 %s。" % (s.get("fsm_dds"), " 或 ".join(str(v) for v in fsm_ok)))

    # 2) 关节节点：20 轴在线、零报错；升降不得使能；上肢 17 轴使能齐全
    axes = s.get("axes")
    if axes is None:
        problems.append("读不到 rt/main/nodes/state")
    else:
        n_online = sum(1 for _, _, a in axes if int(a.node_state) == 5)
        lift_en = [i for g, i, a in axes if g == "lift" and int(a.servo_state) == 3]
        n_up_en = sum(1 for g, i, a in axes if g != "lift" and int(a.servo_state) == 3)
        bad = [(g, i, int(a.error_code), int(a.pos_err_code), int(a.vel_err_code), int(a.torque_err_code))
               for g, i, a in axes if axis_bad(a)]
        if allow_head_pos_flag:
            tolerated = [b for b in bad if b[0] == "head" and b[2] == 0 and b[3] != 0 and b[4] == 0 and b[5] == 0]
            if tolerated:
                print("  [WARN] 按 --allow-head-pos-flag 容忍头部位置超限标志 %s（头垂在止挡的已知工况）" % tolerated)
            bad = [b for b in bad if b not in tolerated]
        bus = sorted({int(a.bus_voltage) for _, _, a in axes})
        print("  节点在线 %d/20   升降使能 %d/3（应为 0，mech_brake=%s）   上肢使能 %d/17   母线 %sV" % (
            n_online, len(lift_en), "LOCKED" if not lift_en else "RELEASED!", n_up_en, bus))
        print("  关节报码(组,轴,err,pos,vel,torque) = %s" % (bad if bad else "无"))
        if n_online != 20:
            problems.append("关节节点在线 %d/20，不足" % n_online)
        if lift_en and accept_lift_servo:
            print("  [WARN] 升降轴已处于使能态 %d/3（轴 %s）：进调试态时固件自动给升降上使能、PC1 托举。"
                  "保持器不改升降，只监视高度（下沉超限告警 / 动作段下沉 >%.0fmm 中止）" % (len(lift_en), lift_en, MOVE_DROP_ABORT_MM))
        elif lift_en:
            problems.append("升降轴处于使能态（servo_state=3）轴号 %s —— 抱闸已松开，禁止操作" % lift_en)
        if bad:
            problems.append("存在关节报码 %s" % bad)
        if need_upper_enabled and n_up_en != 17:
            problems.append("上肢使能 %d/17，不足。先执行 robot_ctl.py enable --confirm（仅上肢 17 轴）" % n_up_en)
    if "pwr_err" in s and (s["pwr_err"] != 0 or s.get("strong_V", 0) < 40.0):
        problems.append("电源异常 strong=%sV err=%s" % (s.get("strong_V"), s["pwr_err"]))
    elif "strong_V" in s:
        print("  电源 strong=%.2fV weak=%.2fV err=%d" % (s["strong_V"], s.get("weak_V", 0.0), s["pwr_err"]))
    else:
        problems.append("读不到 rt/power/state")

    # 3) 关节角有限、在软限位内、静止
    if "q" in s:
        q, dq = s["q"], s["dq"]
        print("  腰=%.2f°  头=[%.2f, %.2f]°" % (q[0] * R2D, q[15] * R2D, q[16] * R2D))
        print("  左臂=%s" % fmt_q(q, 1, 8))
        print("  右臂=%s" % fmt_q(q, 8, 15))
        print("  最大 |dq| = %.4f rad/s" % float(np.max(np.abs(dq))))
        if not (np.all(np.isfinite(q)) and np.all(np.isfinite(dq))):
            problems.append("关节角/角速度含非有限值")
        else:
            if float(np.max(np.abs(dq))) > 0.3:
                problems.append("机器人未静止（max|dq|=%.3f rad/s），有人/物在碰机器人？" % float(np.max(np.abs(dq))))
            lim = load_limits()
            out = [i for i in range(N_ARM) if not (lim[i][0] <= q[i] <= lim[i][1])]
            if out:
                # 只告警不阻断：SDK jointLimit.json 是标称值，与实机软限位不一致（安全审查 M11）；
                # 实机判据是固件 pos_err_code（上面已要求全 0），且锁定目标永远是当前实测位。
                # 例：左肘 pitch 自然下垂即 88.2° > 标称 84.8°，上次真机在该角度持续保持无报警。
                print("  [WARN] 关节角超出 SDK jointLimit.json 标称范围 %s：%s（固件 pos_err=0，实机软限位与该文件不一致）"
                      % (out, "; ".join("%s=%.2f°∉[%.1f°,%.1f°]" % (
                          g, q[j] * R2D, lim[j][0] * R2D, lim[j][1] * R2D)
                          for j in out for g, a, b in GROUPS if a <= j < b)))
    else:
        problems.append("读不到 rt/upper/state")

    # 4) rt/upper/cmd 上不能有别的推流者（双 writer 会让目标抖动）——热接管时例外（旧保持器仍在推，稍后停掉）
    if takeover:
        print("  [TAKEOVER] 跳过 rt/upper/cmd 写者巡检与单实例检查：将由本进程按旧保持器的参考值无缝接管")
    else:
        n_w, n_s = rb.survey_upper_cmd(3.0)
        print("  rt/upper/cmd 现有发布者 %d 个，3s 内样本 %d 条（PC1 默认阻尼指令：1 个 writer、约 1 条）" % (n_w, n_s))
        if n_w >= 2 or n_s > 5:
            problems.append("rt/upper/cmd 上疑有其他推流者（writer=%d, samples=%d）" % (n_w, n_s))

    # 5) 单实例
    pid = read_pid()
    if not takeover and check_instance and pid and pid_alive(pid):
        problems.append("已有保持进程 PID %d 在运行（热接管请加 --takeover --lock-ref）" % pid)

    print("-" * 78)
    if waive_robot_state and problems:
        # 自测模式指令不发往 rt/upper/cmd，机器人状态与自测无关：只列出、不阻断
        print("[SELFTEST] 以下机器人状态项不满足（自测不要求，已忽略）：")
        for p in problems:
            print("   - %s" % p)
        problems = []
    if problems:
        print("[FAIL] 预检未通过：")
        for p in problems:
            print("   - %s" % p)
    else:
        print("[PASS] 预检通过，可以开始推流")
    print("  升降 hips=%s → 高度 %.1f mm（全程不动）" % (
        [round(v, 2) for v in s.get("hips_deg", [])], s.get("hips_mm", float("nan"))))
    return (not problems), problems, s


# ----------------------------------------------------------------------------- 推流主循环
def run(args) -> int:
    test = getattr(args, "test_mode", False)
    pid_file = PID_FILE_TEST if test else PID_FILE
    state_file = STATE_FILE_TEST if test else STATE_FILE
    cmd_topic = CMD_TOPIC_TEST if test else CMD_TOPIC
    cmd_file = CMD_FILE_TEST if test else CMD_FILE
    tag = "[SELFTEST] " if test else ""
    setup_dds_env()
    rb = Robot()
    time.sleep(0.5)
    ok, problems, s0 = preflight(rb, need_upper_enabled=not test, check_instance=not test,
                                 allow_head_pos_flag=getattr(args, "allow_head_pos_flag", False),
                                 allow_fsm2=getattr(args, "allow_fsm2", False), waive_robot_state=test,
                                 accept_lift_servo=getattr(args, "accept_lift_servo", False),
                                 takeover=getattr(args, "takeover", False))
    if not ok:
        return 2
    # 升降已被固件上使能且操作员接受：保持器只监视高度（下沉告警/动作段中止），不再把"升降使能"当中止条件
    lift_accepted = bool(getattr(args, "accept_lift_servo", False))
    # 热接管：从现有状态文件取旧保持器的参考（deg→rad），锁定时用它而不是实测 → 两路推流内容完全相同，无缝接管
    ref_takeover = None
    old_pid = read_pid()
    if getattr(args, "lock_ref", False):
        d_old = read_state_file(state_file)
        try:
            if d_old and len(d_old.get("ref_deg") or []) == N_ARM and time.time() - float(d_old["updated"]) < 2.0:
                ref_takeover = np.array([float(v) for v in d_old["ref_deg"]]) * D2R
                print("[TAKEOVER] 将按旧保持器(PID %s)的参考锁定：腰%.2f 头[%s] 右臂%s" % (
                    old_pid, ref_takeover[0] * R2D, ",".join("%.2f" % (v * R2D) for v in ref_takeover[15:17]),
                    fmt_q(ref_takeover, 8, 15)))
            else:
                print("[TAKEOVER] 状态文件里没有新鲜参考（不可用），改按实测锁定")
        except Exception as ex:
            print("[TAKEOVER] 读取旧参考失败（%s），改按实测锁定" % ex)
            ref_takeover = None
    if args.dry_run:
        print("[dry-run] 预检通过，未创建 writer，退出。")
        return 0

    from cyclonedds.pub import DataWriter
    from cyclonedds.topic import Topic
    kp, kd = load_kp_kd()
    lim = load_limits()
    MC, UC = rb.dds_.MotorCmd_, rb.dds_.UpperCmd_
    wr = DataWriter(rb.dp, Topic(rb.dp, cmd_topic, rb.dds_.UpperCmd_))
    time.sleep(0.3)                                  # 等 DDS 发现（与上次实跑脚本一致）

    def make_cmd(q):
        # 与官方 move* / 上次实跑脚本一致：mode=0, q_ref, dq_ref=0, tau_forward=0, kp, kd
        return UC(motor_cmd=[MC(mode=0, q=float(q[i]), dq=0.0, tau=0.0, kp=float(kp[i]), kd=float(kd[i]))
                             for i in range(N_ARM)])

    # 预先构造一帧并自检字段，确认 IDL 与增益无误后才开始推流
    probe = make_cmd(s0["q"])
    got_kp = [float(m.kp) for m in probe.motor_cmd]
    got_kd = [float(m.kd) for m in probe.motor_cmd]
    if len(probe.motor_cmd) != N_ARM or not np.allclose(got_kp, kp) or not np.allclose(got_kd, kd):
        print("[FAIL] UpperCmd_ 构造自检失败 kp=%s kd=%s" % (got_kp, got_kd))
        return 2

    open(pid_file, "w").write(str(os.getpid()))
    stop = {"v": False}

    def _sig(*_):
        stop["v"] = True

    signal.signal(signal.SIGTERM, _sig)
    signal.signal(signal.SIGINT, _sig)

    last_q = s0["q"].copy()                          # 始终保存"最近一帧有效目标"
    q_lock = None
    phase = "WAIT_FSM2"
    fsm = -1
    q_now = last_q.copy()
    dq_now = np.zeros(N_ARM)
    up_en, lift_en, nd = -1, [], None
    is_up_ctrl = False

    t_start = time.time()
    t_phase = t_start
    frames = 0
    frames_mon = 0
    t_mon = t_start
    t_log = t_start
    max_gap_ms = 0.0
    last_cycle = time.time()
    alarmed = set()
    exc_n = 0
    t_exc = 0.0
    rate = 0.0
    exit_reason = None
    max_drop = getattr(args, "max_drop_mm", 8.0)
    h_hold0 = float("nan")
    h_min = float("inf")
    hips = float("nan")
    lift_alarm_t = -1e9

    # ---- 头部目标（可选）：锁定后按官方 moveHead 方式线性过渡头部，腰/双臂保持锁定 ----
    head_req_pitch = getattr(args, "head_pitch_deg", None)
    head_req_yaw = getattr(args, "head_yaw_deg", None)
    head_from = None
    head_to = None
    head_move_s = max(1.0, float(getattr(args, "head_move_s", 3.0)))
    head_delay_s = 0.5
    t_head0 = None
    head_done_logged = False

    # ---- 运行中动作段：move=None(空闲) 或 {id,status,t0,q_from,q_to,mask,dur,profile,dmax,progress,reason,...} ----
    # 任何中止都只是停止插值、保持当时参考（不弹回、不停流）；FSM 离开 2 由上面的相位逻辑退出。
    move = None
    last_reject = None            # {"id","reason","t"}：最近一条被拒绝的指令（写进状态文件供客户端读取）
    # 自测：模拟实测跟随参考（验证动作段能跑完）/ 卡住（验证跟踪误差中止）
    sim_follow = bool(test and getattr(args, "sim_follow", False))
    sim_q = s0["q"].copy() if sim_follow else None

    def sim_fsm(now_):
        """仅自测模式：模拟 FSM 1→2→1，用于验证锁定/HOLD/退出逻辑。正式模式恒返回 None。"""
        if not test or getattr(args, "sim_fsm2_after", None) is None:
            return None
        dt = now_ - t_start
        if dt < args.sim_fsm2_after:
            return None
        if dt < args.sim_fsm2_after + getattr(args, "sim_hold_s", 6.0):
            return 2
        return 1

    log("%s保持器启动 PID=%d  指令话题=%s  增益=官方 atomW_controlParams.json（腰 %.0f/%.1f 肩 %.0f/%.1f 肘pitch %.0f/%.1f 腕 %.0f/%.1f 头 %.0f/%.2f）"
        % (tag, os.getpid(), cmd_topic, kp[0], kd[0], kp[1], kd[1], kp[3], kd[3], kp[6], kd[6], kp[15], kd[15]))
    log("%s[WAIT_FSM2] 已在 FSM=1 开始 100Hz 推流，目标=实时实测（不产生位置力矩）。等待外部切 FSM 1→2 …" % tag)

    need_publish = False                           # 动作段状态变化时立即写状态文件（不等 0.5s 周期）

    def move_public():
        if move is None:
            return {"status": "IDLE"}
        mv = {k: v for k, v in move.items() if k not in ("q_from", "q_to", "mask")}
        mv["to_deg"] = [round(float(v) * R2D, 3) for v in move["q_to"]]
        mv["moving"] = [j for j in range(N_ARM) if bool(move["mask"][j])]
        mv["dmax_deg"] = round(float(move["dmax"]) * R2D, 2)
        mv["progress"] = round(float(move["progress"]), 4)
        return mv

    def state_dict(now):
        ref = last_q if q_lock is not None else q_now          # HOLD：当前参考（动作段/头部过渡时随之变化）
        return {"pid": os.getpid(), "phase": phase, "frames": frames, "rate_hz": round(rate, 1),
                "max_gap_ms": round(max_gap_ms, 1), "started": t_start, "phase_since": t_phase,
                "updated": now, "fsm": fsm, "is_upper_control": is_up_ctrl,
                "upper_enabled": up_en, "lift_enabled": len(lift_en),
                "hold_err_deg": round(float(np.max(np.abs(q_now - ref))) * R2D, 3), "alarms": sorted(alarmed),
                "hips_mm": round(hips, 2) if np.isfinite(hips) else None,
                "hips_hold0_mm": round(h_hold0, 2) if np.isfinite(h_hold0) else None,
                "q_lock_deg": [round(float(v) * R2D, 3) for v in (q_lock if q_lock is not None else last_q)],
                "ref_deg": [round(float(v) * R2D, 3) for v in ref],
                "q_now_deg": [round(float(v) * R2D, 3) for v in q_now],
                "move": move_public(), "last_reject": last_reject}

    iters = 0
    while not stop["v"]:
        iters += 1
        exc = None
        now = time.time()
        max_gap_ms = max(max_gap_ms, (now - last_cycle) * 1000.0)
        last_cycle = now
        try:
            if test and getattr(args, "sim_exc_every", 0) and iters % args.sim_exc_every == 0:
                raise RuntimeError("自测注入异常（第 %d 次循环）" % iters)
            u = rb.upper()

            if u is not None:
                fsm = int(u.fsm_id)
                is_up_ctrl = bool(u.is_upper_control)
                q_now = Robot.q17(u)
                dq_now = Robot.dq17(u)
                if sim_follow:
                    # 仅自测：模拟实测一阶跟随参考（τ≈50ms）；带 sim_stick 的动作段在进度 >40% 后实测卡住
                    #（模拟途中被挡住：先跟随一段再被卡），用于验证跟踪误差 8° 中止
                    stuck = (move is not None and move["status"] == "RUNNING" and move.get("sim_stick")
                             and float(move["progress"]) > 0.4)
                    if not stuck:
                        sim_q = sim_q + (last_q - sim_q) * 0.2
                    q_now = sim_q.copy()
                    dq_now = np.zeros(N_ARM)
                sf = sim_fsm(now)
                if sf is not None:
                    fsm = sf
                if phase == "WAIT_FSM2":
                    if fsm == 2:
                        q_lock = q_now.copy()          # 首帧锁定：与上一帧（=实测）完全相同，无跳变
                        if ref_takeover is not None and np.all(np.isfinite(ref_takeover)):
                            q_lock = ref_takeover.copy()   # 热接管：与旧保持器正在推的参考完全相同
                        last_q = q_lock.copy()
                        phase = "HOLD"
                        t_phase = now
                        log("[HOLD] 检测到 FSM=2（帧 %d），锁定%s作为固定目标：" % (
                            frames, "旧保持器参考（热接管，无缝）" if ref_takeover is not None else "当时实测"))
                        log("       腰=%.2f° 头=[%.2f, %.2f]°" % (q_lock[0] * R2D, q_lock[15] * R2D, q_lock[16] * R2D))
                        log("       左臂=%s" % fmt_q(q_lock, 1, 8))
                        log("       右臂=%s" % fmt_q(q_lock, 8, 15))
                        log("       is_upper_control=%s" % is_up_ctrl)
                        head_from = q_lock[15:17].copy()
                        t_head0 = now + head_delay_s
                        if head_req_pitch is not None or head_req_yaw is not None:
                            ly, lp = lim[15], lim[16]
                            ok_y = ly[0] <= head_from[0] <= ly[1]
                            ok_p = lp[0] <= head_from[1] <= lp[1]
                            ty = min(max(math.radians(head_req_yaw), ly[0] + math.radians(3.0)),
                                     ly[1] - math.radians(3.0)) if (head_req_yaw is not None and ok_y) else head_from[0]
                            tp = min(max(math.radians(head_req_pitch), lp[0] + math.radians(3.0)),
                                     lp[1] - math.radians(3.0)) if (head_req_pitch is not None and ok_p) else head_from[1]
                            head_to = np.array([ty, tp])
                            moved = [n for n, a, b in (("yaw", head_from[0], ty), ("pitch", head_from[1], tp))
                                     if abs(a - b) > 1e-6]
                            if moved:
                                log("       头部 %s 将在 %.1fs 内线性过渡到 [%.2f, %.2f]°（官方 moveHead 方式，双臂不动）"
                                    % ("+".join(moved), head_move_s, ty * R2D, tp * R2D))
                            if not ok_y or not ok_p:
                                log("       [注意] 头部当前角 [%.2f, %.2f]° 中 %s 超出软限位（垂在止挡），该轴不做过渡，只保持"
                                    % (head_from[0] * R2D, head_from[1] * R2D,
                                       ",".join(n for n, o in (("yaw", ok_y), ("pitch", ok_p)) if not o)))
                            if not moved:
                                head_to = None
                    elif fsm == 1:
                        last_q = q_now.copy()          # 推流先行阶段：目标跟随实测
                    else:
                        exit_reason = "FSM=%d（非 1/2），停止推流" % fsm
                        break
                else:  # HOLD：固定目标，永不跟随实测
                    if fsm != 2:
                        exit_reason = "FSM 离开调试态 → %d，停止推流（上肢交还 PC1）" % fsm
                        break

        except Exception as ex:                      # 读状态/相位逻辑异常：不得影响推流
            exc = ex

        # ---- 头部过渡（可选）：HOLD 锁定 0.5s 后线性过渡到目标，每周期更新参考 ----
        #      （一旦接受了运行中动作指令，head_to 置 None，本块不再改写参考）
        try:
            if phase == "HOLD" and move is None and head_to is not None and head_from is not None and now >= t_head0:
                r_ = min(1.0, (now - t_head0) / head_move_s)
                last_q[15] = head_from[0] + (head_to[0] - head_from[0]) * r_
                last_q[16] = head_from[1] + (head_to[1] - head_from[1]) * r_
                if r_ >= 1.0 and not head_done_logged:
                    head_done_logged = True
                    log("[HOLD] 头部过渡完成：目标 [%.2f, %.2f]°  实测 [%.2f, %.2f]°"
                        % (head_to[0] * R2D, head_to[1] * R2D, q_now[15] * R2D, q_now[16] * R2D))
        except Exception as ex:
            exc = ex

        # ---- 运行中动作指令：一次性 JSON 文件，每 10 个周期查一次；全部校验通过（validate_move）才改参考 ----
        try:
            if iters % 10 == 0:
                c = take_cmd_file(cmd_file)
                if c is not None:
                    cid = c.get("id")
                    if c.get("cmd") == "stop":
                        if move is not None and move["status"] == "RUNNING":
                            move["status"] = "STOPPED"
                            move["reason"] = "操作员 stop"
                            move["stopped_by"] = cid               # 客户端按 stop 指令的 id 等终态
                            move["t_end"] = now
                            if np.all(np.isfinite(q_now)):
                                last_q = q_now.copy()           # 参考回到实测：不再往前推，停在当前位置
                                q_lock = last_q.copy()
                            log("%s[MOVE] #%s stop：停止插值，参考回到实测并保持  右臂=%s" % (tag, cid, fmt_q(last_q, 8, 15)))
                            need_publish = True
                        else:
                            last_reject = {"id": cid, "cmd": "stop", "reason": "当前没有进行中的动作段，忽略", "t": now}
                            log("%s[MOVE] #%s stop：当前没有进行中的动作段，忽略" % (tag, cid))
                            need_publish = True
                    else:
                        head_busy = head_to is not None and t_head0 is not None and now < t_head0 + head_move_s
                        plan, why = validate_move(c, last_q, q_now, lim, phase,
                                                  busy=(move is not None and move["status"] == "RUNNING"),
                                                  head_busy=head_busy)
                        if plan is None:
                            last_reject = {"id": cid, "cmd": str(c.get("cmd")), "reason": why, "t": now}
                            log("%s[MOVE] #%s 拒绝：%s" % (tag, cid, why))
                            need_publish = True
                        else:
                            move = {"id": cid, "status": "RUNNING", "t0": now, "q_from": last_q.copy(),
                                    "progress": 0.0, "reason": None, "err_deg": 0.0, "t_end": None}
                            if test:
                                # 仅自测：指令里带 "sim_stick": true → 模拟实测落后 >5° 后卡住，验证跟踪误差中止；
                                #           "sim_alarm": "err" → 进度 >30% 时模拟关节报码，验证报码中止
                                move["sim_stick"] = bool(c.get("sim_stick"))
                                move["sim_alarm"] = c.get("sim_alarm")
                            move.update(plan)
                            head_to = None
                            head_from = None
                            log("%s[MOVE] #%s 接受：轴组 %s  行程 max %.1f°  时长 %.1fs  %s  峰值 %.2f°/s  档位 %s"
                                % (tag, cid, "+".join(plan["groups"]), plan["dmax"] * R2D, plan["dur"],
                                   plan["profile"], plan["v_peak_deg_s"], plan.get("motion_class", "fine")))
                            need_publish = True
        except Exception as ex:                      # 指令处理异常：不得影响推流
            exc = ex

        # ---- 动作段插值与中止判据（每周期，在推流之前更新参考）----
        #      中止 = 参考回到实测并保持（位置误差归零 → 不再往前推，不弹回、不停流），由操作员决定下一步。
        try:
            if move is not None and move["status"] == "RUNNING":
                r_ = (now - move["t0"]) / move["dur"]
                last_q = move["q_from"] + (move["q_to"] - move["q_from"]) * smooth_profile(r_, move["profile"])
                move["progress"] = min(1.0, max(0.0, r_))
                why = None
                if now - rb.upper_ts > 0.5:
                    why = "状态中断（rt/upper/state 0.5s 无新样本）"
                elif not np.all(np.isfinite(q_now)):
                    why = "实测含非有限值"
                else:
                    mk = move["mask"]
                    e_m = float(np.max(np.abs(q_now[mk] - last_q[mk])))
                    e_s = float(np.max(np.abs(q_now[~mk] - last_q[~mk])))
                    move["err_deg"] = e_m * R2D
                    if e_m > MOVE_TRACK_ABORT_DEG * D2R:
                        why = "运动轴跟踪误差 %.2f° > %.1f°" % (e_m * R2D, MOVE_TRACK_ABORT_DEG)
                    elif e_s > MOVE_STILL_ABORT_DEG * D2R:
                        why = "非运动轴漂移 %.2f° > %.1f°" % (e_s * R2D, MOVE_STILL_ABORT_DEG)
                    elif "err" in alarmed or "up_en" in alarmed:
                        why = "关节报码 / 上肢使能不全"
                    elif "lift" in alarmed and not lift_accepted:
                        why = "升降抱闸松开"
                    elif np.isfinite(h_hold0) and np.isfinite(hips) and (h_hold0 - hips) > MOVE_DROP_ABORT_MM:
                        why = "升降下沉 %.1fmm > %.1fmm（PC1 托举中高度变化）" % (h_hold0 - hips, MOVE_DROP_ABORT_MM)
                    if test and move.get("sim_alarm") and move["progress"] > 0.3 and why is None:
                        alarmed.add(str(move["sim_alarm"]))
                        why = "关节报码 / 上肢使能不全" if move["sim_alarm"] in ("err", "up_en") else "升降抱闸松开"
                    if test and move.get("sim_alarm"):
                        alarmed.discard(str(move["sim_alarm"]))      # 仅自测：一次性模拟，不污染后续动作段
                if why is not None:
                    move["status"] = "ABORTED"
                    move["reason"] = why
                    move["t_end"] = now
                    if np.all(np.isfinite(q_now)):
                        last_q = q_now.copy()
                        q_lock = last_q.copy()
                    log("%s[MOVE] #%s 中止（进度 %.0f%%）：%s —— 参考回到实测并保持  右臂=%s 头=%s"
                        % (tag, move["id"], move["progress"] * 100.0, why, fmt_q(last_q, 8, 15),
                           fmt_q(last_q, 15, 17)))
                    need_publish = True
                elif r_ >= 1.0:
                    move["status"] = "DONE"
                    move["t_end"] = now
                    q_lock = move["q_to"].copy()
                    log("%s[MOVE] #%s 完成：用时 %.1fs  行程 max %.1f°  终点实测误差 运动轴%.2f° 其余%.2f°"
                        % (tag, move["id"], now - move["t0"], move["dmax"] * R2D,
                           float(np.max(np.abs(q_now[move["mask"]] - last_q[move["mask"]]))) * R2D,
                           float(np.max(np.abs(q_now[~move["mask"]] - last_q[~move["mask"]]))) * R2D))
                    need_publish = True
        except Exception as ex:                      # 插值异常：保持上一周期参考，继续推流
            exc = ex

        # ---- 推流：无论上一步是否异常，每个周期都必须发出一帧 ----
        try:
            if not np.all(np.isfinite(last_q)):
                raise RuntimeError("目标含非有限值")
            wr.write(make_cmd(last_q))
            frames += 1
            frames_mon += 1
        except Exception as ex:
            exc = ex

        # ---- 升降抱闸快速检查（HOLD 阶段每 5 个周期 ≈50ms；rt/main/nodes/state 为 5Hz）----
        # 2026-12-03 19:54 实测：RPC SetFsmId(2) 会让 PC1 把升降 3 轴置为 servo_state=3（抱闸松开）。
        # 本程序不切状态机：只告警、继续推流保持上肢，由现场按 LB+A 处理。
        if phase == "HOLD" and iters % 5 == 0:
            le = []
            try:
                ndf = rb.nodes_latest()
                if ndf is not None:
                    le = [i for i, a in enumerate(ndf.left_leg[:3]) if int(a.servo_state) == 3]
                if test and getattr(args, "sim_lift_on", False) and now - t_phase > 2.0:
                    le = [0, 1, 2]
            except Exception as ex:
                exc = ex
                if le:
                    lift_en = le
                    if "lift" not in alarmed:
                        alarmed.add("lift")
                        lo_ = rb.lower()
                        h_ = Robot.hips_mm(lo_) if lo_ is not None else float("nan")
                        if lift_accepted:
                            log("[INFO] 升降处于使能态（servo_state=3 轴 %s；进调试态时固件自动上使能、PC1 托举）高度 %.1fmm"
                                " —— 保持器不改升降，只监视下沉（>%.0fmm 告警，动作段 >%.0fmm 中止）"
                                % (le, h_, max_drop, MOVE_DROP_ABORT_MM))
                        else:
                            log("[ALARM] 升降抱闸松开（servo_state=3 轴 %s）高度 %.1fmm  距 HOLD 开始 %.2fs"
                                " —— 现场请立即 LB+A；本程序不切状态机，继续推流保持上肢" % (le, h_, now - t_phase))

        # ---- 监控（每 0.5 s；只读；动作段状态变化时立即加写一次）----
        try:
            if now - t_mon >= MON_S or need_publish:
                dt_mon = max(1e-3, now - t_mon)
                t_mon = now
                rate = frames_mon / dt_mon
                frames_mon = 0
                nd = rb.nodes()
                if nd is not None:
                    ax = Robot.axes(nd)
                    lift_en = [i for g, i, a in ax if g == "lift" and int(a.servo_state) == 3]
                    up_en = sum(1 for g, i, a in ax if g != "lift" and int(a.servo_state) == 3)
                    errs = [(g, i, int(a.error_code), int(a.pos_err_code), int(a.vel_err_code), int(a.torque_err_code))
                            for g, i, a in ax if axis_bad(a)]
                else:
                    lift_en, up_en, errs = [], -1, []
                if now - rb.upper_ts > STALE_S and "stale" not in alarmed:
                    alarmed.add("stale")
                    log("[ALARM] rt/upper/state 超过 %.1fs 无新样本（继续按最后目标推流）" % STALE_S)
                if lift_en and "lift" not in alarmed:
                    alarmed.add("lift")
                    if lift_accepted:
                        log("[INFO] 升降处于使能态（servo_state=3 轴 %s；进调试态时固件自动上使能、PC1 托举）"
                            " —— 保持器不改升降，只监视下沉（>%.0fmm 告警，动作段 >%.0fmm 中止）"
                            % (lift_en, max_drop, MOVE_DROP_ABORT_MM))
                    else:
                        log("[ALARM] 升降轴 servo_state=3（抱闸松开！）轴 %s —— 现场请 LB+A；本程序不切状态机" % lift_en)
                lo_ = rb.lower()
                hips = Robot.hips_mm(lo_) if lo_ is not None else float("nan")
                if phase == "HOLD":
                    if not np.isfinite(h_hold0):
                        h_hold0 = hips
                    if np.isfinite(hips):
                        h_min = min(h_min, hips)
                    # 下沉超限：只告警，由现场 LB+A
                    if np.isfinite(h_hold0) and np.isfinite(hips) and (h_hold0 - hips) > max_drop \
                            and "drop" not in alarmed:
                        alarmed.add("drop")
                        log("[ALARM] 升降下沉 %.1fmm > %.1fmm —— 现场请 LB+A；本程序不切状态机" % (h_hold0 - hips, max_drop))
                if errs and "err" not in alarmed:
                    alarmed.add("err")
                    log("[ALARM] 关节报码 %s" % errs)
                if phase == "HOLD" and up_en not in (17,) and "up_en" not in alarmed:
                    alarmed.add("up_en")
                    log("[ALARM] 上肢使能 %s/17，不全" % up_en)
                if exc_n and time.time() - t_exc > 1.0 and "exc" not in alarmed:
                    alarmed.add("exc")
                    log("[ALARM] 推流循环内出现异常 %d 次（已按最后目标继续推流），见日志末尾" % exc_n)
                save_state(state_dict(now), state_file)
                need_publish = False

            # ---- 日志（每 5 s）----
            if now - t_log >= LOG_S:
                t_log = now
                if phase == "WAIT_FSM2":
                    log("[WAIT_FSM2] 帧 %d  FSM=%d  上肢使能 %s/17  升降使能 %d/3  等待切调试态…（超时 %.0fs）"
                        % (frames, fsm, up_en, len(lift_en), args.wait_timeout))
                    if now - t_start > args.wait_timeout:
                        exit_reason = "等待 FSM=2 超时（%.0fs），未进入调试态，停止推流" % args.wait_timeout
                        break
                else:
                    e = [float(np.max(np.abs(q_now[g0:g1] - q_lock[g0:g1]))) * R2D for _, g0, g1 in GROUPS[:3]]
                    e.append(float(np.max(np.abs(q_now[15:17] - last_q[15:17]))) * R2D)
                    log("[HOLD] 帧 %d  %.1fHz(最大间隔 %.0fms)  FSM=%d  上肢使能 %s/17  升降使能 %d/3  "
                        "max|q-q_ref|° 腰%.2f 左%.2f 右%.2f 头%.2f  头参考[%.1f,%.1f]° 实测[%.1f,%.1f]°  高度%.1fmm(最低%.1f)%s"
                        % (frames, rate, max_gap_ms, fsm, up_en, len(lift_en), e[0], e[1], e[2], e[3],
                           last_q[15] * R2D, last_q[16] * R2D, q_now[15] * R2D, q_now[16] * R2D,
                           hips if np.isfinite(hips) else float("nan"), h_min,
                           ("  [MOVE #%s %s 进度%.0f%% 跟踪%.2f°]" % (move["id"], move["status"], move["progress"] * 100.0,
                                                                     move["err_deg"])) if move is not None else ""))
                    if max_gap_ms > 50.0:
                        log("[WARN] 推流最大周期间隔 %.0f ms 偏大" % max_gap_ms)
                    if max(e) > 3.0:
                        log("[WARN] 跟踪误差 %.2f° > 3°（推流未被采纳或受外力）" % max(e))

        except Exception as ex:                      # 监控/日志异常：不得影响推流
            exc = ex

        if exc is not None:
            exc_n += 1
            if time.time() - t_exc > 1.0:
                t_exc = time.time()
                log("%s[EXC] %s: %s（已按最后目标继续推流，累计 %d 次）" % (tag, type(exc).__name__, exc, exc_n))

        nxt = t_start + iters * CONTROL_DT
        slp = nxt - time.time()
        if slp > 0:
            time.sleep(slp)
        elif slp < -0.5:
            t_start -= slp                           # 进程曾被挂起 >0.5s：重新对齐节拍，不做追帧突发

    if read_pid(pid_file) == os.getpid():             # PID 文件仍属于本进程才删（组员脚本会复用同一文件）
        try:
            os.remove(pid_file)
        except OSError:
            pass
    log("%s推流结束：%s  共 %d 帧 %.1fs" % (tag, exit_reason or "收到停止信号", frames, time.time() - t_start))
    save_state({"pid": os.getpid(), "phase": "EXITED", "frames": frames, "started": t_start,
                "updated": time.time(), "exit_reason": exit_reason or "signal", "alarms": sorted(alarmed)},
               state_file)
    return 0


# ----------------------------------------------------------------------------- 子命令
def cmd_start(args) -> int:
    os.makedirs(LOG_DIR, exist_ok=True)
    pid = read_pid()
    if pid and pid_alive(pid) and not args.takeover:
        print("已有保持进程 PID %d 在运行，不重复启动（热接管请加 --takeover --lock-ref）" % pid)
        return 1
    logf = os.path.join(LOG_DIR, time.strftime("hold_%Y%m%d_%H%M%S.log"))
    cmd = [sys.executable, os.path.abspath(__file__), "run", "--wait-timeout", str(args.wait_timeout),
           "--max-drop-mm", str(args.max_drop_mm)]
    if args.allow_head_pos_flag:
        cmd.append("--allow-head-pos-flag")
    if args.allow_fsm2:
        cmd.append("--allow-fsm2")
    if args.accept_lift_servo:
        cmd.append("--accept-lift-servo")
    if args.takeover:
        cmd.append("--takeover")
    if args.lock_ref:
        cmd.append("--lock-ref")
    if args.head_pitch_deg is not None:
        cmd += ["--head-pitch-deg", str(args.head_pitch_deg)]
    if args.head_yaw_deg is not None:
        cmd += ["--head-yaw-deg", str(args.head_yaw_deg)]
    cmd += ["--head-move-s", str(args.head_move_s)]
    with open(logf, "ab") as f:
        p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True, cwd=os.path.expanduser("~"))
    time.sleep(9.0)
    alive = p.poll() is None
    print("已启动 PID=%d  存活=%s  日志=%s" % (p.pid, alive, logf))
    try:
        lines = open(logf, encoding="utf-8", errors="replace").read().splitlines()
    except Exception:
        lines = []
    for ln in lines[-30:]:
        print("  | " + ln)
    return 0 if alive else 2


def print_robot_status(rb: Robot):
    s = rb.snapshot()
    print("  FSM  RPC=%s  DDS=%s  is_upper_control=%s" % (
        s.get("fsm_rpc"), s.get("fsm_dds"), s.get("is_upper_control")))
    if "axes" in s:
        ax = s["axes"]

        def en(g):
            return sum(1 for gg, i, a in ax if gg == g and int(a.servo_state) == 3)
        lift = en("lift")
        bad = [(g, i) for g, i, a in ax if axis_bad(a)]
        print("  升降使能 %d/3 %s | 腰 %d/1 左臂 %d/7 右臂 %d/7 头 %d/2 | 报码 %s" % (
            lift, "mech_brake=LOCKED" if lift == 0 else "mech_brake=RELEASED(ACTIVE!)",
            en("waist"), en("left_arm"), en("right_arm"), en("head"), bad or "无"))
    if "q" in s:
        q = s["q"]
        print("  腰=%.2f°  头=[%.2f, %.2f]°  max|dq|=%.4f rad/s" % (
            q[0] * R2D, q[15] * R2D, q[16] * R2D, float(np.max(np.abs(s["dq"])))))
        print("  左臂=%s" % fmt_q(q, 1, 8))
        print("  右臂=%s" % fmt_q(q, 8, 15))
    print("  升降 hips=%s → 高度 %.1f mm  电源 %.1fV" % (
        [round(v, 2) for v in s.get("hips_deg", [])], s.get("hips_mm", float("nan")),
        s.get("strong_V", float("nan"))))
    return s


def cmd_status(args) -> int:
    setup_dds_env()
    rb = Robot()
    d = read_state_file()
    pid = read_pid()
    print("=" * 78)
    print("保持器状态（只读）")
    print("=" * 78)
    print("  PID 文件 = %s  存活 = %s" % (pid, (pid_alive(pid) if pid else False)))
    if d:
        age = time.time() - float(d.get("updated", d.get("started", time.time())))
        print("  阶段 = %s  帧 = %s  推流频率 = %s Hz（最大间隔 %s ms）  状态更新 = %.1fs 前" % (
            d.get("phase"), d.get("frames"), d.get("rate_hz"), d.get("max_gap_ms"), age))
        print("  告警 = %s" % (d.get("alarms") or "无"))
        if d.get("phase") in ("HOLD", "WAIT_FSM2"):
            ql = d.get("q_lock_deg") or []
            if len(ql) == N_ARM:
                print("  目标(°) 腰=%.2f 头=%s" % (ql[0], ql[15:17]))
                print("         左=%s" % [round(v, 2) for v in ql[1:8]])
                print("         右=%s" % [round(v, 2) for v in ql[8:15]])
            print("  is_upper_control = %s  上肢使能 = %s/17  升降使能 = %s/3  max|q-q_lock| = %s°" % (
                d.get("is_upper_control"), d.get("upper_enabled"), d.get("lift_enabled"), d.get("hold_err_deg")))
            mv = d.get("move") or {"status": "IDLE"}
            if mv.get("status") != "IDLE":
                print("  动作段 #%s 状态=%s 进程=%.0f%% 行程max=%s° 跟踪误差=%s° 原因=%s" % (
                    mv.get("id"), mv.get("status"), float(mv.get("progress", 0)) * 100.0, mv.get("dmax_deg"),
                    mv.get("err_deg"), mv.get("reason") or "-"))
            if d.get("last_reject"):
                rj = d["last_reject"]
                print("  最近被拒指令 #%s（%ss 前）：%s" % (rj.get("id"), round(time.time() - float(rj.get("t", 0)), 1),
                                                     rj.get("reason")))
            if d.get("phase") == "HOLD" and d.get("ref_deg"):
                rl = d["ref_deg"]
                print("  当前参考(°) 腰=%.2f 头=%s" % (rl[0], rl[15:17]))
                print("             左=%s" % [round(v, 2) for v in rl[1:8]])
                print("             右=%s" % [round(v, 2) for v in rl[8:15]])
        if d.get("exit_reason"):
            print("  退出原因 = %s" % d.get("exit_reason"))
    else:
        print("  无状态文件（保持器未运行过）")
    print("-" * 78)
    print_robot_status(rb)
    print("=" * 78)
    return 0


def cmd_exit(args) -> int:
    """不切状态机：提示现场按 LB+A，等保持器自行停推退出后清理 PID 并打印状态。"""
    if not args.confirm:
        print("[SAFETY BLOCK] 会停止推流，请加 --confirm")
        return 2
    setup_dds_env()
    f0 = rpc_fsm()
    print("当前 RPC FSM = %s（本工具不切状态机）" % f0)
    pid = read_pid()
    if pid and pid_alive(pid):
        if f0 == 2:
            print(">>> 请现场按手柄 LB+A 回阻尼；保持器检测到 FSM 离开 2 会自行停推退出（最多等 120s）<<<")
            rb = Robot()
            for _ in range(600):
                if not pid_alive(pid):
                    break
                time.sleep(0.2)
            else:
                print("[WARN] 120s 内保持器仍在运行（FSM 仍为 2？）；保持器继续推流保持上肢，未做任何改动")
                return 3
        else:
            try:
                os.kill(pid, signal.SIGTERM)
                time.sleep(1.0)
                if pid_alive(pid):
                    os.kill(pid, signal.SIGKILL)
            except OSError as e:
                print("停止失败: %s" % e)
        print("保持进程 PID %d 已停止" % pid)
    else:
        print("没有在运行的保持进程")
    if read_pid() == pid:
        try:
            os.remove(PID_FILE)
        except OSError:
            pass
    rb = Robot()
    print("-" * 78)
    print_robot_status(rb)
    return 0


def cmd_stop(args) -> int:
    f = rpc_fsm()
    if f == 2 and not args.arms_go_limp:
        print("[SAFETY BLOCK] 当前 FSM=2，停推后上肢失去保持会下垂。")
        print("  远程安全退出请用：ctrl_hold.py exit --confirm（先回阻尼再停推）。")
        print("  现场退出：先让人守住手柄，再本命令加 --arms-go-limp，然后立即 LB+A。")
        return 2
    pid = read_pid()
    if not pid or not pid_alive(pid):
        print("没有在运行的保持进程")
        try:
            os.remove(PID_FILE)
        except OSError:
            pass
        return 0
    os.kill(pid, signal.SIGTERM)
    time.sleep(1.0)
    if pid_alive(pid):
        os.kill(pid, signal.SIGKILL)
    try:
        os.remove(PID_FILE)
    except OSError:
        pass
    print("已停止保持进程 PID %d" % pid)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="上肢 17 轴持续推流保持器（不切状态机；进出调试态由现场手柄完成）")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("preflight", "run"):
        p = sub.add_parser(name)
        p.add_argument("--wait-timeout", type=float, default=1800.0, help="等待现场手柄切 FSM 1→2 的超时（秒）")
        p.add_argument("--dry-run", action="store_true", help="只做预检，不创建 writer")
        p.add_argument("--allow-head-pos-flag", action="store_true",
                       help="预检容忍头部 pos_err_code（头垂在止挡 > +34.95° 的已知工况）；其它报码仍阻断")
        p.add_argument("--allow-fsm2", action="store_true",
                       help="重连接流：FSM 允许为 2（调试态中保持器掉线后立即重新接上；首帧按实测锁定，无跳变）。升降仍须 0/3")
        p.add_argument("--accept-lift-servo", action="store_true",
                       help="重连接流且升降已被固件上使能（进调试态即 3/3，PC1 托举）：不阻断，只监视高度（下沉告警/动作段中止）")
        p.add_argument("--takeover", action="store_true",
                       help="热接管：已有保持器在推流时跳过单实例/写者巡检（须与 --lock-ref 同用，先起新再停旧）")
        p.add_argument("--lock-ref", action="store_true",
                       help="热接管：按旧保持器状态文件里的参考锁定（两路推流相同，无缝）")
        if name == "run":
            p.add_argument("--head-pitch-deg", type=float, default=None,
                           help="HOLD 锁定后头部 pitch 线性过渡到该目标（deg；软上限 +34.95，上限截到 +32）")
            p.add_argument("--head-yaw-deg", type=float, default=None, help="HOLD 锁定后头部 yaw 目标（deg）")
            p.add_argument("--head-move-s", type=float, default=3.0, help="头部线性过渡时长（秒，官方 moveHead 方式）")
            p.add_argument("--max-drop-mm", type=float, default=8.0, help="HOLD 期间升降下沉告警阈值（mm，只告警）")
            p.add_argument("--test-mode", action="store_true",
                           help="自测：指令发到 %s（无人订阅），独立 PID/状态/指令文件，不要求机器人状态" % CMD_TOPIC_TEST)
            p.add_argument("--sim-fsm2-after", type=float, default=None, help="自测：启动多少秒后模拟 FSM=2")
            p.add_argument("--sim-hold-s", type=float, default=6.0, help="自测：模拟 HOLD 持续秒数后回 FSM=1")
            p.add_argument("--sim-exc-every", type=int, default=0, help="自测：每多少帧注入一次异常，验证推流不中断")
            p.add_argument("--sim-lift-on", action="store_true", help="自测：HOLD 2s 后模拟升降抱闸松开，验证告警逻辑")
            p.add_argument("--sim-follow", action="store_true",
                           help="自测：模拟实测一阶跟随参考（验证动作段能跑完；否则实测不跟随，跟踪误差会立即中止）")
    p = sub.add_parser("start")
    p.add_argument("--wait-timeout", type=float, default=1800.0)
    p.add_argument("--allow-head-pos-flag", action="store_true")
    p.add_argument("--allow-fsm2", action="store_true", help="重连接流（FSM=2 下重新起推流，首帧按实测锁定）")
    p.add_argument("--accept-lift-servo", action="store_true", help="升降已被固件上使能（调试态 3/3）：只监视高度")
    p.add_argument("--takeover", action="store_true", help="热接管（与 --lock-ref 同用）")
    p.add_argument("--lock-ref", action="store_true", help="按旧保持器参考锁定")
    p.add_argument("--head-pitch-deg", type=float, default=None)
    p.add_argument("--head-yaw-deg", type=float, default=None)
    p.add_argument("--head-move-s", type=float, default=3.0)
    p.add_argument("--max-drop-mm", type=float, default=8.0)
    sub.add_parser("status")
    p = sub.add_parser("exit")
    p.add_argument("--confirm", action="store_true")
    p = sub.add_parser("stop")
    p.add_argument("--arms-go-limp", action="store_true", help="确认 FSM=2 下停推会让上肢失去保持")
    args = ap.parse_args()

    if args.cmd == "preflight":
        setup_dds_env()
        rb = Robot()
        time.sleep(0.5)
        ok, _, _ = preflight(rb, allow_head_pos_flag=args.allow_head_pos_flag, allow_fsm2=args.allow_fsm2,
                           accept_lift_servo=args.accept_lift_servo, takeover=args.takeover)
        return 0 if ok else 2
    if args.cmd == "run":
        return run(args)
    if args.cmd == "start":
        return cmd_start(args)
    if args.cmd == "status":
        return cmd_status(args)
    if args.cmd == "exit":
        return cmd_exit(args)
    if args.cmd == "stop":
        return cmd_stop(args)
    return 1


if __name__ == "__main__":
    sys.exit(main())
