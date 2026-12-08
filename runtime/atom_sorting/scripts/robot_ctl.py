#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dobot Atom-W (1120 RC) 电脑端状态查询与上使能/切模式命令行工具。

安全约定：
- `status` 纯只读，绝不创建任何写通道；
- `enable` / `disable` / `clear-errors` / `fsm` / `upper-control` 均需显式传入 `--confirm` 才会下发指令。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import subprocess
import sys
import time


def _setup_dds_env(rpc_ip: str = "192.168.8.234") -> str:
    # 优先使用 atom_sorting 自带的出厂干净 IDL；找不到再回退 py_viewer 旧目录
    local_dds = os.path.abspath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "atom_skill", "dds")
    )
    if os.path.isdir(os.path.join(local_dds, "dobot_atom")):
        if local_dds not in sys.path:
            sys.path.insert(0, local_dds)
    else:
        py_viewer_dds = os.path.expanduser(
            "~/Atom/robot_dds-develop_new/robot_dds-develop/py_viewer/atom/robot_control_dds"
        )
        if py_viewer_dds not in sys.path:
            sys.path.insert(0, py_viewer_dds)

    prefix = ".".join(rpc_ip.split(".")[:3]) + "."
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
        "<CycloneDDS><Domain Id=\"0\"><General><Interfaces>"
        f"<NetworkInterface name=\"{iface}\" priority=\"default\" multicast=\"true\"/>"
        "</Interfaces><AllowMulticast>spdp</AllowMulticast><MaxMessageSize>65500B</MaxMessageSize>"
        "<DontRoute>true</DontRoute></General>"
        "<Discovery><EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints></Discovery>"
        "</Domain></CycloneDDS>"
    )
    return iface


def _rpc_call(ip: str, port: int, method: str, params: dict, timeout: float = 2.0):
    s = socket.create_connection((ip, port), timeout=timeout)
    try:
        payload = json.dumps({"jsonrpc": "2.0", "method": method, "params": params, "id": 1}) + "\n"
        s.sendall(payload.encode("utf-8"))
        data = s.recv(4096).decode("utf-8", errors="replace").strip()
        return json.loads(data) if data else {"raw": data}
    finally:
        s.close()


def cmd_status(rpc_ip: str) -> int:
    iface = _setup_dds_env(rpc_ip)
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.sub import DataReader
    from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
    from dobot_atom.msg import dds_

    print(f"=== Atom-W Status (iface={iface}, PC1={rpc_ip}) ===")
    try:
        res = _rpc_call(rpc_ip, 51234, "GetFsmId", {})
        print(f"[RPC 51234] GetFsmId -> {res}")
    except Exception as e:
        print(f"[RPC 51234] unavailable: {e}")

    dp = DomainParticipant(0)
    pub_r = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)
    r_pwr = DataReader(dp, Topic(dp, "rt/power/state", dds_.PowerState_))
    r_nodes = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
    r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
    r_lo = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
    r_hd = DataReader(dp, Topic(dp, "rt/hands/state", dds_.HandsState_))
    time.sleep(1.0)

    def latest(r):
        xs = [s for s in r.take(64) if s is not None]
        return xs[-1] if xs else None

    topics = sorted({s.topic_name for s in pub_r.take(128) if s is not None and getattr(s, "topic_name", None)})
    print(f"[DDS] Active topics ({len(topics)}): {topics[:10]}{' ...' if len(topics) > 10 else ''}")

    pwr = latest(r_pwr)
    if pwr is not None:
        print(
            f"[POWER] weak={pwr.weak_power_voltage/100.0:.2f}V | "
            f"strong(motor_bus)={pwr.strong_power_voltage/100.0:.2f}V | "
            f"bleeder(brk_state)={pwr.brk_state} | err={pwr.error_codes} | supply_state={pwr.power_supply_state}"
        )
    else:
        print("[POWER] None (PC1 control service not publishing yet)")

    nodes = latest(r_nodes)
    limit_hits: list = []
    if nodes is not None:
        for name, grp in (
            ("lift(leg)", nodes.left_leg[:3]),
            ("waist", [nodes.waist]),
            ("left_arm", nodes.left_arm),
            ("right_arm", nodes.right_arm),
            ("head", nodes.head),
        ):
            ok_cnt = sum(1 for a in grp if a.node_state == 5 and a.servo_state == 3 and a.error_code == 0)
            any_srv_on = any(a.servo_state == 3 for a in grp)
            v_min = min(a.bus_voltage for a in grp)
            errs = [a.error_code for a in grp if a.error_code != 0]
            extra = ""
            if name == "lift(leg)":
                extra = " | mech_brake=RELEASED(ACTIVE!)" if any_srv_on else " | mech_brake=LOCKED"
            # 位置/速度/力矩超限标志：error_code 仍为 0 时也会置位（如头部低垂上电 -> head[1].pos_err_code=1）
            lim = [(i, k) for i, a in enumerate(grp) for k, v in (("pos", a.pos_err_code), ("vel", a.vel_err_code), ("torque", a.torque_err_code)) if v]
            if lim:
                limit_hits.append(f"{name}{lim}")
            print(f"[NODES] {name:9s}: enabled={ok_cnt}/{len(grp)}, min_bus_V={v_min}, errs={errs}, limit_err={lim}{extra}")
        if limit_hits:
            print(f"[ALARM] 关节超限标志(非零即报警): {'; '.join(limit_hits)} -> 伺服反馈超限类报警会使胸前/头部灯红色慢闪（用户手册 p.19）")

    up = latest(r_up)
    if up is not None:
        q = [round(math.degrees(up.motor_state[i].q), 2) for i in range(17)]
        print(f"[UPPER] waist={q[0]} deg | head={q[15:17]} deg")
        print(f"        left_arm ={q[1:8]} deg")
        print(f"        right_arm={q[8:15]} deg")
        # 官方软上限 head_pitch = +0.61 rad（SDK 开发指南 p.11）；头部低垂着上电会触发限位报警
        if q[16] > math.degrees(0.61):
            print(
                f"[ALARM] head_pitch={q[16]} deg 超过官方软上限 +{math.degrees(0.61):.2f} deg（SDK 开发指南 p.11）"
                " -> 头部低垂上电触发限位报警(红灯慢闪)。请在全机未使能时用手把头部托平至平视后复核。"
            )

    lo = latest(r_lo)
    if lo is not None:
        lq = [round(math.degrees(lo.motor_state[i].q), 2) for i in range(3)]
        h_mm = (0.300 * math.cos(lo.motor_state[0].q) + 0.400 * math.cos(lo.motor_state[0].q + lo.motor_state[1].q)) * 1000.0
        print(f"[LOWER] hips={lq} deg -> hips_height={h_mm:.1f} mm")

    hd = latest(r_hd)
    if hd is not None:
        hq = [round(hd.hands[i].q, 3) for i in range(12)]
        print(f"[HANDS] R={hq[:6]} | L={hq[6:]} rad")
    return 0


def _require_confirm(args) -> None:
    if not args.confirm:
        raise SystemExit("[SAFETY BLOCK] 此操作会改变机器人电机/状态机状态，请确认现场安全并显式追加 --confirm 再执行。")


def _query_fsm_id(rpc_ip: str):
    try:
        res = _rpc_call(rpc_ip, 51234, "GetFsmId", {})
        if isinstance(res, dict) and "result" in res:
            return int(res["result"])
    except Exception:
        pass
    return None


def cmd_enable(rpc_ip: str, flag_val: bool, args) -> int:
    _require_confirm(args)
    _setup_dds_env(rpc_ip)
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.pub import DataWriter
    from cyclonedds.sub import DataReader
    from dobot_atom.msg import dds_

    fsm_id = _query_fsm_id(rpc_ip)
    upper_only = not getattr(args, "include_lift", False)

    if flag_val:
        if not upper_only:
            # 硬性防塌互锁：FSM=0(零力矩)/1(阻尼) 或无持续推流确认时，严禁单独使能升降 3 轴！
            if fsm_id != 2:
                raise SystemExit(
                    f"[SAFETY BLOCK] 当前 FSM={fsm_id}（非调试态 FSM=2），禁止 --include-lift！\n"
                    "  原因：升降 3 轴上使能会立即松开机械抱闸，无位控托举时躯干将直接塌落并报 8752。\n"
                    "  安全调高请按手柄：LB+A(阻尼) -> RB+B(准备) -> 底盘确认键+RB+A(运动) -> RB+UP/DOWN -> LB+A(锁抱闸)。"
                )
            if not getattr(args, "unsafe_lift_streaming", False):
                raise SystemExit(
                    "[SAFETY BLOCK] 在 FSM=2 下使能升降 3 轴必须先有 100Hz+ 的 rt/lower/cmd (kp=800, kd=40) 持续推流托举！\n"
                    "  如确认已在推流，请显式追加 --unsafe-lift-streaming；日常调高强烈建议改用手柄 RB+B -> RB+A -> RB+UP。"
                )
        else:
            # 若机器人正处于准备态(100)/运动态(301)等由 PC1 主动托举下肢的状态，禁止发 flag[0..11]=False 意外断掉下肢使能
            if fsm_id is not None and fsm_id not in (0, 1, 2):
                raise SystemExit(
                    f"[SAFETY BLOCK] 当前 FSM={fsm_id}（可能正处于准备/运动态由 PC1 托举下肢），"
                    "禁止此时发送上肢使能掩码（会连带关闭下肢）。请先按手柄 LB+A 进入阻尼态(FSM=1)再执行。"
                )
            if fsm_id == 0:
                print("[WARN] 当前为 FSM=0(零力矩)，建议日常先按手柄 LB+A 进阻尼态(FSM=1)再上肢使能；本次仅使能上肢 17 轴，下肢抱闸保持锁死。")

    dp = DomainParticipant(0)
    if flag_val and upper_only:
        # 二次实测防呆：确认当前升降 3 轴未处于使能态，避免误覆盖
        r_nodes = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
        time.sleep(0.35)
        samples = [s for s in r_nodes.take(32) if s is not None]
        if samples and any(a.servo_state == 3 for a in samples[-1].left_leg[:3]):
            raise SystemExit(
                "[SAFETY BLOCK] 检测到下肢升降轴当前已处于使能托举状态（servo_state=3），"
                "为防误下使能触发抱闸冲击，已拦截本次写入。请先按手柄 LB+A 进入阻尼态锁稳抱闸。"
            )

    wr = DataWriter(dp, Topic(dp, "rt/enable/motors", dds_.EnableMotors_))
    time.sleep(0.3)
    # 29 轴全局布局：[0..2]=升降, [3..11]=虚拟腿占位, [12]=腰, [13..19]=左臂, [20..26]=右臂, [27..28]=头
    # 默认只使能上肢 17 轴！升降轴使能会松抱闸，若同时无 kp 位控支撑，躯体将在重力下塌落（已踩坑）。
    flag = [bool(flag_val)] * 29
    if flag_val and upper_only:
        for i in range(0, 12):  # 升降 3 轴 + 虚拟腿占位 9 轴保持不动
            flag[i] = False
    scope = "上肢17轴(腰+双臂+头, 升降抱闸锁死)" if (flag_val and upper_only) else (
        "全机29轴下使能(下肢抱闸锁死)" if not flag_val else "全部29轴(含升降，须持续位控托举!)"
    )
    msg = dds_.EnableMotors_(flag=flag)
    for _ in range(3):
        wr.write(msg)
        time.sleep(0.1)
    print(f"[OK] Sent rt/enable/motors flag={flag_val} scope={scope}")
    time.sleep(0.8)
    return cmd_status(rpc_ip)


def cmd_clear_errors(rpc_ip: str, args) -> int:
    _require_confirm(args)
    _setup_dds_env(rpc_ip)
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.pub import DataWriter
    from dobot_atom.msg import dds_

    dp = DomainParticipant(0)
    wr = DataWriter(dp, Topic(dp, "rt/clear/errors", dds_.ClearErrors_))
    time.sleep(0.3)
    wr.write(dds_.ClearErrors_(msg_id=1))
    print("[OK] Sent rt/clear/errors msg_id=1")
    time.sleep(0.5)
    return cmd_status(rpc_ip)


def cmd_fsm(rpc_ip: str, fsm_id: int, args) -> int:
    _require_confirm(args)
    cur_fsm = _query_fsm_id(rpc_ip)
    if int(fsm_id) == 2 and cur_fsm is not None and cur_fsm != 1:
        raise SystemExit(
            f"[SAFETY BLOCK] 官方要求必须先进入阻尼态(FSM=1，下肢抱闸锁死)再切调试态(FSM=2)，当前 FSM={cur_fsm}。\n"
            "  请先按手柄 LB+A 或执行 `robot_ctl.py fsm 1 --confirm`。"
        )
    if int(fsm_id) == 2 and not getattr(args, "accept_lift_release", False):
        # 2026-12-03 19:54 实测：RPC SetFsmId(2) 后 PC1 会把升降 3 轴置为 servo_state=3（机械抱闸松开）。
        raise SystemExit(
            "[SAFETY BLOCK] 实测(2026-12-03 19:54)：RPC SetFsmId(2) 切调试态后，PC1 会把升降 3 轴上使能\n"
            "  （lift enabled=3/3，机械抱闸松开，由 PC1 托举）。要求下肢保持抱闸时请改用 F710 手柄 LT+RT。\n"
            "  确认知晓并已安排升降托举/监护，请显式追加 --accept-lift-release。"
        )
    res = _rpc_call(rpc_ip, 51234, "SetFsmId", {"fsm_id": int(fsm_id)})
    print(f"[RPC 51234] SetFsmId({fsm_id}) -> {res}")
    return 0


def cmd_upper_control(rpc_ip: str, on: bool, args) -> int:
    _require_confirm(args)
    res = _rpc_call(rpc_ip, 51234, "SwitchUpperLimbControl", {"is_on": bool(on)})
    print(f"[RPC 51234] SwitchUpperLimbControl({on}) -> {res}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Atom-W (1120 RC) 电脑端状态/使能/状态机命令行工具")
    ap.add_argument("--ip", default="192.168.8.234")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="纯只读查询电源/节点/关节/FSM状态")

    for name, h in (
        ("disable", "下使能（需 --confirm）"),
        ("clear-errors", "清除关节报错（需 --confirm）"),
    ):
        p = sub.add_parser(name, help=h)
        p.add_argument("--confirm", action="store_true")
    p_enable = sub.add_parser("enable", help="上使能（默认仅上肢17轴，下肢保持机械抱闸锁死，需 --confirm）")
    p_enable.add_argument("--confirm", action="store_true")
    p_enable.add_argument("--include-lift", action="store_true",
                          help="危险：连同升降3轴一起使能（仅限 FSM=2 且外部已持续推流 rt/lower/cmd）")
    p_enable.add_argument("--unsafe-lift-streaming", action="store_true",
                          help="与 --include-lift 联用，显式确认已有 100Hz+ rt/lower/cmd 位控托举")

    p_fsm = sub.add_parser("fsm", help="切换整机 FSM（0=零力矩, 1=阻尼, 2=调试，需 --confirm）")
    p_fsm.add_argument("fsm_id", type=int)
    p_fsm.add_argument("--confirm", action="store_true")
    p_fsm.add_argument("--accept-lift-release", action="store_true",
                       help="fsm 2 必填：确认知晓 RPC 进调试态会使升降 3 轴抱闸松开（2026-12-03 实测）")

    p_up = sub.add_parser("upper-control", help="开关上肢控制接管（on/off，需 --confirm）")
    p_up.add_argument("state", choices=["on", "off"])
    p_up.add_argument("--confirm", action="store_true")

    args = ap.parse_args()
    if args.cmd == "status":
        return cmd_status(args.ip)
    if args.cmd == "enable":
        return cmd_enable(args.ip, True, args)
    if args.cmd == "disable":
        return cmd_enable(args.ip, False, args)
    if args.cmd == "clear-errors":
        return cmd_clear_errors(args.ip, args)
    if args.cmd == "fsm":
        return cmd_fsm(args.ip, args.fsm_id, args)
    if args.cmd == "upper-control":
        return cmd_upper_control(args.ip, args.state == "on", args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
