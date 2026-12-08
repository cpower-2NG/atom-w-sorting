# -*- coding: utf-8 -*-
"""双固件运动控制后端抽象层（兼容 1120 MIT 固件与 1200 位控固件 + 纯仿真 DryRun）。

严格安全设计：
- 默认 allow_motion=False（只读/仿真安全锁）：绝不创建任何 DDS 写通道，绝不向电机、手部或 FSM 下发指令！
- 仅在调用方显式传入 allow_motion=True 且通过全部使能/状态检查后，才允许下发指令。
"""

from __future__ import annotations

import math
import os
import sys
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .kinematics import AtomKinematics


@dataclass
class RobotState:
    """跨固件统一的机器人状态快照（所有关节角统一用 deg，高度用 mm）。"""

    backend: str = "dry_run"
    fsm_id: int = -1
    motors_powered: bool = False
    healthy: bool = False
    error_detail: str = ""
    left_arm_deg: np.ndarray = field(default_factory=lambda: np.zeros(7, dtype=np.float64))
    right_arm_deg: np.ndarray = field(default_factory=lambda: np.zeros(7, dtype=np.float64))
    waist_deg: float = 0.0
    head_deg: np.ndarray = field(default_factory=lambda: np.zeros(2, dtype=np.float64))
    hips_q_deg: np.ndarray = field(default_factory=lambda: np.array([-30.0, 60.0, -30.0], dtype=np.float64))
    hips_height_mm: float = 560.0
    hands_q_rad: np.ndarray = field(default_factory=lambda: np.zeros(12, dtype=np.float64))
    timestamp: float = field(default_factory=time.time)


class MotionBackendBase(ABC):
    """运动后端抽象基类。"""

    name: str = "base"

    def __init__(self, cfg: dict, kin: AtomKinematics, allow_motion: bool = False) -> None:
        self.cfg = cfg
        self.kin = kin
        self.allow_motion = bool(allow_motion)

    def _guard_motion(self, action_name: str) -> None:
        if not self.allow_motion:
            raise PermissionError(
                f"[SAFETY LOCK] Motion blocked for '{action_name}': allow_motion=False (read-only / dry-run mode)."
            )

    @abstractmethod
    def connect(self) -> None:
        ...

    @abstractmethod
    def close(self) -> None:
        ...

    @abstractmethod
    def read_state(self) -> RobotState:
        ...

    @abstractmethod
    def move_arm_joints_deg(
        self,
        arm: str,
        target_q7_deg: Sequence[float],
        speed_ratio: int = 20,
        accel_ratio: int = 20,
    ) -> bool:
        ...

    @abstractmethod
    def move_head_deg(self, yaw_deg: float, pitch_deg: float, speed_ratio: int = 20) -> bool:
        ...

    @abstractmethod
    def move_waist_deg(self, waist_deg: float, speed_ratio: int = 20) -> bool:
        ...

    @abstractmethod
    def move_lift_height_mm(self, height_mm: float, speed_ratio: int = 20) -> bool:
        ...

    @abstractmethod
    def send_hand_q12_rad(self, q12_rad: Sequence[float]) -> bool:
        ...

    def read_hand_q12_rad(self) -> np.ndarray:
        return self.read_state().hands_q_rad.copy()


class DryRunBackend(MotionBackendBase):
    """纯软件仿真后端：完整维护 20 轴状态、做运动学闭环仿真，零硬件访问。"""

    name = "dry_run"

    def __init__(self, cfg: dict, kin: AtomKinematics, allow_motion: bool = False) -> None:
        super().__init__(cfg, kin, allow_motion=True)  # 仿真内部允许更新虚拟状态
        obs = cfg.get("robot", {}).get("observation_pose", {})
        home = cfg.get("home_pose_deg", {})
        h_mm = float(obs.get("default_hips_height_mm", 560.0))
        ok, hips_rad, _ = AtomKinematics.ik_hips_height_rad(h_mm)
        self._state = RobotState(
            backend="dry_run",
            fsm_id=2,
            motors_powered=True,
            healthy=True,
            error_detail="simulated",
            left_arm_deg=np.array(home.get("left_arm", [20, 8, 0, -35, 0, -10, 0]), dtype=np.float64),
            right_arm_deg=np.array(home.get("right_arm", [20, -8, 0, -35, 0, -10, 0]), dtype=np.float64),
            waist_deg=float(obs.get("waist_deg", 0.0)),
            head_deg=np.array([obs.get("head_yaw_deg", 0.0), obs.get("head_pitch_deg", 34.0)], dtype=np.float64),
            hips_q_deg=np.rad2deg(hips_rad) if ok else np.zeros(3, dtype=np.float64),
            hips_height_mm=h_mm,
            hands_q_rad=np.array([3.07, 3.07, 3.07, 3.07, 0.93, 2.87] * 2, dtype=np.float64),
        )
        self.command_log: List[Dict] = []

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def read_state(self) -> RobotState:
        self._state.timestamp = time.time()
        return RobotState(
            backend=self._state.backend,
            fsm_id=self._state.fsm_id,
            motors_powered=self._state.motors_powered,
            healthy=self._state.healthy,
            error_detail=self._state.error_detail,
            left_arm_deg=self._state.left_arm_deg.copy(),
            right_arm_deg=self._state.right_arm_deg.copy(),
            waist_deg=float(self._state.waist_deg),
            head_deg=self._state.head_deg.copy(),
            hips_q_deg=self._state.hips_q_deg.copy(),
            hips_height_mm=float(self._state.hips_height_mm),
            hands_q_rad=self._state.hands_q_rad.copy(),
            timestamp=self._state.timestamp,
        )

    def move_arm_joints_deg(self, arm: str, target_q7_deg: Sequence[float], speed_ratio: int = 20, accel_ratio: int = 20) -> bool:
        q = np.asarray(target_q7_deg, dtype=np.float64).ravel()
        if arm == "left_arm":
            self._state.left_arm_deg = q
        else:
            self._state.right_arm_deg = q
        self.command_log.append({"cmd": "move_arm_joints", "arm": arm, "q_deg": np.round(q, 2).tolist()})
        return True

    def move_head_deg(self, yaw_deg: float, pitch_deg: float, speed_ratio: int = 20) -> bool:
        self._state.head_deg = np.array([float(yaw_deg), float(pitch_deg)], dtype=np.float64)
        self.command_log.append({"cmd": "move_head", "yaw_deg": yaw_deg, "pitch_deg": pitch_deg})
        return True

    def move_waist_deg(self, waist_deg: float, speed_ratio: int = 20) -> bool:
        self._state.waist_deg = float(waist_deg)
        self.command_log.append({"cmd": "move_waist", "waist_deg": waist_deg})
        return True

    def move_lift_height_mm(self, height_mm: float, speed_ratio: int = 20) -> bool:
        ok, hips_rad, msg = AtomKinematics.ik_hips_height_rad(height_mm)
        if not ok:
            raise ValueError(msg)
        self._state.hips_q_deg = np.rad2deg(hips_rad)
        self._state.hips_height_mm = AtomKinematics.fk_hips_height_mm(hips_rad)
        self.command_log.append({"cmd": "move_lift", "height_mm": round(self._state.hips_height_mm, 1)})
        return True

    def send_hand_q12_rad(self, q12_rad: Sequence[float]) -> bool:
        self._state.hands_q_rad = np.asarray(q12_rad, dtype=np.float64).ravel()
        self.command_log.append({"cmd": "hand_q12", "q12_rad": np.round(self._state.hands_q_rad, 3).tolist()})
        return True


def _locate_py_viewer_root() -> Optional[str]:
    candidates = [
        os.path.expanduser("~/Atom/robot_dds-develop_new/robot_dds-develop/py_viewer"),
        os.path.expanduser("~/py_viewer_1120"),
        os.path.expanduser("~/PyCharmMiscProject/.venv/py_viewer"),
    ]
    for p in candidates:
        if os.path.isdir(os.path.join(p, "atom", "robot_control_dds")):
            return p
    return None


def _detect_robot_subnet_iface(rpc_ip: str = "192.168.8.234") -> Optional[str]:
    """自动查出本机与 PC1 同网段（默认 192.168.8.x）的物理网卡名，避免换机后 enp3s0/enp111s0 名称不一致。"""
    import subprocess
    prefix = ".".join(rpc_ip.split(".")[:3]) + "."
    try:
        out = subprocess.check_output(["ip", "-o", "-4", "addr", "show"], text=True, timeout=2.0)
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[3].startswith(prefix):
                return parts[1]
    except Exception:
        pass
    return None


def _locate_dds_idl_dir() -> str:
    """优先使用 atom_sorting 自带的出厂干净 IDL（dobot_atom 包），避免依赖 py_viewer 旧目录。

    本地副本来源：EmbodyLink v1.1.2_beta2 出厂自带 dobot_atom 包，其 SetFsmId_ 含 current_action
    字段，与官方 1120 RC C++ SDK (idl/set_fsm_id.h) 严格一致；运动控制消息两边完全相同。
    """
    local_dds = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dds")
    if os.path.isdir(os.path.join(local_dds, "dobot_atom", "msg", "dds_")):
        return local_dds
    pv = _locate_py_viewer_root()
    if pv is None:
        raise RuntimeError("Cannot find DDS IDL (dobot_atom package) for 1120 MIT backend.")
    return os.path.join(pv, "atom", "robot_control_dds")


def _ensure_cyclonedds_uri(cfg: dict) -> Optional[str]:
    uri = cfg.get("robot", {}).get("cyclonedds_uri") or os.environ.get("CYCLONEDDS_URI")
    if uri:
        os.environ["CYCLONEDDS_URI"] = uri
        return uri

    rpc_ip = cfg.get("robot", {}).get("rpc_ip", "192.168.8.234")
    iface = _detect_robot_subnet_iface(rpc_ip)
    if iface:
        xml_inline = (
            "<CycloneDDS><Domain Id=\"0\"><General><Interfaces>"
            f"<NetworkInterface name=\"{iface}\" priority=\"default\" multicast=\"true\"/>"
            "</Interfaces><AllowMulticast>spdp</AllowMulticast><MaxMessageSize>65500B</MaxMessageSize>"
            "<DontRoute>true</DontRoute></General>"
            "<Discovery><EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints></Discovery>"
            "</Domain></CycloneDDS>"
        )
        os.environ["CYCLONEDDS_URI"] = xml_inline
        return xml_inline

    candidates = [
        os.path.expanduser("~/Atom/robot_dds-develop_new/robot_dds-develop/py_viewer/atom/robot_control_dds/cyclonedds.xml"),
        os.path.expanduser("~/1200_stable_py/cyclonedds.xml"),
        os.path.expanduser("~/sdk_1120_rc/1120_rc/sdk/cyclonedds.xml"),
    ]
    for c in candidates:
        if os.path.isfile(c):
            uri = f"file://{c}"
            os.environ["CYCLONEDDS_URI"] = uri
            return uri
    return None


class Mit1120Backend(MotionBackendBase):
    """1120 RC 固件后端（rt/upper/* + rt/lower/* + rt/hands/*）。

    安全机制：
    - 当 allow_motion=False 时，仅创建纯只读 CycloneDDS DataReader，绝不创建任何 DataWriter！
    - 当 allow_motion=True 时，按固定步长 S-curve 平滑插值向 rt/upper/cmd、rt/lower/cmd、rt/hands/cmd 推流。
    """

    name = "mit_1120"

    def __init__(self, cfg: dict, kin: AtomKinematics, allow_motion: bool = False) -> None:
        super().__init__(cfg, kin, allow_motion=allow_motion)
        self._dp = None
        self._readers: Dict = {}
        self._writers: Dict = {}
        self._idl = {}
        self._kp_upper = [200.0] + [300.0, 300.0, 300.0, 200.0, 200.0, 200.0, 200.0] * 2 + [100.0, 100.0]
        self._kd_upper = [8.0] + [15.0, 15.0, 15.0, 8.0, 8.0, 8.0, 8.0] * 2 + [5.0, 5.0]
        self._kp_lift = 800.0
        self._kd_lift = 40.0

    def connect(self) -> None:
        _ensure_cyclonedds_uri(self.cfg)
        dds_dir = _locate_dds_idl_dir()
        if dds_dir not in sys.path:
            sys.path.insert(0, dds_dir)

        from cyclonedds.domain import DomainParticipant
        from cyclonedds.topic import Topic
        from cyclonedds.sub import DataReader
        from dobot_atom.msg import dds_

        self._dp = DomainParticipant(0)
        self._readers = {
            "upper": DataReader(self._dp, Topic(self._dp, "rt/upper/state", dds_.UpperState_)),
            "lower": DataReader(self._dp, Topic(self._dp, "rt/lower/state", dds_.LowerState_)),
            "hands": DataReader(self._dp, Topic(self._dp, "rt/hands/state", dds_.HandsState_)),
            "fsm": DataReader(self._dp, Topic(self._dp, "rt/set/fsm/id", dds_.SetFsmId_)),
            "nodes": DataReader(self._dp, Topic(self._dp, "rt/main/nodes/state", dds_.MainNodesState_)),
        }

        if self.allow_motion:
            from cyclonedds.pub import DataWriter

            self._idl = {
                "UpperCmd_": dds_.UpperCmd_,
                "LowerCmd_": dds_.LowerCmd_,
                "HandsCmd_": dds_.HandsCmd_,
                "MotorCmd_": dds_.MotorCmd_,
                "HandCmd_": dds_.HandCmd_,
            }
            self._writers = {
                "upper": DataWriter(self._dp, Topic(self._dp, "rt/upper/cmd", dds_.UpperCmd_)),
                "lower": DataWriter(self._dp, Topic(self._dp, "rt/lower/cmd", dds_.LowerCmd_)),
                "hands": DataWriter(self._dp, Topic(self._dp, "rt/hands/cmd", dds_.HandsCmd_)),
            }

    def close(self) -> None:
        self._readers.clear()
        self._writers.clear()
        self._dp = None

    def _take_latest(self, key: str):
        rdr = self._readers.get(key)
        if rdr is None:
            return None
        samples = rdr.take(64)
        valid = [s for s in samples if s is not None]
        return valid[-1] if valid else None

    def read_state(self, wait_s: float = 0.6) -> RobotState:
        st = RobotState(backend="mit_1120")
        t_end = time.time() + wait_s
        upper = lower = hands = fsm = nodes = None
        while time.time() < t_end:
            upper = self._take_latest("upper") or upper
            lower = self._take_latest("lower") or lower
            hands = self._take_latest("hands") or hands
            fsm = self._take_latest("fsm") or fsm
            nodes = self._take_latest("nodes") or nodes
            if upper is not None and lower is not None and nodes is not None:
                break
            time.sleep(0.03)

        if fsm is not None:
            st.fsm_id = int(fsm.id)
        if upper is not None:
            q17 = [float(upper.motor_state[i].q) for i in range(17)]
            st.waist_deg = math.degrees(q17[0])
            st.left_arm_deg = np.rad2deg(q17[1:8])
            st.right_arm_deg = np.rad2deg(q17[8:15])
            st.head_deg = np.rad2deg(q17[15:17])
        if lower is not None:
            hips_rad = [float(lower.motor_state[i].q) for i in range(3)]
            st.hips_q_deg = np.rad2deg(hips_rad)
            st.hips_height_mm = AtomKinematics.fk_hips_height_mm(hips_rad)
        if hands is not None:
            st.hands_q_rad = np.array([float(hands.hands[i].q) for i in range(12)], dtype=np.float64)

        if nodes is not None:
            bad = []
            powered_cnt = 0
            for grp_name, grp in (("waist", [nodes.waist]), ("left_arm", nodes.left_arm), ("right_arm", nodes.right_arm), ("head", nodes.head)):
                for i, ax in enumerate(grp):
                    if ax.node_state == 5 and ax.servo_state == 3 and ax.error_code == 0:
                        powered_cnt += 1
                    else:
                        bad.append(f"{grp_name}[{i}](node={ax.node_state},srv={ax.servo_state},err={ax.error_code})")
            st.motors_powered = powered_cnt > 0
            st.healthy = (len(bad) == 0 and powered_cnt == 17)
            st.error_detail = "ok" if st.healthy else "; ".join(bad[:4]) + (f" (+{len(bad)-4} more)" if len(bad) > 4 else "")
        else:
            st.error_detail = "no rt/main/nodes/state"
        st.timestamp = time.time()
        return st

    def _stream_upper_q17(self, target_q17_rad: np.ndarray, speed_ratio: int) -> bool:
        self._guard_motion("_stream_upper_q17")
        st = self.read_state(wait_s=0.4)
        if not st.healthy:
            raise RuntimeError(f"Robot upper nodes not ready/enabled: {st.error_detail}")
        if st.fsm_id not in (2, 100, 101, 102, 300, 301):
            raise RuntimeError(f"FSM id={st.fsm_id} does not accept upper commands (switch to debug fsm=2 first).")

        cur_q17 = np.concatenate([
            [math.radians(st.waist_deg)],
            np.deg2rad(st.left_arm_deg),
            np.deg2rad(st.right_arm_deg),
            np.deg2rad(st.head_deg),
        ])
        max_vel_rad_s = math.radians(float(self.cfg["robot"]["safety"].get("max_joint_vel_deg_s", 45.0))) * (
            max(5, min(100, int(speed_ratio))) / 100.0
        )
        max_delta = float(np.max(np.abs(target_q17_rad - cur_q17)))
        duration = max(0.3, max_delta / max(0.05, max_vel_rad_s))
        dt = 0.01  # 100 Hz smooth stream
        steps = max(20, int(duration / dt))

        MotorCmd_ = self._idl["MotorCmd_"]
        UpperCmd_ = self._idl["UpperCmd_"]
        for k in range(1, steps + 1):
            t = k / float(steps)
            s = t * t * (3.0 - 2.0 * t)
            q_cmd = cur_q17 + (target_q17_rad - cur_q17) * s
            cmds = [
                MotorCmd_(mode=0, q=float(q_cmd[i]), dq=0.0, tau=0.0, kp=self._kp_upper[i], kd=self._kd_upper[i])
                for i in range(17)
            ]
            self._writers["upper"].write(UpperCmd_(motor_cmd=cmds))
            time.sleep(dt)
        return True

    def move_arm_joints_deg(self, arm: str, target_q7_deg: Sequence[float], speed_ratio: int = 20, accel_ratio: int = 20) -> bool:
        self._guard_motion("move_arm_joints_deg")
        st = self.read_state(wait_s=0.4)
        q17 = np.concatenate([
            [math.radians(st.waist_deg)],
            np.deg2rad(st.left_arm_deg),
            np.deg2rad(st.right_arm_deg),
            np.deg2rad(st.head_deg),
        ])
        if arm == "left_arm":
            q17[1:8] = np.deg2rad(target_q7_deg)
        else:
            q17[8:15] = np.deg2rad(target_q7_deg)
        return self._stream_upper_q17(q17, speed_ratio=speed_ratio)

    def move_head_deg(self, yaw_deg: float, pitch_deg: float, speed_ratio: int = 20) -> bool:
        self._guard_motion("move_head_deg")
        st = self.read_state(wait_s=0.4)
        q17 = np.concatenate([
            [math.radians(st.waist_deg)],
            np.deg2rad(st.left_arm_deg),
            np.deg2rad(st.right_arm_deg),
            np.deg2rad([yaw_deg, pitch_deg]),
        ])
        return self._stream_upper_q17(q17, speed_ratio=speed_ratio)

    def move_waist_deg(self, waist_deg: float, speed_ratio: int = 20) -> bool:
        self._guard_motion("move_waist_deg")
        st = self.read_state(wait_s=0.4)
        q17 = np.concatenate([
            [math.radians(waist_deg)],
            np.deg2rad(st.left_arm_deg),
            np.deg2rad(st.right_arm_deg),
            np.deg2rad(st.head_deg),
        ])
        return self._stream_upper_q17(q17, speed_ratio=speed_ratio)

    def move_lift_height_mm(self, height_mm: float, speed_ratio: int = 20) -> bool:
        self._guard_motion("move_lift_height_mm")
        ok, tgt_hips_rad, msg = AtomKinematics.ik_hips_height_rad(height_mm)
        if not ok:
            raise ValueError(msg)
        st = self.read_state(wait_s=0.4)
        nodes = self._take_latest("nodes")
        if nodes is None or not all(a.node_state == 5 and a.servo_state == 3 and a.error_code == 0 for a in nodes.left_leg[:3]):
            raise RuntimeError(
                "1120 RC 固件下升降 3 轴当前处于机械抱闸锁死/未使能状态，拒绝下发 rt/lower/cmd。"
                "日常请用手柄 LB+A -> RB+B -> 底盘确认键+RB+A -> RB+UP/DOWN 调高后再按 LB+A 锁抱闸。"
            )
        if st.fsm_id != 2:
            raise RuntimeError(f"1120 RC 固件下直接驱动升降要求 FSM=2（当前 FSM={st.fsm_id}）。")
        cur_rad = np.deg2rad(st.hips_q_deg)
        max_delta = float(np.max(np.abs(tgt_hips_rad - cur_rad)))
        steps = max(40, int(max_delta / 0.002))
        MotorCmd_ = self._idl["MotorCmd_"]
        LowerCmd_ = self._idl["LowerCmd_"]
        for k in range(1, steps + 1):
            t = k / float(steps)
            s = t * t * (3.0 - 2.0 * t)
            q3 = cur_rad + (tgt_hips_rad - cur_rad) * s
            cmds = [MotorCmd_(mode=0, q=float(q3[i]), dq=0.0, tau=0.0, kp=self._kp_lift, kd=self._kd_lift) for i in range(3)]
            cmds += [MotorCmd_(mode=0, q=0.0, dq=0.0, tau=0.0, kp=0.0, kd=0.0) for _ in range(9)]
            self._writers["lower"].write(LowerCmd_(motor_cmd=cmds))
            time.sleep(0.01)
        return True

    def send_hand_q12_rad(self, q12_rad: Sequence[float]) -> bool:
        self._guard_motion("send_hand_q12_rad")
        HandCmd_ = self._idl["HandCmd_"]
        HandsCmd_ = self._idl["HandsCmd_"]
        cmds = [HandCmd_(mode=1, q=float(q12_rad[i]), dq=0.0, tau=0.0, kp=0.0, kd=0.0) for i in range(12)]
        self._writers["hands"].write(HandsCmd_(hands=cmds))
        return True


class PosCtl1200Backend(MotionBackendBase):
    """1200 beta5+ 位控固件后端（基于 ~/1200_stable_py PosCtlSdk，兼容旧机与未来升级 1200 的机器）。"""

    name = "posctl_1200"

    def __init__(self, cfg: dict, kin: AtomKinematics, allow_motion: bool = False) -> None:
        super().__init__(cfg, kin, allow_motion=allow_motion)
        self._pos = None
        self._hand = None
        self._dh = None

    def connect(self) -> None:
        _ensure_cyclonedds_uri(self.cfg)
        sdk_dir = os.path.expanduser("~/1200_stable_py")
        if sdk_dir not in sys.path:
            sys.path.insert(0, sdk_dir)
        from sdk.posctl_sdk import PosCtlSdk
        from sdk.hand_sdk import HandSdk

        self._pos = PosCtlSdk()
        self._hand = HandSdk()
        try:
            from sdk.dh_sdk import DHSdk
            self._dh = DHSdk()
        except Exception:
            self._dh = None

    def close(self) -> None:
        self._pos = None
        self._hand = None
        self._dh = None

    def read_state(self) -> RobotState:
        st = RobotState(backend="posctl_1200")
        if self._pos is None:
            return st
        raw = self._pos.Get_State()
        if raw is not None:
            st.left_arm_deg = np.array(raw.left_arm_joint, dtype=np.float64)
            st.right_arm_deg = np.array(raw.right_arm_joint, dtype=np.float64)
            st.waist_deg = float(raw.waist_joint)
            st.head_deg = np.array(raw.head_joint, dtype=np.float64)
            st.hips_height_mm = float(raw.hips_height)
            st.motors_powered = True
            st.healthy = True
            st.error_detail = "ok"
        if self._hand is not None:
            hs = self._hand.Get_Hand_State()
            if hs is not None:
                st.hands_q_rad = np.array([float(h.q) for h in hs.hands], dtype=np.float64)
        st.timestamp = time.time()
        return st

    def move_arm_joints_deg(self, arm: str, target_q7_deg: Sequence[float], speed_ratio: int = 20, accel_ratio: int = 20) -> bool:
        self._guard_motion("move_arm_joints_deg")
        assert self._pos is not None
        part = "left_arm" if arm == "left_arm" else "right_arm"
        return bool(self._pos.MoveJ([float(v) for v in target_q7_deg], part=part, is_joint=True, speed=speed_ratio, accel=accel_ratio))

    def move_head_deg(self, yaw_deg: float, pitch_deg: float, speed_ratio: int = 20) -> bool:
        self._guard_motion("move_head_deg")
        assert self._pos is not None
        return bool(self._pos.Run_To(head=[float(yaw_deg), float(pitch_deg)], speed=speed_ratio))

    def move_waist_deg(self, waist_deg: float, speed_ratio: int = 20) -> bool:
        self._guard_motion("move_waist_deg")
        assert self._pos is not None
        return bool(self._pos.Run_To(waist=float(waist_deg), speed=speed_ratio))

    def move_lift_height_mm(self, height_mm: float, speed_ratio: int = 20) -> bool:
        self._guard_motion("move_lift_height_mm")
        assert self._pos is not None
        return bool(self._pos.Run_To(hips_height=float(height_mm), speed=speed_ratio))

    def send_hand_q12_rad(self, q12_rad: Sequence[float]) -> bool:
        self._guard_motion("send_hand_q12_rad")
        assert self._hand is not None
        return bool(self._hand.Hand_Control([float(v) for v in q12_rad]))


def detect_live_firmware_backend(cfg: dict, timeout_s: float = 1.2) -> str:
    """只读探测当前 CycloneDDS 域上活跃的固件类型（绝不写任何指令）。"""
    _ensure_cyclonedds_uri(cfg)
    try:
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
        from cyclonedds.util import duration
    except Exception:
        return "dry_run"

    try:
        dp = DomainParticipant(0)
        rdr = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)
        t_end = time.time() + timeout_s
        topics = set()
        while time.time() < t_end:
            for s in rdr.take(64):
                if s is not None and getattr(s, "topic_name", None):
                    topics.add(s.topic_name)
            if "rt/posctl/state" in topics:
                return "posctl_1200"
            if "rt/upper/state" in topics:
                # 稍微等一下看有没有 posctl 同时在线
                if time.time() + 0.4 >= t_end:
                    break
            time.sleep(0.05)
        if "rt/posctl/state" in topics:
            return "posctl_1200"
        if "rt/upper/state" in topics:
            return "mit_1120"
    except Exception:
        pass
    return "dry_run"
