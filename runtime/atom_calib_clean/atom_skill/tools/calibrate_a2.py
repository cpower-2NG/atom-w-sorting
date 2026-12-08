"""Read-only interactive calibration suite for Dobot Atom-W (Route A2).

STRICT SAFETY GUARANTEE:
  This module NEVER creates any DDS DataWriter and NEVER sends motor/FSM commands.
  Use any official controller (robot_control_new.py drag/jog, DobotEX, joystick)
  to position the robot while this tool passively reads `rt/upper/state`,
  `rt/lower/state`, `rt/main/nodes/state`, and D455 RGB-D frames.

Subcommands:
  check            Read-only hardware health check (DDS + motors + RealSense)
  capture-handeye  Step 1: live Web UI to capture 12-16 ArUco-on-hand frames
  solve-handeye    Offline/batch solver for a captured hand-eye session
  capture-tcp      Step 2 (Route A2): live Web UI to back-solve palm TCP from real bottles
  solve-tcp        Offline/batch solver for saved bottle TCP samples
  verify           Live Web UI comparing visual bottle center vs FK palm TCP (+ lift check)

Example:
  python -m atom_skill.tools.calibrate_a2 check
  python -m atom_skill.tools.calibrate_a2 capture-handeye --arm left --session ~/calib_runs/run1 --port 8898
  python -m atom_skill.tools.calibrate_a2 capture-tcp --arm left --session ~/calib_runs/run1 --port 8898
  python -m atom_skill.tools.calibrate_a2 verify --arm left --port 8898
"""

from __future__ import annotations

import argparse
from collections import deque
import datetime as dt
import json
import math
import os
import sys
import threading
import time
from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple
from urllib.parse import urlparse

import cv2
import numpy as np

from ..config_loader import (
    DEFAULT_CALIBRATION_PATH,
    CalibrationConfig,
    invert_transform,
    load_calibration,
    pose6_mm_deg_to_transform,
    transform_to_pose6_mm_deg,
)
from ..kinematics import AtomKinematics
from .calib_solver import (
    BoardDetection,
    BoardSpec,
    BottleTcpSample,
    HandEyeResult,
    PalmTcpResult,
    bottle_axis_from_base_click,
    bottle_axis_from_depth,
    detect_board_corners,
    estimate_board_pose_pnp,
    evaluate_pose_excitation,
    pixel_depth_to_cam_point_m,
    robust_patch_depth_m,
    rot_err_deg,
    solve_eye_to_hand_a2,
    solve_palm_tcp_a2,
    surface_point_to_bottle_axis_base_m,
    update_calibration_yaml,
)


# ------------------------------------------------------------------------------
# Read-only CycloneDDS reader (ZERO DataWriters)
# ------------------------------------------------------------------------------

@dataclass
class LiveRobotSnapshot:
    connected: bool
    age_s: float
    robot_type: str
    fsm_id: int
    powered: bool
    power_reason: str
    stationary: bool
    max_dq_rad_s: float
    q_jitter_deg: float
    waist_q_deg: float
    left_q_deg: List[float]
    right_q_deg: List[float]
    head_q_deg: List[float]
    hips_q_deg: List[float]
    hips_height_mm: float
    hand_right_q_rad: List[float]
    hand_left_q_rad: List[float]
    bus_voltages: Dict[str, int]
    timestamp: float


def fsm_label(fsm_id: int) -> str:
    return {
        0: "0 (零力矩)",
        1: "1 (阻尼抱闸-安全)",
        2: "2 (调试模式-注意下肢!)",
        3: "3 (诊断模式)",
        100: "100 (预备站立)",
        101: "101 (下蹲)",
        301: "301 (行走)",
    }.get(int(fsm_id), f"{fsm_id}")


def fsm_label_ascii(fsm_id: int) -> str:
    """ASCII-only label for OpenCV image overlays (cv2.putText cannot render CJK)."""
    return {
        0: "FSM=0 ZERO-TORQUE (arms flop, no damping)",
        1: "FSM=1 DAMPING (upper damped, lower braked) - SAFE",
        2: "FSM=2 DEBUG (lower limb at risk!)",
        3: "FSM=3 DIAGNOSTIC",
    }.get(int(fsm_id), f"FSM={fsm_id}")


def _ensure_dds_env(dds_xml: Optional[str], idl_pkg_dir: Optional[str]) -> None:
    if not (os.environ.get("CYCLONEDDS_URI") or "").strip():
        candidates = []
        if dds_xml:
            candidates.append(Path(dds_xml))
        candidates.extend(
            [
                Path.home() / "atom_calib_clean" / "config" / "cyclonedds.xml",
                Path.home() / "Atom" / "robot_dds-develop_new" / "robot_dds-develop" / "cyclonedds.xml",
            ]
        )
        for p in candidates:
            if p.is_file():
                os.environ["CYCLONEDDS_URI"] = f"file://{p.resolve()}"
                break

    if idl_pkg_dir:
        p = str(Path(idl_pkg_dir).resolve())
        if p not in sys.path:
            sys.path.insert(0, p)
    else:
        for cand in (
            Path.home() / "atom_calib_clean" / "idl_pkg",
            Path.home() / "Atom" / "robot_dds-develop_new" / "robot_dds-develop" / "py_viewer" / "atom" / "robot_control_dds",
        ):
            if (cand / "dobot_atom").is_dir():
                s = str(cand.resolve())
                if s not in sys.path:
                    sys.path.insert(0, s)
                break


class ReadOnlyAtomDDS:
    """Strictly passive CycloneDDS subscriber for ATOM-W state topics."""

    def __init__(
        self,
        *,
        domain_id: int = 0,
        dds_xml: Optional[str] = None,
        idl_pkg_dir: Optional[str] = None,
    ) -> None:
        _ensure_dds_env(dds_xml, idl_pkg_dir)
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.sub import DataReader
        from cyclonedds.topic import Topic
        from dobot_atom.msg import dds_

        self._dp = DomainParticipant(int(domain_id))
        self._r_up = DataReader(self._dp, Topic(self._dp, "rt/upper/state", dds_.UpperState_))
        self._r_lo = DataReader(self._dp, Topic(self._dp, "rt/lower/state", dds_.LowerState_))
        self._r_ha = DataReader(self._dp, Topic(self._dp, "rt/hands/state", dds_.HandsState_))
        self._r_mn = DataReader(self._dp, Topic(self._dp, "rt/main/nodes/state", dds_.MainNodesState_))

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._last_up = None
        self._last_lo = None
        self._last_ha = None
        self._last_mn = None
        self._last_up_ts = 0.0
        self._q_hist: deque[Tuple[float, np.ndarray]] = deque(maxlen=64)
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()

    def _poll_loop(self) -> None:
        while not self._stop.is_set():
            try:
                ups = self._r_up.read(N=32)
                los = self._r_lo.read(N=32)
                has = self._r_ha.read(N=32)
                mns = self._r_mn.read(N=16)
                now = time.time()
                with self._lock:
                    if ups:
                        self._last_up = ups[-1]
                        self._last_up_ts = now
                        q_arr = np.array([math.degrees(float(m.q)) for m in ups[-1].motor_state], dtype=np.float64)
                        self._q_hist.append((now, q_arr))
                    if los:
                        self._last_lo = los[-1]
                    if has:
                        self._last_ha = has[-1]
                    if mns:
                        self._last_mn = mns[-1]
            except Exception:
                pass
            time.sleep(0.02)

    def close(self) -> None:
        self._stop.set()

    def snapshot(self) -> LiveRobotSnapshot:
        now = time.time()
        with self._lock:
            up = self._last_up
            lo = self._last_lo
            ha = self._last_ha
            mn = self._last_mn
            up_ts = self._last_up_ts
            hist = list(self._q_hist)

        if up is None or (now - up_ts) > 3.0:
            return LiveRobotSnapshot(
                connected=False,
                age_s=(now - up_ts) if up_ts > 0 else float("inf"),
                robot_type="DISCONNECTED",
                fsm_id=-1,
                powered=False,
                power_reason="未收到 rt/upper/state（检查 PC1 运控是否启动与 enp111s0 连通性）",
                stationary=False,
                max_dq_rad_s=0.0,
                q_jitter_deg=999.0,
                waist_q_deg=0.0,
                left_q_deg=[0.0] * 7,
                right_q_deg=[0.0] * 7,
                head_q_deg=[0.0, 0.0],
                hips_q_deg=[0.0, 0.0, 0.0],
                hips_height_mm=0.0,
                hand_right_q_rad=[0.0] * 6,
                hand_left_q_rad=[0.0] * 6,
                bus_voltages={},
                timestamp=now,
            )

        rt_raw = getattr(up, "robot_type", "")
        rt_str = "".join(rt_raw).rstrip("\x00").strip() if isinstance(rt_raw, (list, tuple)) else str(rt_raw)
        qs_deg = [math.degrees(float(m.q)) for m in up.motor_state]
        dqs = [abs(float(m.dq)) for m in up.motor_state]
        waist_deg = qs_deg[0]
        left_deg = qs_deg[1:8]
        right_deg = qs_deg[8:15]
        head_deg = qs_deg[15:17]

        hips_deg = [0.0, 0.0, 0.0]
        hips_h = 0.0
        if lo is not None and len(lo.motor_state) >= 3:
            hips_deg = [math.degrees(float(lo.motor_state[i].q)) for i in range(3)]
            hips_h = AtomKinematics.hips_height_mm(hips_deg)

        hand_r = [float(ha.hands[i].q) for i in range(6)] if ha is not None else [0.0] * 6
        hand_l = [float(ha.hands[i].q) for i in range(6, 12)] if ha is not None else [0.0] * 6

        volts = {
            "waist": int(up.motor_state[0].bus_voltage),
            "left_arm_min": min(int(up.motor_state[i].bus_voltage) for i in range(1, 8)),
            "right_arm_min": min(int(up.motor_state[i].bus_voltage) for i in range(8, 15)),
            "head_min": min(int(up.motor_state[i].bus_voltage) for i in range(15, 17)),
        }

        # Power / encoder sanity check (prevents capturing unpowered zero-offset garbage!)
        arm_abs_max = max(abs(v) for v in left_deg + right_deg)
        head_abs_max = max(abs(v) for v in head_deg)
        any_q_raw_nonzero = any(abs(float(m.q_raw)) > 1e-6 for m in up.motor_state)
        powered = True
        reason = "OK"
        if volts["left_arm_min"] == 0 and volts["right_arm_min"] == 0 and not any_q_raw_nonzero:
            powered = False
            reason = "伺服总线未上电 (bus_voltage=0, q_raw=0)，当前关节角为无效默认偏置！"
        elif arm_abs_max > 210.0 or head_abs_max > 110.0 or abs(waist_deg) > 190.0:
            powered = False
            reason = f"关节角超出合理物理范围 (arm_max={arm_abs_max:.1f}°, head_max={head_abs_max:.1f}°)，请检查上电/归零状态"

        # Windowed angle stability (0.30s) is far more robust than noisy velocity differentiation in damping mode
        recent = [q for (ts, q) in hist if (now - ts) <= 0.35]
        if len(recent) >= 3:
            mat = np.vstack(recent)
            q_jitter = float(np.max(np.ptp(mat, axis=0)))
        else:
            q_jitter = 0.0

        max_dq = max(dqs[0:17]) if powered else 999.0
        stationary = powered and (q_jitter <= 0.65) and (max_dq < 0.12)
        if mn is not None and powered:
            pass

        return LiveRobotSnapshot(
            connected=True,
            age_s=now - up_ts,
            robot_type=rt_str,
            fsm_id=int(up.fsm_id),
            powered=powered,
            power_reason=reason,
            stationary=stationary,
            max_dq_rad_s=max_dq,
            q_jitter_deg=q_jitter,
            waist_q_deg=waist_deg,
            left_q_deg=left_deg,
            right_q_deg=right_deg,
            head_q_deg=head_deg,
            hips_q_deg=hips_deg,
            hips_height_mm=hips_h,
            hand_right_q_rad=hand_r,
            hand_left_q_rad=hand_l,
            bus_voltages=volts,
            timestamp=now,
        )


# ------------------------------------------------------------------------------
# RealSense D455 Camera Wrapper (auto-serial discovery + factory intrinsics)
# ------------------------------------------------------------------------------

class D455Camera:
    """Thread-safe RealSense D455 reader with optional aligned depth."""

    def __init__(
        self,
        *,
        serial: Optional[str] = None,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        enable_depth: bool = False,
    ) -> None:
        import pyrealsense2 as rs

        self._rs = rs
        ctx = rs.context()
        devs = list(ctx.query_devices())
        target_sn = serial
        if not target_sn:
            for d in devs:
                name = d.get_info(rs.camera_info.name)
                if "D455" in name or "455" in name:
                    target_sn = d.get_info(rs.camera_info.serial_number)
                    break
        if not target_sn:
            found = [(d.get_info(rs.camera_info.name), d.get_info(rs.camera_info.serial_number)) for d in devs]
            raise RuntimeError(f"未检测到 RealSense D455 相机，当前可见设备: {found}")

        self.serial = target_sn
        self.width = int(width)
        self.height = int(height)
        self.enable_depth = bool(enable_depth)
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(self.serial)
        cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, int(fps))
        if self.enable_depth:
            # 848x480 depth is optimal for D455 Min-Z (~0.45m) and aligns cleanly to 1280x720 RGB
            cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, int(fps))

        try:
            self.profile = self.pipe.start(cfg)
        except Exception as exc:
            raise RuntimeError(
                f"打开 D455 (SN={self.serial}) 失败: {exc}\n"
                f"提示：如果 PC2 上正在运行 web_studio6.py，它会独占 D455；请先暂停它再运行标定采集。"
            ) from exc

        self.align = rs.align(rs.stream.color) if self.enable_depth else None
        color_prof = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_prof.get_intrinsics()
        self.K = np.array(
            [[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        self.dist = np.array(list(intr.coeffs)[:5], dtype=np.float64)
        self.depth_scale = (
            float(self.profile.get_device().first_depth_sensor().get_depth_scale())
            if self.enable_depth
            else 0.001
        )

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest_bgr: Optional[np.ndarray] = None
        self._latest_depth_m: Optional[np.ndarray] = None
        self._latest_ts = 0.0
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                frames = self.pipe.wait_for_frames(timeout_ms=2000)
                if self.align is not None:
                    frames = self.align.process(frames)
                cf = frames.get_color_frame()
                if not cf:
                    continue
                bgr = np.asanyarray(cf.get_data()).copy()
                depth_m = None
                if self.enable_depth:
                    df = frames.get_depth_frame()
                    if df:
                        depth_m = np.asanyarray(df.get_data()).astype(np.float32) * self.depth_scale
                with self._lock:
                    self._latest_bgr = bgr
                    self._latest_depth_m = depth_m
                    self._latest_ts = time.time()
            except Exception:
                time.sleep(0.05)

    def get_latest(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], float]:
        with self._lock:
            bgr = None if self._latest_bgr is None else self._latest_bgr.copy()
            dep = None if self._latest_depth_m is None else self._latest_depth_m.copy()
            return bgr, dep, self._latest_ts

    def close(self) -> None:
        self._stop.set()
        try:
            self.pipe.stop()
        except Exception:
            pass


# ------------------------------------------------------------------------------
# Drawing helpers for live preview overlays
# ------------------------------------------------------------------------------

# ------------------------------------------------------------------------------
# Subcommand 1: Read-only hardware check
# ------------------------------------------------------------------------------

def cmd_check(args: argparse.Namespace) -> int:
    print("=== [ATOM-W A2 Calibration Read-Only Hardware Check] ===")
    # 1. RealSense passive enum
    try:
        import pyrealsense2 as rs

        devs = list(rs.context().query_devices())
        print(f"RealSense devices ({len(devs)}):")
        for d in devs:
            print(f"  - {d.get_info(rs.camera_info.name)}  SN={d.get_info(rs.camera_info.serial_number)}")
    except Exception as e:
        print(f"RealSense enum ERROR: {e}")

    # 2. Passive DDS listen
    try:
        dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
        time.sleep(1.5)
        st = dds.snapshot()
        dds.close()
    except Exception as e:
        print(f"DDS init ERROR: {e}")
        return 1

    if not st.connected:
        print(f"DDS status: DISCONNECTED ({st.power_reason})")
        return 2

    kin = AtomKinematics()
    print(f"DDS status: CONNECTED | robot_type={st.robot_type!r} | FSM={fsm_label(st.fsm_id)}")
    print(f"Motor power: {'OK' if st.powered else 'NOT READY'} ({st.power_reason}) | voltages={st.bus_voltages}")
    print(f"Stationary : {st.stationary} (0.35s jitter={st.q_jitter_deg:.2f}°, max |dq|={st.max_dq_rad_s:.4f} rad/s)")
    print(f"  waist_q_deg = {st.waist_q_deg:.2f}")
    print(f"  head_q_deg  = {[round(v, 2) for v in st.head_q_deg]}")
    print(f"  hips_q_deg  = {[round(v, 2) for v in st.hips_q_deg]} -> hips_height={st.hips_height_mm:.1f} mm")
    print(f"  left_q_deg  = {[round(v, 2) for v in st.left_q_deg]}")
    print(f"  right_q_deg = {[round(v, 2) for v in st.right_q_deg]}")
    print(f"  hand_left_q = {[round(v, 3) for v in st.hand_left_q_rad]} rad")
    print(f"  hand_right_q= {[round(v, 3) for v in st.hand_right_q_rad]} rad")
    if st.powered:
        lp = kin.fk_pose("left", st.left_q_deg, waist_yaw_deg=st.waist_q_deg, use_tcp=False)
        rp = kin.fk_pose("right", st.right_q_deg, waist_yaw_deg=st.waist_q_deg, use_tcp=False)
        print(f"  FK left_wrist  (mm,deg) = {[round(v, 1) for v in lp]}")
        print(f"  FK right_wrist (mm,deg) = {[round(v, 1) for v in rp]}")
    return 0


# ------------------------------------------------------------------------------
# Subcommand 2 & 3: Step 1 Eye-to-Hand (capture-handeye + solve-handeye)
# ------------------------------------------------------------------------------

def _load_handeye_session(
    session_dir: Path,
    override_marker_mm: Optional[float] = None,
    override_sep_mm: Optional[float] = None,
) -> Tuple[
    Dict[str, Any],
    BoardSpec,
    np.ndarray,
    np.ndarray,
    List[np.ndarray],
    List[BoardDetection],
    List[str],
    List[np.ndarray],
]:
    """Load a Step-1 session.

    Returns `(meta, board, K, dist, T_base_wrist_list, detections, names, T_base_hp_list)` where the
    last entry holds, per frame, the base->head_pitch_link transform built from that frame's
    *measured* waist/head angles (feeds `solve_eye_to_hand_a2(T_base_hp_list=...)`).
    """
    meta_path = session_dir / "handeye_meta.json"
    if not meta_path.is_file():
        raise FileNotFoundError(f"找不到 {meta_path}")
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    board = BoardSpec.from_dict(meta["board"])
    if override_marker_mm is not None:
        board = BoardSpec(
            dict_name=board.dict_name,
            marker_ids=board.marker_ids,
            marker_size_mm=float(override_marker_mm),
            separation_mm=float(override_sep_mm if override_sep_mm is not None else board.separation_mm),
        )
    elif override_sep_mm is not None:
        board = BoardSpec(
            dict_name=board.dict_name,
            marker_ids=board.marker_ids,
            marker_size_mm=board.marker_size_mm,
            separation_mm=float(override_sep_mm),
        )

    K = np.array(meta["camera"]["K"], dtype=np.float64)
    dist = np.array(meta["camera"]["dist"], dtype=np.float64)
    arm = meta["arm"]
    link = str(meta.get("link", "wrist"))
    kin = AtomKinematics()

    frames_dir = session_dir / "handeye_frames"
    json_files = sorted(frames_dir.glob("frame_*.json"))
    if not json_files:
        raise RuntimeError(f"{frames_dir} 中没有任何采集帧")

    T_bws: List[np.ndarray] = []
    dets: List[BoardDetection] = []
    names: List[str] = []
    T_hps: List[np.ndarray] = []
    for jf in json_files:
        rec = json.loads(jf.read_text(encoding="utf-8"))
        img_path = frames_dir / rec["image_file"]
        bgr = cv2.imread(str(img_path))
        if bgr is None:
            raise RuntimeError(f"无法读取图像 {img_path}")
        det = detect_board_corners(bgr, board, refine_subpix=True)
        q_arm = rec[f"{arm}_q_deg"]
        waist = float(rec["waist_q_deg"])
        head = [float(v) for v in rec.get("head_q_deg", meta["obs_head_q_deg"])]
        T_bw = fk_marker_link(kin, arm, q_arm, waist, link)
        T_bws.append(T_bw)
        dets.append(det)
        names.append(jf.stem)
        T_hps.append(kin.T_waist_head_pitch(waist, head))
    return meta, board, K, dist, T_bws, dets, names, T_hps


def _format_handeye_summary(res: HandEyeResult, frame_names: Sequence[str]) -> str:
    lines = [
        f"================ Step 1 手眼标定结果 [{res.verdict}] ================",
        f"  判定原因       : {'; '.join(res.verdict_reasons)}",
        f"  有效帧/总帧数  : {len(res.used_indices)} / {len(frame_names)} (剔除: {[frame_names[i] for i in res.dropped_indices]})",
        f"  初值方法       : {res.init_method} (初值重投影 {res.init_reproj_px:.2f} px -> BA后 {res.reproj_rmse_px:.3f} px)",
        f"  旋转轴激励(deg): {tuple(round(v, 1) for v in res.excitation.axis_spread_deg)} | 最大转角={res.excitation.max_rot_deg:.1f}°",
        f"  帧间一致性     : 平移 RMS={res.consistency_trans_std_mm:.2f} mm (max {res.consistency_trans_max_mm:.2f} mm) | 旋转 RMS={res.consistency_rot_std_deg:.2f}°",
        f"  锁定观察位     : waist={res.obs_waist_yaw_deg:.2f}°, head={[round(v, 2) for v in res.obs_head_q_deg]}°",
        f"  反解安装位姿   : mount_in_head_pitch xyz_m={[round(v, 5) for v in res.mount_in_head_pitch_xyz_m]}",
        f"                   mount_in_head_pitch rpy_deg={[round(v, 3) for v in res.mount_in_head_pitch_rpy_deg]}",
        f"  T_wrist_marker : pose6(mm,deg)={[round(v, 2) for v in transform_to_pose6_mm_deg(res.T_wrist_marker)]}",
        "  各帧重投影误差 :",
    ]
    for idx, err in zip(res.used_indices, res.per_frame_reproj_px):
        lines.append(f"    {frame_names[idx]}: {err:.3f} px")
    return "\n".join(lines)


def cmd_solve_handeye(args: argparse.Namespace) -> int:
    session_dir = Path(args.session)
    meta, board, K, dist, T_bws, dets, names, T_hps = _load_handeye_session(
        session_dir,
        override_marker_mm=args.marker_mm,
        override_sep_mm=args.sep_mm,
    )
    kin = AtomKinematics()
    res = solve_eye_to_hand_a2(
        kin,
        T_bws,
        dets,
        K,
        dist,
        obs_waist_yaw_deg=float(meta["obs_waist_q_deg"]),
        obs_head_q_deg=meta["obs_head_q_deg"],
        trim_outliers=not args.no_trim,
        rot_target=rot_target_for(meta.get("link")),
        T_base_hp_list=T_hps,
    )
    print(_format_handeye_summary(res, names))

    # Save solved artifact inside session dir
    out_json = session_dir / "handeye_result.json"
    out_json.write_text(
        json.dumps(
            {
                "verdict": res.verdict,
                "verdict_reasons": res.verdict_reasons,
                "board": board.to_dict(),
                "d455_serial": meta["camera"]["serial"],
                "obs_waist_q_deg": res.obs_waist_yaw_deg,
                "obs_head_q_deg": list(res.obs_head_q_deg),
                "reproj_rmse_px": res.reproj_rmse_px,
                "consistency_trans_std_mm": res.consistency_trans_std_mm,
                "consistency_rot_std_deg": res.consistency_rot_std_deg,
                "mount_in_head_pitch_xyz_m": list(res.mount_in_head_pitch_xyz_m),
                "mount_in_head_pitch_rpy_deg": list(res.mount_in_head_pitch_rpy_deg),
                "T_base_cam": res.T_base_cam.tolist(),
                "T_wrist_marker": res.T_wrist_marker.tolist(),
            },
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )
    print(f"已保存求解报告: {out_json}")

    if args.write_yaml:
        if res.verdict == "FAIL" and not args.force:
            print("判定为 FAIL，拒绝写入 YAML（如确需强制写入请加 --force）。")
            return 2
        update_calibration_yaml(
            args.write_yaml,
            handeye=res,
            d455_serial=meta["camera"]["serial"],
        )
        print(f"已更新配置文件: {args.write_yaml}（原文件已备份为 .bak）")
    return 0


def is_novel_pose(
    T_cand: np.ndarray,
    existing: Sequence[np.ndarray],
    *,
    min_rot_deg: float = 12.0,
    min_trans_mm: float = 45.0,
) -> bool:
    """Return True if T_cand differs enough from all previously captured wrist poses."""
    if not existing:
        return True
    for T_prev in existing:
        d_rot = rot_err_deg(T_cand[:3, :3], T_prev[:3, :3])
        d_trans_mm = float(np.linalg.norm(T_cand[:3, 3] - T_prev[:3, 3]) * 1000.0)
        if d_rot < min_rot_deg and d_trans_mm < min_trans_mm:
            return False
    return True


# Rigid link the marker board is mounted on -> FK chain index (see AtomKinematics.fk_matrix)
LINK_INDEX = {"wrist": 7, "elbow_roll": 5, "forearm": 4}
ROT_TARGET = {"wrist": "手腕", "elbow_roll": "小臂与手腕", "forearm": "整条小臂(肩/肘)"}


def rot_target_for(link: Optional[str]) -> str:
    return ROT_TARGET.get(link or "wrist", "手腕")


def fk_marker_link(kin: AtomKinematics, arm: str, q_deg: Sequence[float], waist_yaw_deg: float, link: str) -> np.ndarray:
    """Pose of the link the marker is rigidly attached to (waist_pitch_Link frame, meters)."""
    if link not in LINK_INDEX:
        raise ValueError(f"Unknown link {link!r}; expected one of {sorted(LINK_INDEX)}")
    return kin.fk_matrix(arm, q_deg, waist_yaw_deg=waist_yaw_deg, use_tcp=False, link_index=LINK_INDEX[link])


def hp_wrist_T(
    kin: AtomKinematics,
    arm: str,
    q_deg: Sequence[float],
    waist_yaw_deg: float,
    head_q_deg: Sequence[float],
    link: str,
) -> np.ndarray:
    """Marker-link pose expressed in the head_pitch_link frame from the measured waist/head angles.

    The camera is rigid on the head, so hand-eye data must be compared wrist-vs-head: with the
    damped waist being dragged while posing the arm by hand this stays exact, whereas a
    base-frame pose silently assumes the waist never moved.
    """
    T_base_hp = kin.T_waist_head_pitch(waist_yaw_deg, head_q_deg)
    return invert_transform(T_base_hp) @ fk_marker_link(kin, arm, q_deg, waist_yaw_deg, link)


def draw_board_overlay(
    bgr: np.ndarray,
    det: BoardDetection,
    K: np.ndarray,
    dist: np.ndarray,
    *,
    status_lines: Sequence[str] = (),
    n_total: Optional[int] = None,
) -> np.ndarray:
    """Draw detected markers; the pose axes are only drawn when the whole board is visible.

    With a partially seen board (e.g. 1-2 of 4 markers) the PnP pose is ill-conditioned and the
    axes would visibly jump around, which is misleading while posing the hand.
    """
    vis = bgr.copy()
    for mid, pts in det.corners_by_id.items():
        poly = pts.astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(vis, [poly], True, (0, 230, 80), 2, cv2.LINE_AA)
        c = np.mean(pts, axis=0).astype(int)
        cv2.putText(vis, f"ID:{mid}", (c[0] - 20, c[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

    complete = n_total is None or det.num_markers >= n_total
    if det.num_markers >= 1 and complete:
        ok, T_cm, err = estimate_board_pose_pnp(det, K, dist)
        if ok:
            rvec, _ = cv2.Rodrigues(T_cm[:3, :3])
            tvec = T_cm[:3, 3].reshape(3, 1)
            cv2.drawFrameAxes(vis, K, dist, rvec, tvec, 0.05, 3)
            z_mm = float(T_cm[2, 3]) * 1000.0
            cv2.putText(
                vis,
                f"Board {det.num_markers}/{n_total} | dist={z_mm:.0f}mm | PnP={err:.2f}px",
                (16, vis.shape[0] - 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 120),
                2,
                cv2.LINE_AA,
            )
    elif det.num_markers >= 1:
        cv2.putText(
            vis,
            f"Board PARTIAL {det.num_markers}/{n_total} (axes hidden until all markers are visible)",
            (16, vis.shape[0] - 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 200, 255),
            2,
            cv2.LINE_AA,
        )

    y = 28
    for line in status_lines:
        cv2.putText(vis, line, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(vis, line, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA)
        y += 26
    return vis


_HANDEYE_HTML = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>Atom-W Step1 贴码手眼标定 (A2 / 阻尼单人版)</title>
<style>
body{margin:0;font-family:system-ui,-apple-system,sans-serif;background:#11161d;color:#e6edf3;display:flex;height:100vh}
#left{flex:1;display:flex;align-items:center;justify-content:center;background:#0a0d12;padding:10px;transition:box-shadow .25s}
#left.flash{box-shadow:inset 0 0 0 8px #3fb950}
#left img{max-width:100%;max-height:100%;border:1px solid #30363d;border-radius:6px}
#right{width:400px;padding:14px;overflow-y:auto;border-left:1px solid #30363d;background:#161b22}
h2{margin:0 0 8px;font-size:17px}
.card{background:#0d1117;border:1px solid #30363d;border-radius:6px;padding:10px;margin-bottom:10px;font-size:13px;line-height:1.5}
.ok{color:#3fb950;font-weight:600}.warn{color:#d29922;font-weight:600}.err{color:#f85149;font-weight:600}
button{width:100%;padding:10px;margin:4px 0;border:none;border-radius:6px;font-size:14px;font-weight:600;cursor:pointer}
.b-pri{background:#238636;color:#fff}.b-sec{background:#1f6feb;color:#fff}.b-warn{background:#9e6a03;color:#fff}.b-del{background:#6e2c2c;color:#fff}.b-auto-on{background:#8957e5;color:#fff}.b-auto-off{background:#30363d;color:#e6edf3}
.row{display:flex;gap:6px}.row button{flex:1}
pre{white-space:pre-wrap;font-size:12px;margin:4px 0 0;color:#c9d1d9}
</style></head><body>
<div id="left"><img id="stream" src="/stream.mjpg"></div>
<div id="right">
  <h2>Step 1: 贴码手眼标定（只读 · 方案1阻尼态）</h2>
  <div class="card" id="status">连接中...</div>
  <div class="card">
    <button class="b-sec" onclick="post('/api/lock_obs')">1. 锁定当前头/腰为观察位</button>
    <button id="btnAuto" class="b-auto-off" onclick="toggleAuto()">2A. 开启「单人自动静止采集」(停稳0.8s自动拍)</button>
    <div class="row">
      <button class="b-pri" onclick="post('/api/capture')">2B. 立即采集 [空格]</button>
      <button class="b-pri" onclick="delayedCapture(3)">2C. 3秒延时采</button>
    </div>
    <button class="b-del" onclick="post('/api/undo')">撤销上一帧</button>
    <button class="b-warn" onclick="post('/api/solve')">3. 求解手眼外参</button>
    <button class="b-sec" onclick="post('/api/save_yaml')">4. 写入 robot_calibration.yaml</button>
  </div>
  <div class="card"><b>操作日志 / 求解结果</b><pre id="log">就绪（方案1阻尼抱闸态）。
单人操作推荐：先点「1. 锁定观察位」，再点「2A. 开启单人自动静止采集」——扶小臂摆出 12~16 个大角度（Pitch/Roll/Yaw ≥ ±30°）姿态，每摆稳停 1 秒听到「叮！」即自动入库，完全不用松手按键盘！</pre></div>
</div>
<script>
let audioCtx = null;
let lastBeepSeq = 0;
function beep(freq=880, dur=0.14){
  try{
    if(!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    const o = audioCtx.createOscillator(), g = audioCtx.createGain();
    o.frequency.value = freq; g.gain.value = 0.18;
    o.connect(g); g.connect(audioCtx.destination);
    o.start(); o.stop(audioCtx.currentTime + dur);
  }catch(e){}
}
function flashGreen(){
  const el = document.getElementById('left');
  el.classList.add('flash'); setTimeout(()=>el.classList.remove('flash'), 350);
}
async function post(url){
  const r = await fetch(url,{method:'POST'});
  const j = await r.json();
  document.getElementById('log').textContent = j.message || JSON.stringify(j,null,2);
  if(j.ok && url==='/api/capture'){ beep(1046, 0.16); flashGreen(); }
  refresh();
}
async function toggleAuto(){ beep(660, 0.08); await post('/api/toggle_auto'); }
function delayedCapture(sec){
  let left = sec;
  document.getElementById('log').textContent = `倒计时 ${left} 秒后自动采集，请扶稳手臂保持静止...`;
  beep(520, 0.08);
  const timer = setInterval(()=>{
    left -= 1;
    if(left > 0){
      document.getElementById('log').textContent = `倒计时 ${left} 秒后自动采集，请扶稳手臂保持静止...`;
      beep(520, 0.08);
    } else {
      clearInterval(timer);
      post('/api/capture');
    }
  }, 1000);
}
async function refresh(){
  try{
    const j = await (await fetch('/api/status')).json();
    const pCls = j.powered ? 'ok' : 'err';
    const fCls = j.fsm_id === 1 ? 'ok' : (j.fsm_id === 100 ? 'ok' : 'warn');
    const mCls = j.markers >= j.n_total ? 'ok' : (j.markers >= 1 ? 'warn' : 'err');
    const dCls = j.obs_locked ? 'ok' : 'err';
    const btn = document.getElementById('btnAuto');
    btn.className = j.auto_mode ? 'b-auto-on' : 'b-auto-off';
    btn.textContent = j.auto_mode ? '2A. [运行中] 单人自动静止采集 — 点击暂停' : '2A. 开启「单人自动静止采集」(停稳0.8s自动拍)';
    if(j.beep_seq > lastBeepSeq){
      lastBeepSeq = j.beep_seq;
      beep(1046, 0.18); flashGreen();
      if(j.last_auto_msg) document.getElementById('log').textContent = j.last_auto_msg;
    }
    document.getElementById('status').innerHTML =
      `臂侧: <b>${j.arm}</b> | 标定码装在: <b>${j.link_text}</b> | 机型: <b>${j.robot_type}</b> | 状态: <span class="${fCls}">${j.fsm_text}</span><br>`+
      `伺服上电: <span class="${pCls}">${j.powered ? '正常' : j.power_reason}</span><br>`+
      `静止检测: <span class="${j.stationary?'ok':'warn'}">${j.stationary?'静止':'运动中'}</span> (抖动=${j.q_jitter.toFixed(2)}°)<br>`+
      `当前头/腰: head=[${j.head_q.map(v=>v.toFixed(1)).join(', ')}]° waist=${j.waist_q.toFixed(1)}°<br>`+
      `观察位锁定: <span class="${dCls}">${j.obs_locked ? ('已锁 head=['+j.obs_head.map(v=>v.toFixed(1)).join(',')+']° waist='+j.obs_waist.toFixed(1)+'°') : '未锁定（请先点按钮1）'}</span> | 腰/头相对锁定位变化 <b>${j.obs_drift.toFixed(1)}°</b>（不影响：求解逐帧用实测角度）<br>`+
      `标定码检测: <span class="${mCls}">${j.markers}/${j.n_total} 枚</span> | 自动采集状态: <b>${j.auto_hint}</b><br>`+
      `已采帧数: <b>${j.count}</b> | 旋转轴激励: [${j.axis_spread.map(v=>v.toFixed(1)).join(', ')}]°<br>`+
      `激励提示: <span class="${j.exc_ok?'ok':'warn'}">${j.exc_hint}</span>`;
  }catch(e){}
}
document.addEventListener('keydown', e => { if(e.code==='Space'){ e.preventDefault(); post('/api/capture'); }});
setInterval(refresh, 350); refresh();
</script></body></html>"""


def cmd_capture_handeye(args: argparse.Namespace) -> int:
    session_dir = Path(args.session)
    frames_dir = session_dir / "handeye_frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    if len(args.ids) not in (1, 4):
        print(f"错误: --ids 需要 1 个 ID（单码）或 4 个 ID（2x2 板），当前 {args.ids}")
        return 2
    board = BoardSpec(
        dict_name=args.dict_name,
        marker_ids=tuple(args.ids),
        marker_size_mm=args.marker_mm,
        separation_mm=args.sep_mm if len(args.ids) == 4 else 0.0,
    )
    n_total = len(board.marker_ids)
    min_manual = min(2, n_total)
    link = args.link
    rot_target = rot_target_for(link)
    kin = AtomKinematics()
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    cam = D455Camera(serial=args.serial, width=1280, height=720, fps=30, enable_depth=False)

    state_lock = threading.Lock()
    obs_locked = False
    obs_waist = 0.0
    obs_head = [0.0, 34.0]
    captured_T_hp: List[np.ndarray] = []  # marker-link poses in the head_pitch frame (waist-drift proof)
    captured_files: List[Tuple[Path, Path]] = []
    last_result: Optional[HandEyeResult] = None
    auto_mode = False
    auto_hint = "关闭"
    beep_seq = 0
    last_auto_msg = ""
    stop_auto = threading.Event()
    max_obs_drift = float(args.max_obs_drift)

    # Resume existing frames in session if present (only when arm / link / board all match)
    meta_path = session_dir / "handeye_meta.json"
    if meta_path.is_file():
        old_meta = json.loads(meta_path.read_text(encoding="utf-8"))
        same_setup = (
            old_meta.get("arm") == args.arm
            and old_meta.get("link", "wrist") == link
            and BoardSpec.from_dict(old_meta["board"]) == board
        )
        if not same_setup:
            print(
                f"错误: 会话目录 {session_dir} 已存在不同配置的采集数据"
                f"(arm={old_meta.get('arm')} link={old_meta.get('link', 'wrist')} board={old_meta.get('board')})。\n"
                f"      为避免混入不一致数据，请换一个新的 --session 目录。"
            )
            cam.close()
            dds.close()
            return 2
        obs_locked = True
        obs_waist = float(old_meta["obs_waist_q_deg"])
        obs_head = [float(v) for v in old_meta["obs_head_q_deg"]]
        for jf in sorted(frames_dir.glob("frame_*.json")):
            rec = json.loads(jf.read_text(encoding="utf-8"))
            img_p = frames_dir / rec["image_file"]
            if img_p.is_file():
                captured_files.append((jf, img_p))
                captured_T_hp.append(
                    hp_wrist_T(
                        kin, args.arm, rec[f"{args.arm}_q_deg"], rec["waist_q_deg"], rec.get("head_q_deg", obs_head), link
                    )
                )
        if captured_files:
            print(f"续采: 已加载会话中的 {len(captured_files)} 帧（观察位与标定码配置一致）")

    def _save_meta() -> None:
        meta = {
            "arm": args.arm,
            "link": link,
            "created_at": dt.datetime.now().isoformat(timespec="seconds"),
            "obs_waist_q_deg": obs_waist,
            "obs_head_q_deg": obs_head,
            "board": board.to_dict(),
            "camera": {
                "model": "D455",
                "serial": cam.serial,
                "width": cam.width,
                "height": cam.height,
                "K": cam.K.tolist(),
                "dist": cam.dist.tolist(),
            },
        }
        meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")

    def _obs_drift(st: LiveRobotSnapshot) -> float:
        if not obs_locked:
            return 0.0
        return max(
            abs(st.waist_q_deg - obs_waist),
            abs(st.head_q_deg[0] - obs_head[0]),
            abs(st.head_q_deg[1] - obs_head[1]),
        )

    def _quick_consistency() -> str:
        """Fast incremental solve (>= 6 frames) to give immediate per-frame consistency feedback."""
        with state_lock:
            if len(captured_files) < 6:
                return ""
        try:
            meta, _, K_q, dist_q, T_bws_q, dets_q, _, T_hps_q = _load_handeye_session(session_dir)
            r = solve_eye_to_hand_a2(
                kin,
                T_bws_q,
                dets_q,
                K_q,
                dist_q,
                obs_waist_yaw_deg=float(meta["obs_waist_q_deg"]),
                obs_head_q_deg=meta["obs_head_q_deg"],
                trim_outliers=False,
                rot_target=rot_target_for(meta.get("link")),
                T_base_hp_list=T_hps_q,
            )
            flag = "OK" if r.consistency_trans_max_mm <= 6.0 else "有帧不一致，建议「撤销上一帧」重采"
            return (
                f"快速自检({len(T_bws_q)}帧): 重投影 {r.reproj_rmse_px:.2f} px | "
                f"码位姿帧间一致性 max {r.consistency_trans_max_mm:.1f} mm / RMS {r.consistency_trans_std_mm:.1f} mm -> {flag}"
            )
        except Exception as e:  # feedback only; never block capture
            return f"快速自检暂不可用: {e}"

    def _commit_capture(st: LiveRobotSnapshot, bgr: np.ndarray, det: BoardDetection, tag: str = "") -> Tuple[bool, str]:
        """Save one frame. `obs_*` is only the reference pose the solved `T_base_cam` is reported at;
        the solver consumes every frame's own measured waist/head angles, so a waist dragged along
        while posing is fine as long as the robot is still at the instant of capture."""
        nonlocal obs_locked, obs_waist, obs_head
        if st.fsm_id != 1 and not args.allow_any_fsm:
            return False, (
                f"当前状态机 FSM={fsm_label(st.fsm_id)}，不是阻尼态。"
                f"请先用遥控器 LB+A 进入阻尼状态（上肢有阻尼感、下肢自动抱闸）再采集；"
                f"如确需在其它状态采集请加 --allow-any-fsm。"
            )
        with state_lock:
            if not obs_locked:
                obs_locked = True
                obs_waist = st.waist_q_deg
                obs_head = list(st.head_q_deg)
            _save_meta()
            idx = len(captured_files) + 1
            while (frames_dir / f"frame_{idx:03d}.json").exists():
                idx += 1
            img_name = f"frame_{idx:03d}.png"
            img_p = frames_dir / img_name
            json_p = frames_dir / f"frame_{idx:03d}.json"
            cv2.imwrite(str(img_p), bgr)
            rec = {
                "index": idx,
                "timestamp": st.timestamp,
                "image_file": img_name,
                "detected_ids": det.detected_ids,
                "waist_q_deg": st.waist_q_deg,
                "head_q_deg": st.head_q_deg,
                "hips_q_deg": st.hips_q_deg,
                "hips_height_mm": st.hips_height_mm,
                "left_q_deg": st.left_q_deg,
                "right_q_deg": st.right_q_deg,
            }
            json_p.write_text(json.dumps(rec, indent=2), encoding="utf-8")
            captured_files.append((json_p, img_p))
            T_hp = hp_wrist_T(
                kin,
                args.arm,
                st.left_q_deg if args.arm == "left" else st.right_q_deg,
                st.waist_q_deg,
                st.head_q_deg,
                link,
            )
            captured_T_hp.append(T_hp)
            exc = evaluate_pose_excitation(captured_T_hp, rot_target=rot_target)
            cnt = len(captured_files)
        prefix = f"[{tag}] " if tag else ""
        return True, f"{prefix}已采集 {img_name}（{det.num_markers}/{n_total} 枚码）| 当前共 {cnt} 帧\n{exc.hint}"

    def _auto_capture_loop() -> None:
        nonlocal auto_hint, beep_seq, last_auto_msg
        stable_since: Optional[float] = None
        while not stop_auto.is_set():
            time.sleep(0.15)
            with state_lock:
                enabled = auto_mode
                locked = obs_locked
                existing = list(captured_T_hp)
            if not enabled:
                stable_since = None
                with state_lock:
                    auto_hint = "关闭"
                continue
            if not locked:
                stable_since = None
                with state_lock:
                    auto_hint = "请先点按钮1锁定观察位"
                continue
            st = dds.snapshot()
            bgr, _, _ = cam.get_latest()
            if bgr is None or (not st.powered and not args.allow_unpowered):
                stable_since = None
                with state_lock:
                    auto_hint = "等待上电与相机画面"
                continue
            if st.fsm_id != 1 and not args.allow_any_fsm:
                stable_since = None
                with state_lock:
                    auto_hint = f"需先进入阻尼态(FSM=1)，当前 FSM={fsm_label(st.fsm_id)}"
                continue
            if not st.stationary and not args.allow_unpowered:
                stable_since = None
                with state_lock:
                    auto_hint = "手臂移动中，请扶稳停顿..."
                continue
            det = detect_board_corners(bgr, board, refine_subpix=False)
            if det.num_markers < n_total:
                stable_since = None
                with state_lock:
                    auto_hint = f"等待标定码清晰入镜 ({det.num_markers}/{n_total}，自动模式需全部可见)"
                continue
            q_arm = st.left_q_deg if args.arm == "left" else st.right_q_deg
            T_hp = hp_wrist_T(kin, args.arm, q_arm, st.waist_q_deg, st.head_q_deg, link)
            if not is_novel_pose(T_hp, existing, min_rot_deg=12.0, min_trans_mm=45.0):
                stable_since = None
                with state_lock:
                    auto_hint = "与已有帧姿态太近，请换一个角度/位置"
                continue
            now = time.monotonic()
            if stable_since is None:
                stable_since = now
            held = now - stable_since
            if held < 0.75:
                with state_lock:
                    auto_hint = f"保持静止... ({held:.1f}/0.8s)"
                continue
            # Re-detect with full sub-pixel refinement on final capture
            det_hi = detect_board_corners(bgr, board, refine_subpix=True)
            if det_hi.num_markers >= n_total:
                ok, msg = _commit_capture(st, bgr, det_hi, tag="自动")
                if ok:
                    msg = msg + "\n" + _quick_consistency()
                    with state_lock:
                        beep_seq += 1
                        last_auto_msg = msg
                        auto_hint = "采集成功！请摆下一个大转角姿态"
                    print(msg)
            stable_since = None

    auto_thread = threading.Thread(target=_auto_capture_loop, daemon=True)
    auto_thread.start()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *a: Any) -> None:
            return

        def _send_json(self, obj: Dict[str, Any], code: int = 200) -> None:
            b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path == "/":
                b = _HANDEYE_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
                return
            if path == "/snapshot.jpg":
                bgr, _, _ = cam.get_latest()
                if bgr is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE)
                    return
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
                data = jpg.tobytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if path == "/api/status":
                st = dds.snapshot()
                bgr, _, _ = cam.get_latest()
                n_m = detect_board_corners(bgr, board, refine_subpix=False).num_markers if bgr is not None else 0
                with state_lock:
                    exc = evaluate_pose_excitation(captured_T_hp, rot_target=rot_target)
                    drift = _obs_drift(st)
                    self._send_json(
                        {
                            "arm": args.arm,
                            "robot_type": st.robot_type,
                            "fsm_id": st.fsm_id,
                            "fsm_text": fsm_label(st.fsm_id),
                            "powered": st.powered,
                            "power_reason": st.power_reason,
                            "stationary": st.stationary,
                            "max_dq": st.max_dq_rad_s,
                            "q_jitter": st.q_jitter_deg,
                            "waist_q": st.waist_q_deg,
                            "head_q": st.head_q_deg,
                            "obs_locked": obs_locked,
                            "obs_head": obs_head,
                            "obs_waist": obs_waist,
                            "obs_drift": drift,
                            "obs_drift_ok": True,  # informational since per-frame waist/head angles are solved
                            "markers": n_m,
                            "n_total": n_total,
                            "link": link,
                            "link_text": {"wrist": "手背/手腕", "elbow_roll": "腕段", "forearm": "小臂"}.get(link, link),
                            "count": len(captured_files),
                            "axis_spread": list(exc.axis_spread_deg),
                            "exc_ok": exc.sufficient,
                            "exc_hint": exc.hint,
                            "auto_mode": auto_mode,
                            "auto_hint": auto_hint,
                            "beep_seq": beep_seq,
                            "last_auto_msg": last_auto_msg,
                        }
                    )
                return
            if path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        bgr, _, _ = cam.get_latest()
                        if bgr is None:
                            time.sleep(0.05)
                            continue
                        det = detect_board_corners(bgr, board, refine_subpix=False)
                        st = dds.snapshot()
                        with state_lock:
                            cnt = len(captured_files)
                            a_on = auto_mode
                        vis = draw_board_overlay(
                            bgr,
                            det,
                            cam.K,
                            cam.dist,
                            n_total=n_total,
                            status_lines=[
                                f"ARM={args.arm} link={link} | Frames={cnt} | Markers={det.num_markers}/{n_total} | FSM={st.fsm_id} | AUTO={'ON' if a_on else 'OFF'}",
                            ],
                        )
                        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 78])
                        if not ok:
                            continue
                        data = jpg.tobytes()
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(data)).encode()
                            + b"\r\n\r\n"
                            + data
                            + b"\r\n"
                        )
                        time.sleep(0.06)
                except Exception:
                    return
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            nonlocal obs_locked, obs_waist, obs_head, last_result, auto_mode
            path = urlparse(self.path).path
            if path == "/api/toggle_auto":
                with state_lock:
                    auto_mode = not auto_mode
                    on = auto_mode
                self._send_json(
                    {
                        "ok": True,
                        "message": "已开启单人自动静止采集！请扶稳手臂摆出大转角姿态，每停稳 ~0.8 秒自动采帧并响铃。"
                        if on
                        else "已暂停自动静止采集（仍可随时按空格或点击按钮手动采集）。",
                    }
                )
                return
            if path == "/api/lock_obs":
                st = dds.snapshot()
                if not st.powered and not args.allow_unpowered:
                    self._send_json({"ok": False, "message": f"拒绝锁定：{st.power_reason}"})
                    return
                if st.fsm_id != 1 and not args.allow_any_fsm:
                    self._send_json(
                        {
                            "ok": False,
                            "message": f"拒绝锁定：当前 FSM={fsm_label(st.fsm_id)}，请先用遥控器 LB+A 进入阻尼状态(FSM=1)再锁定观察位。",
                        }
                    )
                    return
                with state_lock:
                    obs_locked = True
                    obs_waist = st.waist_q_deg
                    obs_head = list(st.head_q_deg)
                    _save_meta()
                self._send_json(
                    {
                        "ok": True,
                        "message": f"已锁定观察位: waist={obs_waist:.2f}°, head={[round(v, 2) for v in obs_head]}°",
                    }
                )
                return
            if path == "/api/capture":
                st = dds.snapshot()
                bgr, _, _ = cam.get_latest()
                if bgr is None:
                    self._send_json({"ok": False, "message": "未收到相机画面"})
                    return
                if not st.powered and not args.allow_unpowered:
                    self._send_json({"ok": False, "message": f"拒绝采集：{st.power_reason}"})
                    return
                if not st.stationary and not args.allow_unpowered:
                    self._send_json(
                        {"ok": False, "message": f"机械臂仍在晃动 (0.35s抖动={st.q_jitter_deg:.2f}°)，请扶稳停顿 0.5 秒后再采"}
                    )
                    return
                det = detect_board_corners(bgr, board, refine_subpix=True)
                if det.num_markers < min_manual:
                    self._send_json(
                        {
                            "ok": False,
                            "message": f"仅检测到 {det.num_markers}/{n_total} 枚 ArUco（单码需 1/1，2x2 板需 ≥2 且建议 4/4），请调整视角、距离(0.5~0.8m)或光照",
                        }
                    )
                    return
                ok, msg = _commit_capture(st, bgr, det)
                if ok:
                    msg = msg + "\n" + _quick_consistency()
                self._send_json({"ok": ok, "message": msg})
                return
            if path == "/api/undo":
                with state_lock:
                    if not captured_files:
                        self._send_json({"ok": False, "message": "没有可撤销的帧"})
                        return
                    jp, ip = captured_files.pop()
                    captured_T_hp.pop()
                    jp.unlink(missing_ok=True)
                    ip.unlink(missing_ok=True)
                self._send_json({"ok": True, "message": f"已删除 {jp.name}，剩余 {len(captured_files)} 帧"})
                return
            if path == "/api/solve":
                try:
                    meta, _, K, dist, T_bws, dets, names, T_hps = _load_handeye_session(session_dir)
                    res = solve_eye_to_hand_a2(
                        kin,
                        T_bws,
                        dets,
                        K,
                        dist,
                        obs_waist_yaw_deg=float(meta["obs_waist_q_deg"]),
                        obs_head_q_deg=meta["obs_head_q_deg"],
                        rot_target=rot_target_for(meta.get("link")),
                        T_base_hp_list=T_hps,
                    )
                    with state_lock:
                        last_result = res
                    summary = _format_handeye_summary(res, names)
                    print(summary)
                    self._send_json({"ok": True, "message": summary})
                except Exception as e:
                    self._send_json({"ok": False, "message": f"求解失败: {e}"})
                return
            if path == "/api/save_yaml":
                with state_lock:
                    res = last_result
                if res is None:
                    self._send_json({"ok": False, "message": "请先点击「求解手眼外参」"})
                    return
                if res.verdict == "FAIL":
                    self._send_json({"ok": False, "message": "当前结果为 FAIL，已拒绝写入 YAML！请补充/重采数据"})
                    return
                update_calibration_yaml(args.yaml_path, handeye=res, d455_serial=cam.serial)
                self._send_json(
                    {
                        "ok": True,
                        "message": f"已成功写入 {args.yaml_path}！（原文件已备份 .bak）\n下一步运行 capture-tcp 做 Step 2 真瓶反解掌心 TCP。",
                    }
                )
                return
            self.send_error(HTTPStatus.NOT_FOUND)

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"[Step 1 Hand-Eye Capture] 打开浏览器访问: http://<PC2_IP>:{args.port}")
    print(f"  会话保存目录: {session_dir.resolve()} | D455 SN={cam.serial} | 按 Ctrl+C 退出")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在安全退出...")
    finally:
        stop_auto.set()
        server.server_close()
        cam.close()
        dds.close()
    return 0


# ------------------------------------------------------------------------------
# Subcommand 4 & 5: Step 2 Route A2 Real-Bottle Palm TCP (capture-tcp / solve-tcp)
# ------------------------------------------------------------------------------

def _fixed_tcp_for(args: argparse.Namespace, calib: "CalibrationConfig") -> Tuple[Optional[Tuple[float, float, float]], str]:
    """Hand TCP that Step 2 keeps fixed (mm in wrist_yaw_Link), or None to solve an effective TCP.

    Default is "the hand TCP stays, the grasp gets an offset": the TCP currently in the YAML is kept
    and the solver reports where the (always identical) object sits relative to it. `--fixed-tcp-mm`
    overrides the reference, `--effective-tcp` restores the legacy effective-TCP behaviour.
    """
    if getattr(args, "effective_tcp", False):
        return None, "effective TCP (legacy: the TCP itself is overwritten)"
    if getattr(args, "fixed_tcp_mm", None):
        v = tuple(float(x) for x in args.fixed_tcp_mm)
        return v, f"fixed TCP from --fixed-tcp-mm {list(v)}"
    cur = calib.tcp_left_mm_deg[:3] if args.arm == "left" else calib.tcp_right_mm_deg[:3]
    v = tuple(float(x) for x in cur)
    return v, f"fixed TCP = current YAML tcp.{args.arm} {list(v)}"


def _format_tcp_summary(res: "PalmTcpResult") -> str:
    head = f"===== Step 2 palm grasp point ({res.arm}) [{res.verdict}] =====\n"
    if res.grasp_offset_mm is not None:
        head += (
            f"  fixed hand TCP = {[round(v, 2) for v in res.fixed_tcp_mm]} mm (unchanged)\n"
            f"  grasp offset   = {[round(v, 2) for v in res.grasp_offset_mm]} mm  (object {res.object_name}; effective point = TCP + offset)\n"
            f"  effective point= {[round(v, 2) for v in res.xyz_mm]} mm\n"
        )
    else:
        head += f"  effective TCP  = {[round(v, 2) for v in res.xyz_mm]} mm\n"
    head += (
        f"  rpy_deg        = {[round(v, 2) for v in res.rpy_deg]} deg\n"
        f"  RMSE = {res.rmse_mm:.2f} mm | max = {res.max_err_mm:.2f} mm\n"
        f"  verdict: {res.verdict_reason}\n"
    )
    head += "\n".join(
        f"  sample#{i+1}: {[round(v, 1) for v in p]} mm (dev {e:.2f} mm)"
        for i, (p, e) in enumerate(zip(res.per_sample_xyz_mm, res.per_sample_err_mm))
    )
    return head


_TCP_HTML = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>Atom-W Step2 真瓶反解掌心 TCP (A2 / 阻尼单人版)</title>
<style>
body{margin:0;font-family:system-ui,-apple-system,sans-serif;background:#11161d;color:#e6edf3;display:flex;height:100vh}
#left{flex:1;display:flex;align-items:center;justify-content:center;background:#0a0d12;padding:10px;transition:box-shadow .25s}
#left.flash{box-shadow:inset 0 0 0 8px #3fb950}
#left img{max-width:100%;max-height:100%;border:1px solid #30363d;border-radius:6px;cursor:crosshair}
#right{width:400px;padding:14px;overflow-y:auto;border-left:1px solid #30363d;background:#161b22}
h2{margin:0 0 8px;font-size:17px}
.card{background:#0d1117;border:1px solid #30363d;border-radius:6px;padding:10px;margin-bottom:10px;font-size:13px;line-height:1.5}
.ok{color:#3fb950;font-weight:600}.warn{color:#d29922;font-weight:600}.err{color:#f85149;font-weight:600}
button{width:100%;padding:10px;margin:4px 0;border:none;border-radius:6px;font-size:14px;font-weight:600;cursor:pointer}
.b-pri{background:#238636;color:#fff}.b-sec{background:#1f6feb;color:#fff}.b-warn{background:#9e6a03;color:#fff}.b-del{background:#6e2c2c;color:#fff}
.row{display:flex;gap:6px}.row button{flex:1}
pre{white-space:pre-wrap;font-size:12px;margin:4px 0 0;color:#c9d1d9}
</style></head><body>
<div id="left"><img id="stream" src="/stream.mjpg"></div>
<div id="right">
  <h2>Step 2: 真瓶反解掌心 TCP（路线 A2）</h2>
  <div class="card" id="status">连接中...</div>
  <div class="card">
    <b>每组操作步骤（换 3~5 个桌位重复）：</b><br>
    ① 手离开瓶子，在画面中<b>左键点击瓶底与桌面交界的前沿中心</b>（瓶身半透明深度相机看不到，所以点瓶底；TCP 高度固定取桌面+80mm）；<br>
    ② <b>单人推荐</b>：点「5秒延时记录」，走过去轻扶阻尼手臂让灵巧手掌心与五指贴紧抱住瓶身中腰，听见「叮！」即完成；<br>
    ③ 双人也可摆稳后直接点「立即记录」。
    <div class="row">
      <button class="b-pri" onclick="post('/api/record_grasp')">立即记录握瓶</button>
      <button class="b-pri" onclick="delayedRecord(5)">5秒延时记录</button>
      <button class="b-pri" onclick="delayedRecord(12)">12秒延时记录</button>
    </div>
    <button class="b-del" onclick="post('/api/undo')">撤销上一组</button>
    <button class="b-warn" onclick="post('/api/solve')">求解掌心 TCP</button>
    <button class="b-sec" onclick="post('/api/save_yaml')">写入 robot_calibration.yaml</button>
  </div>
  <div class="card"><b>操作日志 / 求解结果</b><pre id="log">请先左键点击画面中瓶底与桌面交界的前沿中心（1 像素≈1 mm，尽量点准）。</pre></div>
</div>
<script>
let audioCtx = null;
function beep(freq=880, dur=0.14){
  try{
    if(!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    const o = audioCtx.createOscillator(), g = audioCtx.createGain();
    o.frequency.value = freq; g.gain.value = 0.18;
    o.connect(g); g.connect(audioCtx.destination);
    o.start(); o.stop(audioCtx.currentTime + dur);
  }catch(e){}
}
const img = document.getElementById('stream');
img.addEventListener('click', async e => {
  const rect = img.getBoundingClientRect();
  const nx = (e.clientX - rect.left) / rect.width;
  const ny = (e.clientY - rect.top) / rect.height;
  const r = await fetch('/api/pick_bottle', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({nx, ny})});
  const j = await r.json();
  document.getElementById('log').textContent = j.message;
  if(j.ok) beep(740, 0.1);
  refresh();
});
async function post(url){
  const r = await fetch(url, {method:'POST'});
  const j = await r.json();
  document.getElementById('log').textContent = j.message;
  if(j.ok && url==='/api/record_grasp'){
    beep(1046, 0.18);
    const el = document.getElementById('left');
    el.classList.add('flash'); setTimeout(()=>el.classList.remove('flash'), 350);
  }
  refresh();
}
function delayedRecord(sec){
  let left = sec;
  document.getElementById('log').textContent = `倒计时 ${left} 秒：请走过去将灵巧手稳稳贴紧抱住瓶身并保持静止...`;
  beep(520, 0.08);
  const timer = setInterval(()=>{
    left -= 1;
    if(left > 0){
      document.getElementById('log').textContent = `倒计时 ${left} 秒：保持抱瓶静止...`;
      beep(520, 0.08);
    } else {
      clearInterval(timer);
      post('/api/record_grasp');
    }
  }, 1000);
}
async function refresh(){
  try{
    const j = await (await fetch('/api/status')).json();
    const pCls = j.powered ? 'ok' : 'err';
    const fCls = j.fsm_id === 1 ? 'ok' : (j.fsm_id === 100 ? 'ok' : 'warn');
    const dCls = j.obs_drift <= 0.8 ? 'ok' : 'warn';
    const bTxt = j.locked_bottle ? `[${j.locked_bottle.map(v=>v.toFixed(1)).join(', ')}] mm` : '未点击锁定';
    document.getElementById('status').innerHTML =
      `臂侧: <b>${j.arm}</b> | 瓶半径: <b>${j.bottle_radius_mm} mm</b> | TCP 高度: <b>桌面+${j.grasp_height_mm} mm</b> | 点击: <b>瓶底前沿</b> | 状态: <span class="${fCls}">${j.fsm_text}</span><br>`+
      `伺服上电: <span class="${pCls}">${j.powered ? '正常' : j.power_reason}</span> | 静止: <b>${j.stationary?'是':'否'}</b> (抖动=${j.q_jitter.toFixed(2)}°)<br>`+
      `头姿偏离 Step1 标定位: <span class="${dCls}">${j.obs_drift.toFixed(2)}°</span> (标定 head=[${j.calib_obs_head.map(v=>v.toFixed(1)).join(', ')}]°)<br>`+
      `当前锁定瓶轴心: <span class="${j.locked_bottle?'ok':'warn'}">${bTxt}</span><br>`+
      `已采集握瓶组数: <b>${j.count}</b>（建议 3~5 组不同桌位/偏航角）`;
  }catch(e){}
}
setInterval(refresh, 400); refresh();
</script></body></html>"""


def cmd_capture_tcp(args: argparse.Namespace) -> int:
    session_dir = Path(args.session)
    session_dir.mkdir(parents=True, exist_ok=True)
    tcp_file = session_dir / f"tcp_samples_{args.arm}.json"

    calib = load_calibration(args.yaml_path)
    if not calib.head_d455_calibrated and not args.allow_uncalibrated:
        print(f"错误: {args.yaml_path} 中 head_d455.calibrated=false。请先完成 Step 1 手眼标定并写入 YAML！")
        return 2
    kin = AtomKinematics(calibration=calib)
    fixed_tcp, fixed_src = _fixed_tcp_for(args, calib)
    print(f"[Step 2] grasp-offset reference: {fixed_src} | object {args.object}")
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    cam = D455Camera(serial=args.serial or calib.head_d455.serial or None, width=1280, height=720, fps=30, enable_depth=True)

    lock = threading.Lock()
    picked_uv: Optional[Tuple[int, int]] = None
    locked_bottle_base_m: Optional[np.ndarray] = None
    locked_bottle_meta: Dict[str, Any] = {}
    samples_raw: List[Dict[str, Any]] = json.loads(tcp_file.read_text(encoding="utf-8")) if tcp_file.is_file() else []
    last_tcp_res: Optional[PalmTcpResult] = None

    def _save_samples() -> None:
        tcp_file.write_text(json.dumps(samples_raw, indent=2, ensure_ascii=False), encoding="utf-8")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *a: Any) -> None:
            return

        def _send_json(self, obj: Dict[str, Any], code: int = 200) -> None:
            b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path == "/":
                b = _TCP_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
                return
            if path == "/snapshot.jpg":
                bgr, _, _ = cam.get_latest()
                if bgr is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE)
                    return
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
                data = jpg.tobytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if path == "/api/status":
                st = dds.snapshot()
                obs_drift = max(
                    abs(st.waist_q_deg - calib.head_d455_obs_waist_q_deg),
                    abs(st.head_q_deg[0] - calib.head_d455_obs_head_q_deg[0]),
                    abs(st.head_q_deg[1] - calib.head_d455_obs_head_q_deg[1]),
                )
                with lock:
                    self._send_json(
                        {
                            "arm": args.arm,
                            "bottle_radius_mm": args.bottle_radius_mm,
                            "grasp_height_mm": args.grasp_height_mm,
                            "fsm_id": st.fsm_id,
                            "fsm_text": fsm_label(st.fsm_id),
                            "powered": st.powered,
                            "power_reason": st.power_reason,
                            "stationary": st.stationary,
                            "q_jitter": st.q_jitter_deg,
                            "obs_drift": obs_drift,
                            "calib_obs_head": list(calib.head_d455_obs_head_q_deg),
                            "locked_bottle": None if locked_bottle_base_m is None else (locked_bottle_base_m * 1000.0).tolist(),
                            "count": len(samples_raw),
                        }
                    )
                return
            if path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        bgr, _, _ = cam.get_latest()
                        if bgr is None:
                            time.sleep(0.05)
                            continue
                        vis = bgr.copy()
                        with lock:
                            uv = picked_uv
                            b_mm = None if locked_bottle_base_m is None else locked_bottle_base_m * 1000.0
                            b_info = dict(locked_bottle_meta.get("bottle_info", {}))
                            cnt = len(samples_raw)
                        if uv is not None:
                            cv2.drawMarker(vis, uv, (0, 255, 255), cv2.MARKER_CROSS, 26, 2)
                            if b_mm is not None:
                                # Project the locked bottle axis (table -> TCP height) and a radius circle at TCP height
                                st_o = dds.snapshot()
                                T_bc_o = kin.T_waist_head_d455_optical(st_o.waist_q_deg, st_o.head_q_deg)
                                b_m = b_mm / 1000.0  # metres, like T_bc_o
                                z_tcp = float(b_m[2])
                                r_m = float(args.bottle_radius_mm) / 1000.0
                                gh = float(args.grasp_height_mm) if float(args.grasp_height_mm) > 0 else 0.0
                                table_known = b_info.get("method") == "base_click" or bool(b_info.get("table_found"))
                                pts_b = []
                                if table_known:
                                    pts_b.append(np.array([b_m[0], b_m[1], z_tcp - gh / 1000.0, 1.0]))
                                pts_b.append(np.array([b_m[0], b_m[1], z_tcp, 1.0]))
                                for a in np.linspace(0.0, 2.0 * np.pi, 25):
                                    pts_b.append(np.array([b_m[0] + r_m * np.cos(a), b_m[1] + r_m * np.sin(a), z_tcp, 1.0]))
                                Pc = (np.linalg.inv(T_bc_o) @ np.stack(pts_b, axis=1))[:3].T
                                if np.all(Pc[:, 2] > 0.05):
                                    ip = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), cam.K, cam.dist)[0].reshape(-1, 2)
                                    ip = ip.astype(int)
                                    first = 0 if table_known else 1
                                    if table_known:
                                        cv2.line(vis, tuple(ip[0]), tuple(ip[1]), (0, 255, 255), 2, cv2.LINE_AA)
                                        cv2.drawMarker(vis, tuple(ip[0]), (0, 255, 255), cv2.MARKER_SQUARE, 10, 2)
                                    cv2.polylines(vis, [ip[2:]], True, (0, 255, 255), 2, cv2.LINE_AA)
                                    cv2.drawMarker(vis, tuple(ip[1]), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)
                                    cv2.putText(
                                        vis,
                                        f"Bottle axis / TCP @ table+{gh:.0f}mm",
                                        (max(10, min(ip[first:2, 0].min(), vis.shape[1] - 420)), max(56, int(ip[first:2, 1].min()) - 12)),
                                        cv2.FONT_HERSHEY_SIMPLEX,
                                        0.6,
                                        (0, 255, 255),
                                        2,
                                        cv2.LINE_AA,
                                    )
                        cv2.putText(
                            vis,
                            f"Step2 A2 TCP | arm={args.arm} | samples={cnt} | "
                            + ("Click bottle BASE front edge" if args.pick_mode == "base" else "Click bottle body"),
                            (14, 28),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.65,
                            (0, 255, 120),
                            2,
                        )
                        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 78])
                        if not ok:
                            continue
                        data = jpg.tobytes()
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(data)).encode()
                            + b"\r\n\r\n"
                            + data
                            + b"\r\n"
                        )
                        time.sleep(0.06)
                except Exception:
                    return
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            nonlocal picked_uv, locked_bottle_base_m, locked_bottle_meta, last_tcp_res
            path = urlparse(self.path).path
            if path == "/api/pick_bottle":
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(length).decode("utf-8"))
                bgr, depth_m, _ = cam.get_latest()
                st = dds.snapshot()
                if bgr is None or depth_m is None:
                    self._send_json({"ok": False, "message": "未收到对齐深度帧"})
                    return
                if not st.powered and not args.allow_unpowered:
                    self._send_json({"ok": False, "message": f"拒绝锁定瓶心：{st.power_reason}"})
                    return
                u = int(round(float(body["nx"]) * bgr.shape[1]))
                v = int(round(float(body["ny"]) * bgr.shape[0]))
                T_base_cam = kin.T_waist_head_d455_optical(st.waist_q_deg, st.head_q_deg)
                grasp_h = float(args.grasp_height_mm) if float(args.grasp_height_mm) > 0 else 80.0
                p_cam = None
                if args.pick_mode == "base":
                    # Click on the front edge of the bottle base: no depth on the (translucent) bottle needed.
                    z_m = robust_patch_depth_m(depth_m, u, v, half_win=3)
                    p_axis, binfo = bottle_axis_from_base_click(
                        depth_m,
                        cam.K,
                        cam.dist,
                        T_base_cam,
                        u,
                        v,
                        bottle_radius_mm=args.bottle_radius_mm,
                        grasp_height_mm=grasp_h,
                        click_depth_m=z_m,
                        bgr=bgr,
                    )
                    if p_axis is None:
                        self._send_json(
                            {"ok": False, "message": f"无法估计瓶轴心：{binfo.get('error', '未知')}。请点在瓶底与桌面交界的前沿中心。"}
                        )
                        return
                    desc = (
                        f"瓶底点击法：桌面高度 z={binfo['table_z_base_mm']:.0f} mm（{binfo['table_points']} 个桌面点），"
                        f"TCP 高度=桌面+{grasp_h:.0f} mm"
                    )
                    if "snap_rows" in binfo:
                        desc += f"；已自动吸附到瓶底前沿（下移 {binfo['snap_rows']} 像素）"
                    if binfo.get("warning"):
                        desc += "\n⚠ " + binfo["warning"]
                else:
                    z_m = robust_patch_depth_m(depth_m, u, v, half_win=5)
                    if z_m is None:
                        self._send_json({"ok": False, "message": f"像素 ({u},{v}) 附近深度无效/空洞（半透明瓶身常见），请改用 --pick-mode base"})
                        return
                    p_axis, binfo = bottle_axis_from_depth(
                        depth_m,
                        cam.K,
                        cam.dist,
                        T_base_cam,
                        u,
                        v,
                        bottle_radius_mm=args.bottle_radius_mm,
                        grasp_height_mm=grasp_h,
                        click_depth_m=z_m,
                    )
                    if p_axis is None:
                        self._send_json({"ok": False, "message": f"无法估计瓶轴心：{binfo.get('error', '未知')}，请点在瓶身中段"})
                        return
                    desc = "轮廓法" if binfo.get("method") == "silhouette" else "点击+半径法(轮廓不可用)"
                    desc += "，TCP 高度=桌面+%s mm" % (f"{grasp_h:.0f}" if binfo.get("table_found") else "0(用点击高度)")
                p_cam = None if (args.pick_mode == "base" and z_m is None) else pixel_depth_to_cam_point_m(u, v, z_m, cam.K, cam.dist)
                with lock:
                    picked_uv = (u, v)
                    locked_bottle_base_m = p_axis
                    locked_bottle_meta = {
                        "uv": [u, v],
                        "depth_m": z_m,
                        "p_cam_surf_m": None if p_cam is None else p_cam.tolist(),
                        "p_base_axis_m": p_axis.tolist(),
                        "pick_waist_q_deg": st.waist_q_deg,
                        "pick_head_q_deg": st.head_q_deg,
                        "bottle_info": binfo,
                    }
                self._send_json(
                    {
                        "ok": True,
                        "message": f"已锁定瓶轴心！{desc}\n基坐标={[round(float(x)*1000, 1) for x in p_axis]} mm\n"
                        f"请在画面上核对黄色轴线/圆圈是否与瓶子重合（不重合就重新点）；然后扶阻尼手臂让掌心抱住瓶身"
                        f"（掌心在桌面+{grasp_h:.0f} mm 高度），保持静止后记录。",
                    }
                )
                return

            if path == "/api/record_grasp":
                st = dds.snapshot()
                if not st.powered and not args.allow_unpowered:
                    self._send_json({"ok": False, "message": f"拒绝记录：{st.power_reason}"})
                    return
                if not st.stationary and not args.allow_unpowered:
                    self._send_json({"ok": False, "message": "机械臂仍在运动，请等静止后再记录"})
                    return
                if st.fsm_id != 1 and not getattr(args, "allow_any_fsm", False):
                    self._send_json(
                        {"ok": False, "message": f"拒绝记录：当前 {fsm_label(st.fsm_id)}，请在阻尼态(FSM=1)扶稳握瓶姿态后再记录。"}
                    )
                    return
                with lock:
                    if locked_bottle_base_m is None:
                        self._send_json({"ok": False, "message": "请先点击画面锁定瓶轴心！"})
                        return
                    q_arm = st.left_q_deg if args.arm == "left" else st.right_q_deg
                    T_bw = kin.fk_matrix(args.arm, q_arm, waist_yaw_deg=st.waist_q_deg, use_tcp=False)
                    p_cand_mm = (invert_transform(T_bw) @ np.append(locked_bottle_base_m, 1.0))[:3] * 1000.0
                    rec = {
                        "timestamp": st.timestamp,
                        "arm": args.arm,
                        **locked_bottle_meta,
                        "grasp_waist_q_deg": st.waist_q_deg,
                        "grasp_q_arm_deg": q_arm,
                        "T_base_wrist": T_bw.tolist(),
                        "candidate_tcp_mm": p_cand_mm.tolist(),
                    }
                    samples_raw.append(rec)
                    _save_samples()
                    locked_bottle_base_m = None
                self._send_json(
                    {
                        "ok": True,
                        "message": f"已记录第 {len(samples_raw)} 组握瓶！本次反算掌心 TCP = {[round(v, 1) for v in p_cand_mm]} mm\n请把瓶子换到桌面另一个位置（可顺带微调手腕偏航角），继续下一组。",
                    }
                )
                return

            if path == "/api/undo":
                with lock:
                    if not samples_raw:
                        self._send_json({"ok": False, "message": "暂无可撤销记录"})
                        return
                    samples_raw.pop()
                    _save_samples()
                self._send_json({"ok": True, "message": f"已撤销，剩余 {len(samples_raw)} 组"})
                return

            if path == "/api/solve":
                with lock:
                    if not samples_raw:
                        self._send_json({"ok": False, "message": "暂无握瓶样本"})
                        return
                    samps = [
                        BottleTcpSample(
                            p_base_axis_m=np.array(r["p_base_axis_m"], dtype=np.float64),
                            T_base_wrist=np.array(r["T_base_wrist"], dtype=np.float64),
                        )
                        for r in samples_raw
                    ]
                res = solve_palm_tcp_a2(args.arm, samps, fixed_tcp_mm=fixed_tcp, object_name=args.object)
                with lock:
                    last_tcp_res = res
                msg = _format_tcp_summary(res)
                print(msg)
                self._send_json({"ok": True, "message": msg})
                return

            if path == "/api/save_yaml":
                with lock:
                    res = last_tcp_res
                if res is None:
                    self._send_json({"ok": False, "message": "请先点击「求解掌心 TCP」"})
                    return
                if res.verdict == "FAIL":
                    self._send_json({"ok": False, "message": "判定为 FAIL，已拒绝写入 YAML！"})
                    return
                update_calibration_yaml(args.yaml_path, palm_tcp=res)
                what = (
                    f"TCP 保持不变，抓取偏差量写入 grasp_offsets.{args.object}.{args.arm}"
                    if res.grasp_offset_mm is not None
                    else "有效 TCP 写入 tcp." + args.arm
                )
                self._send_json({"ok": True, "message": f"已写入 {args.yaml_path}（原文件已备份 .bak）：{what}"})
                return
            self.send_error(HTTPStatus.NOT_FOUND)

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"[Step 2 Route A2 TCP Capture] 打开浏览器访问: http://<PC2_IP>:{args.port}")
    print(f"  样本文件: {tcp_file.resolve()} | YAML: {args.yaml_path}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在安全退出...")
    finally:
        server.server_close()
        cam.close()
        dds.close()
    return 0


def cmd_solve_tcp(args: argparse.Namespace) -> int:
    tcp_file = Path(args.session) / f"tcp_samples_{args.arm}.json"
    rows = json.loads(tcp_file.read_text(encoding="utf-8"))
    samps = [
        BottleTcpSample(
            p_base_axis_m=np.array(r["p_base_axis_m"], dtype=np.float64),
            T_base_wrist=np.array(r["T_base_wrist"], dtype=np.float64),
        )
        for r in rows
    ]
    fixed_tcp, fixed_src = _fixed_tcp_for(args, load_calibration(args.yaml_path))
    print(f"[Step 2] grasp-offset reference: {fixed_src} | object {args.object}")
    res = solve_palm_tcp_a2(args.arm, samps, fixed_tcp_mm=fixed_tcp, object_name=args.object)
    print(_format_tcp_summary(res))
    if args.write_yaml:
        if res.verdict == "FAIL" and not args.force:
            print("判定为 FAIL，拒绝写入 YAML。")
            return 2
        update_calibration_yaml(args.write_yaml, palm_tcp=res)
        print(f"已更新配置文件: {args.write_yaml}")
    return 0


# ------------------------------------------------------------------------------
# Subcommand 6: Live open-loop verification (visual vs FK palm TCP + lift check)
# ------------------------------------------------------------------------------

_VERIFY_HTML = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>Atom-W 标定端到端验收</title>
<style>
body{margin:0;font-family:system-ui,-apple-system,sans-serif;background:#11161d;color:#e6edf3;display:flex;height:100vh}
#left{flex:1;display:flex;align-items:center;justify-content:center;background:#0a0d12;padding:10px}
#left img{max-width:100%;max-height:100%;border:1px solid #30363d;border-radius:6px;cursor:crosshair}
#right{width:380px;padding:14px;overflow-y:auto;border-left:1px solid #30363d;background:#161b22}
.card{background:#0d1117;border:1px solid #30363d;border-radius:6px;padding:10px;margin-bottom:10px;font-size:13px;line-height:1.6}
.ok{color:#3fb950;font-weight:600}.warn{color:#d29922;font-weight:600}.err{color:#f85149;font-weight:600}
</style></head><body>
<div id="left"><img id="stream" src="/stream.mjpg"></div>
<div id="right">
  <h2 style="margin:0 0 8px;font-size:17px">端到端标定验收（含升降复测）</h2>
  <div class="card">操作：在画面中<b>左键点击</b>新放的饮料瓶中腰锁定视觉坐标，再用控制器把手移动到抱瓶位，实时查看 <code>P_fk_palm - P_vis_bottle</code> 误差（理想 &lt; 8 mm）。</div>
  <div class="card" id="info">等待点击瓶身...</div>
</div>
<script>
const img = document.getElementById('stream');
img.addEventListener('click', async e => {
  const rect = img.getBoundingClientRect();
  await fetch('/api/pick', {method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({nx:(e.clientX-rect.left)/rect.width, ny:(e.clientY-rect.top)/rect.height})});
});
async function tick(){
  try{
    const j = await (await fetch('/api/live')).json();
    let html = `臂侧: <b>${j.arm}</b> | 状态: <b>${j.fsm_text}</b> | 升降 hips_height: <b>${j.hips_height_mm.toFixed(1)} mm</b><br>`+
               `头姿偏离 Step1 标定位: <span class="${j.obs_drift<=0.8?'ok':'warn'}">${j.obs_drift.toFixed(2)}°</span><br>`+
               `当前掌心 FK: [${j.fk_palm_mm.map(v=>v.toFixed(1)).join(', ')}] mm<br>`;
    if(j.vis_bottle_mm){
      const cls = j.err_norm_mm <= 8.0 ? 'ok' : (j.err_norm_mm <= 15.0 ? 'warn' : 'err');
      html += `视觉瓶轴心: [${j.vis_bottle_mm.map(v=>v.toFixed(1)).join(', ')}] mm<br>`+
              `ΔXYZ: [${j.diff_mm.map(v=>v.toFixed(1)).join(', ')}] mm<br>`+
              `总偏差 |Δ|: <span class="${cls}">${j.err_norm_mm.toFixed(1)} mm</span>`;
    } else {
      html += `<span class="warn">未锁定视觉瓶身（请点击画面）</span>`;
    }
    document.getElementById('info').innerHTML = html;
  }catch(e){}
}
setInterval(tick, 300); tick();
</script></body></html>"""


def cmd_verify(args: argparse.Namespace) -> int:
    calib = load_calibration(args.yaml_path)
    kin = AtomKinematics(calibration=calib)
    dds = ReadOnlyAtomDDS(domain_id=args.domain_id, dds_xml=args.dds_xml, idl_pkg_dir=args.idl_pkg)
    cam = D455Camera(serial=args.serial or calib.head_d455.serial or None, width=1280, height=720, fps=30, enable_depth=True)

    lock = threading.Lock()
    picked_uv: Optional[Tuple[int, int]] = None
    vis_bottle_mm: Optional[np.ndarray] = None

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *a: Any) -> None:
            return

        def _send_json(self, obj: Dict[str, Any]) -> None:
            b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path == "/":
                b = _VERIFY_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
                return
            if path == "/snapshot.jpg":
                bgr, _, _ = cam.get_latest()
                if bgr is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE)
                    return
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
                data = jpg.tobytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if path == "/api/live":
                st = dds.snapshot()
                q_arm = st.left_q_deg if args.arm == "left" else st.right_q_deg
                fk_p = np.array(kin.fk_pose(args.arm, q_arm, waist_yaw_deg=st.waist_q_deg, use_tcp=True)[:3])
                obs_drift = max(
                    abs(st.waist_q_deg - calib.head_d455_obs_waist_q_deg),
                    abs(st.head_q_deg[0] - calib.head_d455_obs_head_q_deg[0]),
                    abs(st.head_q_deg[1] - calib.head_d455_obs_head_q_deg[1]),
                )
                with lock:
                    vb = None if vis_bottle_mm is None else vis_bottle_mm.copy()
                diff = (fk_p - vb) if vb is not None else None
                self._send_json(
                    {
                        "arm": args.arm,
                        "fsm_text": fsm_label(st.fsm_id),
                        "obs_drift": obs_drift,
                        "hips_height_mm": st.hips_height_mm,
                        "fk_palm_mm": fk_p.tolist(),
                        "vis_bottle_mm": None if vb is None else vb.tolist(),
                        "diff_mm": None if diff is None else diff.tolist(),
                        "err_norm_mm": None if diff is None else float(np.linalg.norm(diff)),
                    }
                )
                return
            if path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        bgr, _, _ = cam.get_latest()
                        if bgr is None:
                            time.sleep(0.05)
                            continue
                        vis = bgr.copy()
                        with lock:
                            uv = picked_uv
                        if uv is not None:
                            cv2.drawMarker(vis, uv, (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
                        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 78])
                        if not ok:
                            continue
                        data = jpg.tobytes()
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(data)).encode()
                            + b"\r\n\r\n"
                            + data
                            + b"\r\n"
                        )
                        time.sleep(0.06)
                except Exception:
                    return
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            nonlocal picked_uv, vis_bottle_mm
            if urlparse(self.path).path == "/api/pick":
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(length).decode("utf-8"))
                bgr, depth_m, _ = cam.get_latest()
                st = dds.snapshot()
                if bgr is not None and depth_m is not None:
                    u = int(round(float(body["nx"]) * bgr.shape[1]))
                    v = int(round(float(body["ny"]) * bgr.shape[0]))
                    T_bc = kin.T_waist_head_d455_optical(st.waist_q_deg, st.head_q_deg)
                    gh = float(args.grasp_height_mm) if float(args.grasp_height_mm) > 0 else 80.0
                    if args.pick_mode == "base":
                        # front edge of the bottle base: no depth on the (translucent) bottle needed
                        p_axis, _binfo = bottle_axis_from_base_click(
                            depth_m,
                            cam.K,
                            cam.dist,
                            T_bc,
                            u,
                            v,
                            bottle_radius_mm=args.bottle_radius_mm,
                            grasp_height_mm=gh,
                            bgr=bgr,
                        )
                    else:
                        z_m = robust_patch_depth_m(depth_m, u, v, half_win=5)
                        p_axis = None
                        if z_m is not None:
                            p_axis, _binfo = bottle_axis_from_depth(
                                depth_m,
                                cam.K,
                                cam.dist,
                                T_bc,
                                u,
                                v,
                                bottle_radius_mm=args.bottle_radius_mm,
                                grasp_height_mm=gh,
                                click_depth_m=z_m,
                            )
                    if p_axis is not None:
                        with lock:
                            picked_uv = (u, v)
                            vis_bottle_mm = p_axis * 1000.0
                        self._send_json(
                            {
                                "ok": True,
                                "message": "瓶轴心: {} mm (吸附下移 {} 像素)".format(
                                    [round(float(x) * 1000.0, 1) for x in p_axis], _binfo.get("snap_rows", 0)
                                )
                                + (" | " + _binfo["warning"] if _binfo.get("warning") else ""),
                            }
                        )
                    else:
                        self._send_json(
                            {"ok": False, "message": f"无法估计瓶轴心：{_binfo.get('error', '瓶身无深度（半透明瓶请点瓶底前沿）')}"}
                        )
                return
            self.send_error(HTTPStatus.NOT_FOUND)

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"[Calibration Verify] 打开浏览器访问: http://<PC2_IP>:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在安全退出...")
    finally:
        server.server_close()
        cam.close()
        dds.close()
    return 0


# ------------------------------------------------------------------------------
# CLI Entrypoint
# ------------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Dobot Atom-W Route A2 Read-Only Calibration Suite")
    p.add_argument("--domain-id", type=int, default=0)
    p.add_argument("--dds-xml", default=None, help="Path to cyclonedds.xml (auto-detected if omitted)")
    p.add_argument("--idl-pkg", default=None, help="Directory containing clean dobot_atom IDL package")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("check", help="Read-only hardware health check (DDS + motors + RealSense)")

    p1 = sub.add_parser("capture-handeye", help="Step 1: live Web UI to capture 12-16 ArUco-on-hand frames")
    p1.add_argument("--arm", choices=["left", "right"], default="left")
    p1.add_argument("--session", required=True, help="Session output directory")
    p1.add_argument("--yaml-path", default=DEFAULT_CALIBRATION_PATH)
    p1.add_argument("--serial", default=None, help="D455 serial override (auto-detected if omitted)")
    p1.add_argument("--dict", dest="dict_name", default="DICT_4X4_50")
    p1.add_argument(
        "--ids",
        type=int,
        nargs="+",
        default=[0, 1, 2, 3],
        help="1 个 ID = 单码（如 --ids 0 --marker-mm 60）；4 个 ID = 2x2 板（左上 右上 左下 右下）",
    )
    p1.add_argument("--marker-mm", type=float, default=40.0, help="单个 ArUco 黑框边长 (mm)")
    p1.add_argument("--sep-mm", type=float, default=10.0, help="2x2 板码间距 (mm)，单码时忽略")
    p1.add_argument(
        "--link",
        choices=["wrist", "elbow_roll", "forearm"],
        default="wrist",
        help="标定码刚性固定在哪个连杆: wrist=手背/手腕(默认), elbow_roll=腕段, forearm=小臂",
    )
    p1.add_argument("--host", default="0.0.0.0")
    p1.add_argument("--port", type=int, default=8898)
    p1.add_argument("--max-obs-drift", type=float, default=0.8, help="Max allowed head/waist drift from locked obs pose (deg)")
    p1.add_argument("--allow-unpowered", action="store_true", help="Allow capture even if bus_voltage=0 (testing only)")
    p1.add_argument(
        "--allow-any-fsm",
        action="store_true",
        help="Allow capture outside damping state FSM=1 (not recommended; default requires LB+A damping state)",
    )

    p2 = sub.add_parser("solve-handeye", help="Offline solve Step 1 hand-eye calibration from saved session")
    p2.add_argument("--session", required=True)
    p2.add_argument("--marker-mm", type=float, default=None, help="Override caliper-measured single marker size (mm)")
    p2.add_argument("--sep-mm", type=float, default=None, help="Override caliper-measured gap between markers (mm)")
    p2.add_argument("--no-trim", action="store_true", help="Disable automatic outlier frame trimming")
    p2.add_argument("--write-yaml", default=None, help="Write solved extrinsics to robot_calibration.yaml")
    p2.add_argument("--force", action="store_true")

    p3 = sub.add_parser("capture-tcp", help="Step 2 (Route A2): live Web UI to back-solve palm TCP from real bottles")
    p3.add_argument("--arm", choices=["left", "right"], default="left")
    p3.add_argument("--session", required=True)
    p3.add_argument("--yaml-path", default=DEFAULT_CALIBRATION_PATH)
    p3.add_argument("--serial", default=None)
    p3.add_argument("--bottle-radius-mm", type=float, default=32.5, help="Bottle outer radius (32.5 mm for Ø65 mm bottle)")
    p3.add_argument(
        "--grasp-height-mm",
        type=float,
        default=80.0,
        help="Palm-centre height above the table the TCP is defined at (80 = middle of a 160 mm bottle); 0 = use click height",
    )
    p3.add_argument(
        "--pick-mode",
        choices=["base", "body"],
        default="base",
        help="base: click the front edge of the bottle base (works for translucent bottles); body: click the bottle body",
    )
    p3.add_argument("--host", default="0.0.0.0")
    p3.add_argument("--port", type=int, default=8898)
    p3.add_argument("--allow-uncalibrated", action="store_true")
    p3.add_argument("--allow-unpowered", action="store_true")
    p3.add_argument("--object", dest="object", default="bottle_65mm", help="Object name the grasp offset belongs to")
    p3.add_argument(
        "--fixed-tcp-mm",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help="Hand TCP (mm in wrist_yaw_Link) to keep fixed; default = the tcp.<arm> value in the YAML",
    )
    p3.add_argument(
        "--effective-tcp",
        action="store_true",
        help="Legacy behaviour: solve and write an effective TCP instead of a fixed TCP + grasp offset",
    )

    p4 = sub.add_parser("solve-tcp", help="Offline solve Step 2 palm TCP from saved bottle samples")
    p4.add_argument("--arm", choices=["left", "right"], default="left")
    p4.add_argument("--session", required=True)
    p4.add_argument("--write-yaml", default=None)
    p4.add_argument("--yaml-path", default=DEFAULT_CALIBRATION_PATH, help="YAML holding the fixed hand TCP reference")
    p4.add_argument("--object", dest="object", default="bottle_65mm")
    p4.add_argument("--fixed-tcp-mm", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"))
    p4.add_argument("--effective-tcp", action="store_true")
    p4.add_argument("--force", action="store_true")

    p5 = sub.add_parser("verify", help="Live Web UI verifying visual bottle center vs FK palm TCP")
    p5.add_argument("--arm", choices=["left", "right"], default="left")
    p5.add_argument("--yaml-path", default=DEFAULT_CALIBRATION_PATH)
    p5.add_argument("--serial", default=None)
    p5.add_argument("--bottle-radius-mm", type=float, default=32.5)
    p5.add_argument("--grasp-height-mm", type=float, default=80.0)
    p5.add_argument("--pick-mode", choices=["base", "body"], default="base")
    p5.add_argument("--host", default="0.0.0.0")
    p5.add_argument("--port", type=int, default=8898)
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "check":
        return cmd_check(args)
    if args.cmd == "capture-handeye":
        return cmd_capture_handeye(args)
    if args.cmd == "solve-handeye":
        return cmd_solve_handeye(args)
    if args.cmd == "capture-tcp":
        return cmd_capture_tcp(args)
    if args.cmd == "solve-tcp":
        return cmd_solve_tcp(args)
    if args.cmd == "verify":
        return cmd_verify(args)
    raise ValueError(args.cmd)


if __name__ == "__main__":
    raise SystemExit(main())
