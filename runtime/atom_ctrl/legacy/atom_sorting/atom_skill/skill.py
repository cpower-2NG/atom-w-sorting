# -*- coding: utf-8 -*-
"""AtomSkill 赛事统一高级 API（供参赛队直接调用的动作原语与安全护栏层）。

设计原则：
1. 三层清晰接口：
   - 状态与感知层：get_state / get_tcp_pose / observe_scene
   - 安全动作原语层：go_home / go_observe_pose / set_hips_height / move_tcp / open_hand / grasp_hand / release_hand
   - 赛题任务原语层：choose_arm / pick_bottle / place_in_basket / sort_step
2. 硬件与固件解耦：
   - 固件切换（1120 MIT vs 1200 位控）对赛队代码完全透明；
   - 末端换手（傲意 ROH-A001 vs 大寰 AG-160-95）只改 config/robot_config.yaml；
   - 相机外参标定结果存 config/calibration.yaml，固定头姿下直接精确映射且对升降 hips_height 不变。
3. 内置硬安全护栏：
   - 默认 dry_run=True & allow_motion=False（绝不驱动真实电机）；
   - 所有笛卡尔运动先经过：工作空间包络盒检查 + 桌面防撞下限检查 + 传统 DLS-IK 收敛校验 + 限速裁剪。
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from .end_effector import DHGripperEffector, DexterousHandEffector, EndEffectorBase
from .kinematics import AtomKinematics, IKResult
from .motion_backend import (
    DryRunBackend,
    Mit1120Backend,
    MotionBackendBase,
    PosCtl1200Backend,
    RobotState,
    detect_live_firmware_backend,
)
from .perception import CameraExtrinsics, DetectedObject, PerceptionPipeline, SceneSnapshot


@dataclass
class ActionResult:
    ok: bool
    message: str
    data: Optional[Dict] = None


class AtomSkill:
    """越疆 Atom-W 桌面饮料瓶分拣赛事统一接口。"""

    def __init__(
        self,
        config_path: str,
        calib_path: Optional[str] = None,
        dry_run: bool = True,
        allow_motion: bool = False,
        backend_override: Optional[str] = None,
    ) -> None:
        with open(config_path, "r", encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)

        if calib_path is None:
            calib_path = os.path.join(os.path.dirname(os.path.abspath(config_path)), "calibration.yaml")
        with open(calib_path, "r", encoding="utf-8") as f:
            calib_dict = yaml.safe_load(f)

        self.dry_run = bool(dry_run)
        self.allow_motion = bool(allow_motion) and (not self.dry_run)
        self.kin = AtomKinematics.from_config(self.cfg)
        self.calib = CameraExtrinsics(calib_dict)
        self.perception = PerceptionPipeline(self.cfg, calib=self.calib)

        # 选择运动后端
        req_backend = backend_override or ("dry_run" if self.dry_run else self.cfg["robot"].get("backend", "auto"))
        if req_backend == "auto":
            req_backend = detect_live_firmware_backend(self.cfg)

        if req_backend == "mit_1120":
            self.backend: MotionBackendBase = Mit1120Backend(self.cfg, self.kin, allow_motion=self.allow_motion)
        elif req_backend == "posctl_1200":
            self.backend = PosCtl1200Backend(self.cfg, self.kin, allow_motion=self.allow_motion)
        else:
            self.backend = DryRunBackend(self.cfg, self.kin, allow_motion=True)

        # 选择末端执行器
        ee_type = str(self.cfg.get("end_effector", {}).get("type", "oy_rohand")).lower()
        ee_dry = self.dry_run or (not self.allow_motion)
        if ee_type == "dh_ag160":
            dh_sdk = getattr(self.backend, "_dh", None)
            self.ee: EndEffectorBase = DHGripperEffector(self.cfg, dh_sdk=dh_sdk, dry_run=ee_dry)
        else:
            self.ee = DexterousHandEffector(
                self.cfg,
                send_q12_fn=self.backend.send_hand_q12_rad,
                read_q12_fn=self.backend.read_hand_q12_rad,
                dry_run=ee_dry,
            )

        self._table_z_mm: Optional[float] = None

    def connect(self) -> None:
        self.backend.connect()

    def close(self) -> None:
        self.perception.close()
        self.backend.close()

    def __enter__(self) -> "AtomSkill":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    # ------------------------------------------------------------------
    # Layer 1: 状态与感知（只读）
    # ------------------------------------------------------------------

    def get_state(self) -> RobotState:
        return self.backend.read_state()

    def get_tcp_pose(self, arm: str, state: Optional[RobotState] = None) -> np.ndarray:
        """返回指定手臂当前 TCP 位姿 [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]。"""
        arm = self.kin._norm_arm(arm)
        st = state or self.get_state()
        q7 = st.left_arm_deg if arm == "left_arm" else st.right_arm_deg
        return self.kin.fk_arm_pose(arm, q7, waist_q_deg=st.waist_deg, use_tcp=True)

    def observe_scene(
        self,
        source: Optional[str] = None,
        rgb_bgr: Optional[np.ndarray] = None,
        depth_m: Optional[np.ndarray] = None,
        intr=None,
        detections_override=None,
    ) -> SceneSnapshot:
        """执行一次场景感知并自动换算到机器人基坐标系 (mm)。"""
        st = self.get_state()
        mode = source or self.cfg.get("perception", {}).get("mode", "realsense")
        if rgb_bgr is not None and depth_m is not None and intr is not None:
            snap = self.perception.process_rgbd_frame(
                rgb_bgr,
                depth_m,
                intr,
                detections_override=detections_override,
                waist_q_deg=st.waist_deg,
                head_yaw_deg=float(st.head_deg[0]),
                head_pitch_deg=float(st.head_deg[1]),
            )
        elif mode == "web_studio":
            snap = self.perception.fetch_from_web_studio(
                waist_q_deg=st.waist_deg,
                head_yaw_deg=float(st.head_deg[0]),
                head_pitch_deg=float(st.head_deg[1]),
            )
        else:
            rgb, dep, intr_live = self.perception.grab_rgbd()
            snap = self.perception.process_rgbd_frame(
                rgb,
                dep,
                intr_live,
                waist_q_deg=st.waist_deg,
                head_yaw_deg=float(st.head_deg[0]),
                head_pitch_deg=float(st.head_deg[1]),
            )

        if snap.table_plane is not None and snap.table_plane.z_base_mm is not None:
            self._table_z_mm = snap.table_plane.z_base_mm
        return snap

    # ------------------------------------------------------------------
    # Layer 2: 安全护栏与动作原语
    # ------------------------------------------------------------------

    def _cap_speed(self, speed_ratio: Optional[int]) -> int:
        saf = self.cfg["robot"]["safety"]
        v = int(saf["default_speed_ratio"] if speed_ratio is None else speed_ratio)
        return max(5, min(int(saf["max_speed_ratio"]), v))

    def _cap_accel(self, accel_ratio: Optional[int]) -> int:
        saf = self.cfg["robot"]["safety"]
        v = int(saf["default_accel_ratio"] if accel_ratio is None else accel_ratio)
        return max(5, min(int(saf["max_accel_ratio"]), v))

    def _guard_real_calibration(self) -> Optional[ActionResult]:
        if (not self.dry_run) and self.allow_motion and (not self.calib.calibrated):
            return ActionResult(
                False,
                "calibration.yaml is not calibrated (calibrated=false). Run scripts/calibrate_handeye.py before live grasping.",
            )
        return None

    def set_hips_height(self, height_mm: float, speed_ratio: Optional[int] = None) -> ActionResult:
        saf = self.cfg["robot"]["safety"]
        lo, hi = float(saf["hips_height_min_mm"]), float(saf["hips_height_max_mm"])
        if not (lo <= float(height_mm) <= hi):
            return ActionResult(False, f"SAFETY REJECT: hips_height={height_mm:.1f}mm out of [{lo}, {hi}]mm")
        self.backend.move_lift_height_mm(float(height_mm), speed_ratio=self._cap_speed(speed_ratio))
        return ActionResult(True, f"hips_height -> {height_mm:.1f}mm")

    def move_waist(self, waist_deg: float, speed_ratio: Optional[int] = None) -> ActionResult:
        saf = self.cfg["robot"]["safety"]
        lo, hi = float(saf["waist_yaw_min_deg"]), float(saf["waist_yaw_max_deg"])
        if not (lo <= float(waist_deg) <= hi):
            return ActionResult(False, f"SAFETY REJECT: waist_deg={waist_deg:.1f} out of [{lo}, {hi}]deg")
        self.backend.move_waist_deg(float(waist_deg), speed_ratio=self._cap_speed(speed_ratio))
        return ActionResult(True, f"waist -> {waist_deg:.1f}deg")

    def move_head(self, yaw_deg: float, pitch_deg: float, speed_ratio: Optional[int] = None) -> ActionResult:
        if not (-85.0 <= yaw_deg <= 85.0 and -45.0 <= pitch_deg <= 38.0):
            return ActionResult(False, f"SAFETY REJECT: head=({yaw_deg}, {pitch_deg})deg out of safe limits")
        self.backend.move_head_deg(float(yaw_deg), float(pitch_deg), speed_ratio=self._cap_speed(speed_ratio))
        return ActionResult(True, f"head -> ({yaw_deg:.1f}, {pitch_deg:.1f})deg")

    def go_observe_pose(self, hips_height_mm: Optional[float] = None) -> ActionResult:
        """回到标定时记住的固定观察头/腰姿态（工程师建议方案），可选调整升降高度。"""
        obs = self.cfg["robot"]["observation_pose"]
        r1 = self.move_waist(float(obs.get("waist_deg", 0.0)))
        if not r1.ok:
            return r1
        r2 = self.move_head(float(obs.get("head_yaw_deg", 0.0)), float(obs.get("head_pitch_deg", 34.0)))
        if not r2.ok:
            return r2
        if hips_height_mm is not None:
            r3 = self.set_hips_height(float(hips_height_mm))
            if not r3.ok:
                return r3
        return ActionResult(True, "moved to fixed observation pose")

    def go_home(self, arm: str = "both", speed_ratio: Optional[int] = None) -> ActionResult:
        spd = self._cap_speed(speed_ratio)
        acc = self._cap_accel(None)
        home = self.cfg["home_pose_deg"]
        arms = ("left_arm", "right_arm") if arm == "both" else (self.kin._norm_arm(arm),)
        for a in arms:
            self.backend.move_arm_joints_deg(a, home[a], speed_ratio=spd, accel_ratio=acc)
        return ActionResult(True, f"home {arm} ok")

    def move_tcp(
        self,
        arm: str,
        target_pose6d_mm_deg: Sequence[float],
        speed_ratio: Optional[int] = None,
        accel_ratio: Optional[int] = None,
        position_only: bool = False,
    ) -> ActionResult:
        """带工作空间软限位 + 桌面防撞 + 传统 DLS-IK 校验的 TCP 笛卡尔点到点运动。"""
        arm = self.kin._norm_arm(arm)
        saf = self.cfg["robot"]["safety"]
        ok_ws, msg_ws = self.kin.check_workspace(
            arm,
            target_pose6d_mm_deg,
            table_z_mm=self._table_z_mm,
            table_z_margin_mm=float(saf.get("table_z_margin_mm", 25.0)),
        )
        if not ok_ws:
            return ActionResult(False, f"SAFETY REJECT: {msg_ws}")

        st = self.get_state()
        q_seed = st.left_arm_deg if arm == "left_arm" else st.right_arm_deg
        ik: IKResult = self.kin.ik_arm(
            arm,
            target_pose6d_mm_deg,
            q_seed_deg=q_seed,
            waist_q_deg=st.waist_deg,
            use_tcp=True,
            position_only=position_only,
        )
        if not ik.success:
            return ActionResult(False, f"IK FAILED: {ik.message}", data={"ik": ik})

        self.backend.move_arm_joints_deg(
            arm,
            ik.q_deg,
            speed_ratio=self._cap_speed(speed_ratio),
            accel_ratio=self._cap_accel(accel_ratio),
        )
        return ActionResult(
            True,
            f"move_tcp {arm} ok (pos_err={ik.pos_err_mm:.2f}mm, rot_err={ik.rot_err_deg:.2f}deg, iters={ik.iterations})",
            data={"q_deg": ik.q_deg.tolist(), "pos_err_mm": ik.pos_err_mm, "rot_err_deg": ik.rot_err_deg},
        )

    def open_hand(self, arm: str) -> ActionResult:
        self.ee.open(self.kin._norm_arm(arm))
        return ActionResult(True, f"open_hand {arm} ok")

    def pregrasp_hand(self, arm: str) -> ActionResult:
        self.ee.pregrasp(self.kin._norm_arm(arm))
        return ActionResult(True, f"pregrasp_hand {arm} ok")

    def grasp_hand(self, arm: str) -> ActionResult:
        self.ee.grasp(self.kin._norm_arm(arm))
        return ActionResult(True, f"grasp_hand {arm} ok")

    def release_hand(self, arm: str) -> ActionResult:
        self.ee.release(self.kin._norm_arm(arm))
        return ActionResult(True, f"release_hand {arm} ok")

    # ------------------------------------------------------------------
    # Layer 3: 桌面饮料瓶分拣任务原语
    # ------------------------------------------------------------------

    @staticmethod
    def choose_arm_for_y(y_mm: float) -> str:
        """左区 (Y >= 0) 用左臂，右区 (Y < 0) 用右臂。"""
        return "left_arm" if float(y_mm) >= 0.0 else "right_arm"

    @staticmethod
    def default_grasp_rpy_deg(arm: str) -> Tuple[float, float, float]:
        """水平侧抓饮料瓶的默认 TCP 姿态（+X 朝前，掌心朝向中线）。"""
        return (0.0, 0.0, 0.0)

    def pick_bottle(
        self,
        bottle_xyz_base_mm: Sequence[float],
        arm: str = "auto",
        approach_back_mm: float = 90.0,
        lift_mm: float = 120.0,
        grasp_z_offset_mm: float = 20.0,
    ) -> ActionResult:
        """标准侧抓原语：预张手 -> 后方预接近 -> 直线/点位切入瓶身 -> 合指抓紧 -> 竖直提起。"""
        guard = self._guard_real_calibration()
        if guard is not None:
            return guard

        bx, by, bz = [float(v) for v in bottle_xyz_base_mm]
        chosen = self.choose_arm_for_y(by) if arm == "auto" else self.kin._norm_arm(arm)
        rx, ry, rz = self.default_grasp_rpy_deg(chosen)

        gz = bz + grasp_z_offset_mm
        p_pre = [bx - approach_back_mm, by, gz + 20.0, rx, ry, rz]
        p_grasp = [bx, by, gz, rx, ry, rz]
        p_lift = [bx, by, gz + lift_mm, rx, ry, rz]

        self.pregrasp_hand(chosen)
        for stage, pose in (("pre_approach", p_pre), ("grasp_pose", p_grasp)):
            res = self.move_tcp(chosen, pose)
            if not res.ok:
                return ActionResult(False, f"pick failed at {stage}: {res.message}")

        self.grasp_hand(chosen)
        res_lift = self.move_tcp(chosen, p_lift)
        if not res_lift.ok:
            return ActionResult(False, f"pick failed at lift: {res_lift.message}")
        return ActionResult(True, f"picked bottle with {chosen}", data={"arm": chosen, "lift_pose": p_lift})

    def place_in_basket(
        self,
        basket_xyz_base_mm: Sequence[float],
        arm: str,
        hover_mm: float = 160.0,
        drop_mm: float = 95.0,
    ) -> ActionResult:
        """标准投放原语：篮子正上方悬停 -> 缓降到投放高度 -> 错峰张手释放 -> 抬起撤离。"""
        chosen = self.kin._norm_arm(arm)
        bx, by, bz = [float(v) for v in basket_xyz_base_mm]
        rx, ry, rz = self.default_grasp_rpy_deg(chosen)

        p_hover = [bx, by, bz + hover_mm, rx, ry, rz]
        p_drop = [bx, by, bz + drop_mm, rx, ry, rz]

        for stage, pose in (("hover_basket", p_hover), ("drop_pose", p_drop)):
            res = self.move_tcp(chosen, pose)
            if not res.ok:
                return ActionResult(False, f"place failed at {stage}: {res.message}")

        self.release_hand(chosen)
        res_retreat = self.move_tcp(chosen, p_hover)
        if not res_retreat.ok:
            return ActionResult(False, f"place failed at retreat: {res_retreat.message}")
        return ActionResult(True, f"placed into basket with {chosen}")
