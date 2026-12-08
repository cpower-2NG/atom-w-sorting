# -*- coding: utf-8 -*-
"""末端执行器抽象层：统一封装灵巧手 (ROH-A001 / Linker O6) 与大寰夹爪 (AG-160-95)。

换手只需改 config/robot_config.yaml 中的 end_effector.type 与 tcp_offset，
上层抓取与分拣逻辑零改动。
"""

from __future__ import annotations

import time
from abc import ABC, abstractmethod
from typing import Dict, List, Optional, Sequence

import numpy as np


def _smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, float(t)))
    return t * t * (3.0 - 2.0 * t)


class EndEffectorBase(ABC):
    """统一末端执行器接口。"""

    def __init__(self, dry_run: bool = True) -> None:
        self.dry_run = bool(dry_run)

    @abstractmethod
    def open(self, arm: str) -> bool:
        ...

    @abstractmethod
    def pregrasp(self, arm: str) -> bool:
        ...

    @abstractmethod
    def grasp(self, arm: str) -> bool:
        ...

    @abstractmethod
    def release(self, arm: str) -> bool:
        ...

    @abstractmethod
    def get_state(self, arm: str) -> Dict:
        ...


class DexterousHandEffector(EndEffectorBase):
    """傲意 ROH-A001 / 灵心 O6 等 6-DOF 灵巧手统一驱动。

    - 实机指序（已验证）：[0]小指, [1]无名指, [2]中指, [3]食指, [4]拇指弯曲, [5]拇指翻转 (rad)
    - 内置 S 曲线平滑插值与防自干涉错峰时序：
      * 抓握时：四指先合拢，拇指滞后 thumb_delay_steps 步压紧；
      * 释放时：拇指先松开，四指滞后展开。
    - 不使用 tau_est（实机未初始化脏数据），抓稳检测基于位置收敛误差。
    """

    def __init__(
        self,
        cfg: dict,
        send_q12_fn=None,
        read_q12_fn=None,
        dry_run: bool = True,
    ) -> None:
        super().__init__(dry_run=dry_run)
        hcfg = cfg.get("end_effector", {}).get("oy_rohand", {})
        self.open_q = np.array(hcfg.get("open_q_rad", [3.07, 3.07, 3.07, 3.07, 0.93, 2.87]), dtype=np.float64)
        self.pregrasp_q = np.array(hcfg.get("pregrasp_q_rad", [3.00, 3.00, 3.00, 3.00, 0.90, 1.75]), dtype=np.float64)
        self.grasp_q = np.array(hcfg.get("grasp_q_rad", [1.15, 1.15, 1.15, 1.15, 0.25, 1.75]), dtype=np.float64)
        self.smooth_steps = int(hcfg.get("smooth_steps", 25))
        self.step_dt_s = float(hcfg.get("step_dt_s", 0.03))
        self.thumb_delay = int(hcfg.get("thumb_delay_steps", 8))

        self._send_q12 = send_q12_fn
        self._read_q12 = read_q12_fn
        # 缓存双侧当前目标（[0..5] 右手，[6..11] 左手，与 DDS HandsCmd_ 一致）
        self._sim_q12 = np.concatenate([self.open_q, self.open_q])

    @staticmethod
    def _slice(arm: str) -> slice:
        a = arm.lower().strip()
        if a in ("right", "right_arm", "r"):
            return slice(0, 6)
        if a in ("left", "left_arm", "l"):
            return slice(6, 12)
        raise ValueError(f"Unknown arm: {arm!r}")

    def _current_q12(self) -> np.ndarray:
        if not self.dry_run and self._read_q12 is not None:
            raw = self._read_q12()
            if raw is not None and len(raw) == 12:
                return np.array(raw, dtype=np.float64)
        return self._sim_q12.copy()

    def move_hand_smooth(
        self,
        arm: str,
        target_q6_rad: Sequence[float],
        thumb_lag: int = 0,
    ) -> bool:
        """平滑移动单侧灵巧手。

        thumb_lag > 0: 抓握模式（四指先动，拇指滞后 thumb_lag 步）；
        thumb_lag < 0: 释放模式（拇指先动，四指滞后 |thumb_lag| 步）。
        """
        sl = self._slice(arm)
        q12_start = self._current_q12()
        q6_start = q12_start[sl].copy()
        q6_tgt = np.asarray(target_q6_rad, dtype=np.float64).ravel()
        if q6_tgt.size != 6:
            raise ValueError(f"Expected 6 finger angles, got {q6_tgt.size}")

        N = max(1, self.smooth_steps)
        lag = abs(int(thumb_lag))
        total_steps = N + lag

        for step in range(1, total_steps + 1):
            if thumb_lag > 0:
                a_fingers = _smoothstep(step / float(N))
                a_thumb = _smoothstep((step - lag) / float(N))
            elif thumb_lag < 0:
                a_thumb = _smoothstep(step / float(N))
                a_fingers = _smoothstep((step - lag) / float(N))
            else:
                a_fingers = a_thumb = _smoothstep(step / float(N))

            q6_cmd = q6_start.copy()
            q6_cmd[0:4] = q6_start[0:4] + (q6_tgt[0:4] - q6_start[0:4]) * a_fingers
            q6_cmd[4:6] = q6_start[4:6] + (q6_tgt[4:6] - q6_start[4:6]) * a_thumb

            q12_cmd = q12_start.copy()
            q12_cmd[sl] = q6_cmd
            self._sim_q12 = q12_cmd.copy()

            if not self.dry_run and self._send_q12 is not None:
                self._send_q12(q12_cmd)
                time.sleep(self.step_dt_s)
        return True

    def open(self, arm: str) -> bool:
        return self.move_hand_smooth(arm, self.open_q, thumb_lag=-self.thumb_delay)

    def pregrasp(self, arm: str) -> bool:
        return self.move_hand_smooth(arm, self.pregrasp_q, thumb_lag=0)

    def grasp(self, arm: str) -> bool:
        return self.move_hand_smooth(arm, self.grasp_q, thumb_lag=+self.thumb_delay)

    def release(self, arm: str) -> bool:
        return self.move_hand_smooth(arm, self.pregrasp_q, thumb_lag=-self.thumb_delay)

    def get_state(self, arm: str) -> Dict:
        sl = self._slice(arm)
        q6 = self._current_q12()[sl]
        return {
            "type": "oy_rohand",
            "arm": arm,
            "q_rad": [round(float(v), 4) for v in q6],
            "dry_run": self.dry_run,
        }


class DHGripperEffector(EndEffectorBase):
    """大寰 AG-160-95 二指夹爪驱动（换装大寰夹爪时启用，依赖 1200 DHSdk）。"""

    def __init__(self, cfg: dict, dh_sdk=None, dry_run: bool = True) -> None:
        super().__init__(dry_run=dry_run)
        dcfg = cfg.get("end_effector", {}).get("dh_ag160", {})
        self.open_pos = float(dcfg.get("open_pos", 1.0))
        self.pregrasp_pos = float(dcfg.get("pregrasp_pos", 0.85))
        self.grasp_pos = float(dcfg.get("grasp_pos", 0.25))
        self.force = float(dcfg.get("force", 30.0))
        self._dh = dh_sdk
        self._sim_pos = {"left": self.open_pos, "right": self.open_pos}

    @staticmethod
    def _side(arm: str) -> str:
        a = arm.lower().strip()
        if a in ("left", "left_arm", "l"):
            return "left"
        if a in ("right", "right_arm", "r"):
            return "right"
        raise ValueError(f"Unknown arm: {arm!r}")

    def ensure_init(self) -> bool:
        if self.dry_run or self._dh is None:
            return True
        if not self._dh.Is_Initialized("both"):
            return bool(self._dh.DH_Init("both"))
        return True

    def _set_pos(self, arm: str, pos: float) -> bool:
        side = self._side(arm)
        self._sim_pos[side] = float(pos)
        if self.dry_run or self._dh is None:
            return True
        return bool(self._dh.DH_Control(pos, side=side, force=self.force, wait_inplace=True))

    def open(self, arm: str) -> bool:
        return self._set_pos(arm, self.open_pos)

    def pregrasp(self, arm: str) -> bool:
        return self._set_pos(arm, self.pregrasp_pos)

    def grasp(self, arm: str) -> bool:
        return self._set_pos(arm, self.grasp_pos)

    def release(self, arm: str) -> bool:
        return self._set_pos(arm, self.pregrasp_pos)

    def get_state(self, arm: str) -> Dict:
        side = self._side(arm)
        if not self.dry_run and self._dh is not None:
            st = self._dh.Get_DH_State()
            if st and side in st:
                return {"type": "dh_ag160", "arm": arm, **st[side], "dry_run": False}
        return {"type": "dh_ag160", "arm": arm, "realtime_position": self._sim_pos[side], "dry_run": True}
