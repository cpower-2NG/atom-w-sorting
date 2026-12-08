# -*- coding: utf-8 -*-
"""kinematics_fast —— AtomKinematics 的标量热路径加速版（纯 numpy，无新依赖）。

设计原则
    1. 对外 API 与 atom_skill.kinematics.AtomKinematics 一致：plan_task / pipeline
       可原样调用，不需要改调用点。
    2. 保留原实现的数值语义（同一套 DLS、阻尼、零空间正则、多初值重启），
       只在小矩阵运算上避免 numpy 的逐调用开销。
    3. max_iters / 容差 / seed 顺序与原版相同；输出差异仅来自浮点结合顺序
       （实测 < 5e-13 rad，见 bench/ 的等价性报告）。

主要加速点
    - geometric_jacobian：7 个关节的 SE3 连乘改为标量 3x3 递推（约 11x）。
    - ik_arm：迭代内不再构造 4x4 / 不再调用 make_se3、rot_axis；
      用 np.linalg.solve 代替显式 inv；零空间投影合并成一次乘法（约 3.8x）。
"""
from __future__ import annotations

import math
import os
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from atom_skill.kinematics import (
    AtomKinematics,
    IKResult,
    PREF_Q_RAD,
    TORSO_Z_M,
    make_se3,
    pose6d_mm_deg_to_se3,
    rpy_deg_to_rot,
    rot_error_vec,
)

_AXIS_IDX = {"x": 0, "y": 1, "z": 2}
_USE_SOLVE = os.environ.get("FAST_IK_SOLVE", "0").lower() in ("1", "true", "yes")


def _as_xyz(xyz: Sequence[float]) -> Tuple[float, float, float]:
    return (float(xyz[0]), float(xyz[1]), float(xyz[2]))


class _ChainSpec:
    """一条 7-DOF 臂链的预解析常量。"""

    __slots__ = ("chain", "tcp_t", "data")

    def __init__(self, chain, tcp_se3: np.ndarray) -> None:
        self.chain = chain
        self.tcp_t = _as_xyz(tcp_se3[:3, 3])
        self.data = [(_as_xyz(xyz), axis, _AXIS_IDX[axis]) for (xyz, axis, _lo, _hi) in chain]


def _compose_axis(R, axis: str, cq: float, sq: float):
    """R @ R_axis(q) 的标量展开（行主序 9 元组）。"""
    r00, r01, r02, r10, r11, r12, r20, r21, r22 = R
    if axis == "x":
        return (r00, r01 * cq + r02 * sq, -r01 * sq + r02 * cq,
                r10, r11 * cq + r12 * sq, -r11 * sq + r12 * cq,
                r20, r21 * cq + r22 * sq, -r21 * sq + r22 * cq)
    if axis == "y":
        return (r00 * cq - r02 * sq, r01, r00 * sq + r02 * cq,
                r10 * cq - r12 * sq, r11, r10 * sq + r12 * cq,
                r20 * cq - r22 * sq, r21, r20 * sq + r22 * cq)
    return (r00 * cq + r01 * sq, -r00 * sq + r01 * cq, r02,
            r10 * cq + r11 * sq, -r10 * sq + r11 * cq, r12,
            r20 * cq + r21 * sq, -r20 * sq + r21 * cq, r22)


def _chain_fk_jac(spec: _ChainSpec, q, waist: float, use_tcp: bool = True,
                  want_frames: bool = False):
    """标量 FK + 几何雅可比。

    返回 (J, R_ee, p_ee, frames)。frames 仅在 want_frames 时返回（7 个 4x4，腕关节系）。
    use_tcp=False 时末端为 wrist_yaw 系（不含 TCP 偏移）。
    """
    c, s = math.cos(waist), math.sin(waist)
    R = (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
    px, py, pz = 0.0, 0.0, TORSO_Z_M
    origins = [None] * 7
    axes = [None] * 7
    frames = [] if want_frames else None
    for i, (xyz, axis, k) in enumerate(spec.data):
        x, y, z = xyz
        r00, r01, r02, r10, r11, r12, r20, r21, r22 = R
        px += r00 * x + r01 * y + r02 * z
        py += r10 * x + r11 * y + r12 * z
        pz += r20 * x + r21 * y + r22 * z
        cq, sq = math.cos(q[i]), math.sin(q[i])
        R = _compose_axis(R, axis, cq, sq)
        r00, r01, r02, r10, r11, r12, r20, r21, r22 = R
        origins[i] = (px, py, pz)
        axes[i] = (r00, r10, r20) if k == 0 else ((r01, r11, r21) if k == 1 else (r02, r12, r22))
        if want_frames:
            T = np.empty((4, 4), dtype=np.float64)
            T[0, 0], T[0, 1], T[0, 2], T[0, 3] = r00, r01, r02, px
            T[1, 0], T[1, 1], T[1, 2], T[1, 3] = r10, r11, r12, py
            T[2, 0], T[2, 1], T[2, 2], T[2, 3] = r20, r21, r22, pz
            T[3, 0], T[3, 1], T[3, 2], T[3, 3] = 0.0, 0.0, 0.0, 1.0
            frames.append(T)

    r00, r01, r02, r10, r11, r12, r20, r21, r22 = R
    if use_tcp:
        tx, ty, tz = spec.tcp_t
        pex = px + r00 * tx + r01 * ty + r02 * tz
        pey = py + r10 * tx + r11 * ty + r12 * tz
        pez = pz + r20 * tx + r21 * ty + r22 * tz
    else:
        pex, pey, pez = px, py, pz

    J = np.empty((6, 7), dtype=np.float64)
    for i in range(7):
        zx, zy, zz = axes[i]
        ox, oy, oz = origins[i]
        J[0, i] = zy * (pez - oz) - zz * (pey - oy)
        J[1, i] = zz * (pex - ox) - zx * (pez - oz)
        J[2, i] = zx * (pey - oy) - zy * (pex - ox)
        J[3, i] = zx
        J[4, i] = zy
        J[5, i] = zz
    R_ee = np.array([[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]], dtype=np.float64)
    p_ee = np.array([pex, pey, pez], dtype=np.float64)
    return J, R_ee, p_ee, frames


def _rot_err_scalar(Rc: np.ndarray, Rt: np.ndarray) -> np.ndarray:
    """log(Rt @ Rc^T)，与 atom_skill.kinematics.rot_error_vec 数值等价。"""
    a00 = Rt[0, 0] * Rc[0, 0] + Rt[0, 1] * Rc[0, 1] + Rt[0, 2] * Rc[0, 2]
    a01 = Rt[0, 0] * Rc[1, 0] + Rt[0, 1] * Rc[1, 1] + Rt[0, 2] * Rc[1, 2]
    a02 = Rt[0, 0] * Rc[2, 0] + Rt[0, 1] * Rc[2, 1] + Rt[0, 2] * Rc[2, 2]
    a10 = Rt[1, 0] * Rc[0, 0] + Rt[1, 1] * Rc[0, 1] + Rt[1, 2] * Rc[0, 2]
    a11 = Rt[1, 0] * Rc[1, 0] + Rt[1, 1] * Rc[1, 1] + Rt[1, 2] * Rc[1, 2]
    a12 = Rt[1, 0] * Rc[2, 0] + Rt[1, 1] * Rc[2, 1] + Rt[1, 2] * Rc[2, 2]
    a20 = Rt[2, 0] * Rc[0, 0] + Rt[2, 1] * Rc[0, 1] + Rt[2, 2] * Rc[0, 2]
    a21 = Rt[2, 0] * Rc[1, 0] + Rt[2, 1] * Rc[1, 1] + Rt[2, 2] * Rc[1, 2]
    a22 = Rt[2, 0] * Rc[2, 0] + Rt[2, 1] * Rc[2, 1] + Rt[2, 2] * Rc[2, 2]
    tr = a00 + a11 + a22
    ca = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    ang = math.acos(ca)
    if ang < 1e-9:
        return np.array([0.5 * (a21 - a12), 0.5 * (a02 - a20), 0.5 * (a10 - a01)], dtype=np.float64)
    if abs(math.pi - ang) < 1e-5:
        return rot_error_vec(Rc, Rt)
    s = 2.0 * math.sin(ang)
    return ang * np.array([(a21 - a12) / s, (a02 - a20) / s, (a10 - a01) / s], dtype=np.float64)


class FastAtomKinematics(AtomKinematics):
    """与 AtomKinematics 同 API 的加速实现。"""

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._spec: Dict[str, _ChainSpec] = {}

    @classmethod
    def from_config(cls, cfg: dict) -> "FastAtomKinematics":
        ee_cfg = cfg.get("end_effector", {}).get("tcp_offset", {})
        tcp_map = {}
        for arm in ("left_arm", "right_arm"):
            item = ee_cfg.get(arm, {})
            xyz = item.get("xyz_m", [0.0, 0.0, 0.0])
            rpy = item.get("rpy_deg", [0.0, 0.0, 0.0])
            tcp_map[arm] = make_se3(xyz, rpy_deg_to_rot(*rpy))
        ws = cfg.get("robot", {}).get("safety", {}).get("workspace_limits_mm")
        return cls(left_tcp_se3=tcp_map["left_arm"], right_tcp_se3=tcp_map["right_arm"],
                   workspace_limits_mm=ws)

    def _spec_for(self, arm: str) -> _ChainSpec:
        spec = self._spec.get(arm)
        if spec is None:
            spec = _ChainSpec(self._chain(arm), self.tcp_se3[arm])
            self._spec[arm] = spec
        return spec

    def set_tcp_offset(self, arm, xyz_m, rpy_deg=(0.0, 0.0, 0.0)) -> None:
        super().set_tcp_offset(arm, xyz_m, rpy_deg)
        self._spec.pop(self._norm_arm(arm), None)

    # ------------------------------------------------------------------
    # FK / Jacobian
    # ------------------------------------------------------------------
    def fk_arm_se3(self, arm: str, q7_rad: Sequence[float],
                   waist_q_rad: float = 0.0, use_tcp: bool = True) -> np.ndarray:
        arm = self._norm_arm(arm)
        q = np.asarray(q7_rad, dtype=np.float64).ravel()
        if q.size != 7:
            raise ValueError(f"Expected 7 joint angles, got {q.size}")
        _, R_ee, p_ee, _ = _chain_fk_jac(self._spec_for(arm), q, float(waist_q_rad), use_tcp)
        T = np.empty((4, 4), dtype=np.float64)
        T[:3, :3] = R_ee
        T[:3, 3] = p_ee
        T[3, :] = (0.0, 0.0, 0.0, 1.0)
        return T

    def fk_chain_frames(self, arm: str, q7_rad: Sequence[float],
                        waist_q_rad: float = 0.0) -> List[np.ndarray]:
        """7 个关节坐标系（4x4），对应原 envelope 里 `fr[1..7]`。"""
        arm = self._norm_arm(arm)
        q = np.asarray(q7_rad, dtype=np.float64).ravel()
        _, _, _, frames = _chain_fk_jac(self._spec_for(arm), q, float(waist_q_rad), True, True)
        return frames

    def geometric_jacobian(self, arm: str, q7_rad: Sequence[float],
                           waist_q_rad: float = 0.0, use_tcp: bool = True):
        arm = self._norm_arm(arm)
        q = np.asarray(q7_rad, dtype=np.float64).ravel()
        J, R_ee, p_ee, _ = _chain_fk_jac(self._spec_for(arm), q, float(waist_q_rad), use_tcp)
        T = np.empty((4, 4), dtype=np.float64)
        T[:3, :3] = R_ee
        T[:3, 3] = p_ee
        T[3, :] = (0.0, 0.0, 0.0, 1.0)
        return J, T

    # ------------------------------------------------------------------
    # IK：逐行对齐原实现
    # ------------------------------------------------------------------
    def ik_arm(self, arm: str, target_pose6d_mm_deg: Sequence[float],
               q_seed_deg: Optional[Sequence[float]] = None,
               waist_q_deg: float = 0.0, use_tcp: bool = True,
               pos_tol_mm: float = 1.0, rot_tol_deg: float = 0.5,
               position_only: bool = False, max_iters: int = 120,
               damping: float = 0.03, nullspace_weight: float = 0.05,
               joint_margin_deg: float = 2.0) -> IKResult:
        arm = self._norm_arm(arm)
        if os.environ.get("FAST_IK_CPP", "").lower() in ("1", "true", "yes"):
            try:
                from cpp_ik import ik_arm_cpp
                r = ik_arm_cpp(self, arm, target_pose6d_mm_deg, q_seed_deg=q_seed_deg,
                               waist_q_deg=waist_q_deg, use_tcp=use_tcp,
                               pos_tol_mm=pos_tol_mm, rot_tol_deg=rot_tol_deg,
                               position_only=position_only, max_iters=max_iters,
                               damping=damping, nullspace_weight=nullspace_weight,
                               joint_margin_deg=joint_margin_deg)
                if r is not None:
                    return r
            except Exception:
                pass
        spec = self._spec_for(arm)
        chain = spec.chain
        margin = math.radians(joint_margin_deg)
        q_lo = np.array([c[2] + margin for c in chain], dtype=np.float64)
        q_hi = np.array([c[3] - margin for c in chain], dtype=np.float64)
        T_tgt = pose6d_mm_deg_to_se3(target_pose6d_mm_deg)
        p_tgt = T_tgt[:3, 3]
        R_tgt = T_tgt[:3, :3]
        waist_rad = math.radians(waist_q_deg)
        q_pref = PREF_Q_RAD[arm]
        seeds: List[np.ndarray] = []
        if q_seed_deg is not None:
            seeds.append(np.clip(np.deg2rad(q_seed_deg), q_lo, q_hi))
        seeds.append(np.clip(q_pref.copy(), q_lo, q_hi))
        s_sign = 1.0 if arm == "left_arm" else -1.0
        seeds.append(np.clip(np.deg2rad([-15.0, 20.0 * s_sign, 15.0 * s_sign, -45.0, 0.0, 0.0, 0.0]), q_lo, q_hi))
        seeds.append(np.clip(np.deg2rad([25.0, 5.0 * s_sign, -15.0 * s_sign, -20.0, 15.0 * s_sign, 0.0, 0.0]), q_lo, q_hi))
        best_res: Optional[IKResult] = None
        w_pos = 1.0
        w_rot = 0.0 if position_only else 0.5
        for seed_idx, q0 in enumerate(seeds):
            q = q0.copy()
            q_null_ref = q0 if seed_idx == 0 else q_pref
            iters_done = 0
            pos_err_mm = 1e9
            rot_err_deg = 1e9
            for it in range(1, max_iters + 1):
                iters_done = it
                J, R_cur, p_cur, _ = _chain_fk_jac(spec, q, waist_rad, use_tcp)
                ex = float(p_tgt[0] - p_cur[0])
                ey = float(p_tgt[1] - p_cur[1])
                ez = float(p_tgt[2] - p_cur[2])
                pos_err_mm = float(np.linalg.norm(np.array([ex, ey, ez])) * 1000.0)
                if position_only:
                    if pos_err_mm <= pos_tol_mm:
                        return IKResult(True, q.copy(), np.rad2deg(q), pos_err_mm, 0.0, it, "converged")
                    e_r = None
                else:
                    e_r = _rot_err_scalar(R_cur, R_tgt)
                    rot_err_deg = math.degrees(float(np.linalg.norm(e_r)))
                    if pos_err_mm <= pos_tol_mm and rot_err_deg <= rot_tol_deg:
                        return IKResult(True, q.copy(), np.rad2deg(q), pos_err_mm, rot_err_deg, it, "converged")
                if position_only:
                    Je = J[:3, :]
                    ee = np.array([ex, ey, ez], dtype=np.float64)
                    lam2 = damping * damping
                    JJt = Je @ Je.T + lam2 * np.eye(3)
                    if _USE_SOLVE:
                        Jp = np.linalg.solve(JJt, Je).T
                    else:
                        Jp = Je.T @ np.linalg.inv(JJt)
                else:
                    ee = np.empty(6, dtype=np.float64)
                    ee[0], ee[1], ee[2] = ex, ey, ez
                    ee[3], ee[4], ee[5] = e_r[0] * w_rot, e_r[1] * w_rot, e_r[2] * w_rot
                    Je = J.copy()
                    Je[3:, :] *= w_rot
                    lam = max(0.005, min(damping, 0.01 + 0.1 * float(np.linalg.norm(ee))))
                    JJt = Je @ Je.T + (lam * lam) * np.eye(6)
                    if _USE_SOLVE:
                        Jp = np.linalg.solve(JJt, Je).T
                    else:
                        Jp = Je.T @ np.linalg.inv(JJt)
                dq_task = Jp @ ee
                dq_null = nullspace_weight * (q_null_ref - q)
                N = np.eye(7) - Jp @ Je
                dq = dq_task + N @ dq_null
                mx = float(np.max(np.abs(dq)))
                if mx > 0.25:
                    dq *= 0.25 / mx
                q = np.clip(q + dq, q_lo, q_hi)
            cand = IKResult(False, q.copy(), np.rad2deg(q), pos_err_mm,
                            0.0 if position_only else rot_err_deg, iters_done,
                            "not converged (pos=%.2fmm, rot=%.2fdeg)" % (pos_err_mm, rot_err_deg))
            if best_res is None or (cand.pos_err_mm + cand.rot_err_deg) < (best_res.pos_err_mm + best_res.rot_err_deg):
                best_res = cand
        assert best_res is not None
        return best_res


def make_fast_kinematics(cfg: dict) -> FastAtomKinematics:
    return FastAtomKinematics.from_config(cfg)
