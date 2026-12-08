# -*- coding: utf-8 -*-
"""cpp_ik —— C ABI 版 7-DOF DLS-IK（ctypes 调用，无 Python ABI 绑定）。

库文件查找顺序：
    ATOM_FAST_KERNELS 环境变量
    <opt_perf>/cpp/build/fast_kernels.dll  (Windows)
    <opt_perf>/cpp/build/fast_kernels.so   (Linux)

编译见 cpp/build.py。导入失败/库缺失时 cpp_available() 返回 False，
FastAtomKinematics.ik_arm 自动回退纯 Python。
"""
from __future__ import annotations

import ctypes
import math
import os
import sys
from typing import Optional, Sequence

import numpy as np

_ROOT = os.environ.get("ATOM_ROOT", "")
if _ROOT and _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from atom_skill.kinematics import IKResult, PREF_Q_RAD

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_AXIS = {"x": 0, "y": 1, "z": 2}
_LIB = None
_LOAD_TRIED = False


def _lib_paths():
    p = os.environ.get("ATOM_FAST_KERNELS")
    if p:
        yield p
    for name in ("fast_kernels.dll", "libfast_kernels.so", "fast_kernels.so"):
        yield os.path.join(HERE, "cpp", "build", name)


def _load():
    global _LIB, _LOAD_TRIED
    if _LOAD_TRIED:
        return _LIB
    _LOAD_TRIED = True
    if os.environ.get("FAST_IK_NO_CPP", "").lower() in ("1", "true", "yes"):
        return None
    for path in _lib_paths():
        if not os.path.exists(path):
            continue
        try:
            lib = ctypes.CDLL(path)
        except Exception:
            continue
        try:
            fn = lib.atom_ik_solve
        except AttributeError:
            continue
        arr7 = ctypes.c_double * 7
        arr3 = ctypes.c_double * 3
        xyz_t = (ctypes.c_double * 3) * 7
        seeds_t = ((ctypes.c_double * 7) * 4)()
        fn.restype = ctypes.c_int
        fn.argtypes = [
            ctypes.POINTER(ctypes.c_double),   # target_pose6
            ctypes.POINTER(ctypes.c_double),   # seeds_deg (4x7 contiguous)
            ctypes.c_int,                       # n_seeds
            ctypes.POINTER(ctypes.c_double),   # q_lo_deg
            ctypes.POINTER(ctypes.c_double),   # q_hi_deg
            ctypes.POINTER(ctypes.c_double),   # q_pref_deg
            ctypes.POINTER(ctypes.c_double),   # xyz (7x3 contiguous)
            ctypes.POINTER(ctypes.c_int),      # axis
            ctypes.POINTER(ctypes.c_double),   # tcp_t
            ctypes.POINTER(ctypes.c_double),   # tcp_R
            ctypes.c_double,                    # waist_deg
            ctypes.c_int,                       # use_tcp
            ctypes.c_int,                       # position_only
            ctypes.c_double,                    # pos_tol_mm
            ctypes.c_double,                    # rot_tol_deg
            ctypes.c_int,                       # max_iters
            ctypes.c_double,                    # damping
            ctypes.c_double,                    # nullspace_weight
            ctypes.POINTER(ctypes.c_double),   # q_out
            ctypes.POINTER(ctypes.c_double),   # pos_err_mm
            ctypes.POINTER(ctypes.c_double),   # rot_err_deg
            ctypes.POINTER(ctypes.c_int),      # iterations
        ]
        _LIB = lib
        return lib
    return None


def cpp_available() -> bool:
    return _load() is not None


def _chain_arrays(kin, arm: str):
    chain = kin._chain(arm)
    xyz = ((ctypes.c_double * 3) * 7)()
    axis = (ctypes.c_int * 7)()
    for i, (p, a, _lo, _hi) in enumerate(chain):
        xyz[i][0], xyz[i][1], xyz[i][2] = float(p[0]), float(p[1]), float(p[2])
        axis[i] = _AXIS[a]
    return xyz, axis


def ik_arm_cpp(kin, arm: str, target_pose6d_mm_deg: Sequence[float],
               q_seed_deg: Optional[Sequence[float]] = None,
               waist_q_deg: float = 0.0, use_tcp: bool = True,
               pos_tol_mm: float = 1.0, rot_tol_deg: float = 0.5,
               position_only: bool = False, max_iters: int = 120,
               damping: float = 0.03, nullspace_weight: float = 0.05,
               joint_margin_deg: float = 2.0) -> Optional[IKResult]:
    """与 FastAtomKinematics.ik_arm 同参数；库不可用时返回 None。"""
    lib = _load()
    if lib is None:
        return None
    arm = kin._norm_arm(arm)
    chain = kin._chain(arm)
    margin = math.radians(joint_margin_deg)
    q_lo = np.array([c[2] + margin for c in chain], dtype=np.float64)
    q_hi = np.array([c[3] - margin for c in chain], dtype=np.float64)
    q_pref = PREF_Q_RAD[arm]
    seeds = []
    if q_seed_deg is not None:
        seeds.append(np.clip(np.deg2rad(q_seed_deg), q_lo, q_hi))
    seeds.append(np.clip(q_pref.copy(), q_lo, q_hi))
    s_sign = 1.0 if arm == "left_arm" else -1.0
    seeds.append(np.clip(np.deg2rad([-15.0, 20.0 * s_sign, 15.0 * s_sign, -45.0, 0.0, 0.0, 0.0]), q_lo, q_hi))
    seeds.append(np.clip(np.deg2rad([25.0, 5.0 * s_sign, -15.0 * s_sign, -20.0, 15.0 * s_sign, 0.0, 0.0]), q_lo, q_hi))
    seeds_deg = np.rad2deg(np.asarray(seeds, dtype=np.float64))

    arr7 = ctypes.c_double * 7
    seeds_t = ((ctypes.c_double * 7) * 4)()
    for i in range(4):
        for j in range(7):
            seeds_t[i][j] = float(seeds_deg[i, j])
    q_lo_t = arr7(*[float(v) for v in np.rad2deg(q_lo)])
    q_hi_t = arr7(*[float(v) for v in np.rad2deg(q_hi)])
    q_pref_t = arr7(*[float(v) for v in np.rad2deg(q_pref)])
    xyz_t, axis_t = _chain_arrays(kin, arm)

    tcp = kin.tcp_se3[arm]
    tcp_t = (ctypes.c_double * 3)()
    tcp_R = (ctypes.c_double * 9)()
    if use_tcp:
        for i in range(3):
            tcp_t[i] = float(tcp[i, 3])
        for i in range(9):
            tcp_R[i] = float(tcp[i // 3, i % 3])

    target = (ctypes.c_double * 6)(*[float(v) for v in target_pose6d_mm_deg])
    q_out = (ctypes.c_double * 7)()
    pos_err = ctypes.c_double(0.0)
    rot_err = ctypes.c_double(0.0)
    iters = ctypes.c_int(0)
    pdouble = ctypes.POINTER(ctypes.c_double)
    ok = lib.atom_ik_solve(ctypes.cast(target, pdouble),
                           ctypes.cast(seeds_t, pdouble), int(len(seeds)),
                           ctypes.cast(q_lo_t, pdouble), ctypes.cast(q_hi_t, pdouble),
                           ctypes.cast(q_pref_t, pdouble),
                           ctypes.cast(xyz_t, pdouble), axis_t, tcp_t, tcp_R,
                           float(waist_q_deg), 1 if use_tcp else 0,
                           1 if position_only else 0,
                           float(pos_tol_mm), float(rot_tol_deg),
                           int(max_iters), float(damping), float(nullspace_weight),
                           q_out, ctypes.byref(pos_err), ctypes.byref(rot_err), ctypes.byref(iters))
    q_deg = np.array([q_out[i] for i in range(7)], dtype=np.float64)
    return IKResult(
        success=bool(ok),
        q_rad=np.deg2rad(q_deg),
        q_deg=q_deg,
        pos_err_mm=float(pos_err.value),
        rot_err_deg=float(rot_err.value),
        iterations=int(iters.value),
        message="converged" if ok else "not converged (cpp)",
    )


def benchmark(n: int = 200, seed: int = 7) -> dict:
    """独立基准：随机可达位姿，比较 ctypes C++ 与纯 Python fast IK。"""
    import time
    import yaml
    from kinematics_fast import FastAtomKinematics
    root = os.environ.get("ATOM_ROOT", "")
    cfg = yaml.safe_load(open(os.path.join(root, "config", "robot_config.yaml"), encoding="utf-8"))
    kin = FastAtomKinematics.from_config(cfg)
    rng = np.random.default_rng(seed)
    cases = []
    for _ in range(n):
        qseed = np.deg2rad(rng.uniform(-100, 100, 7))
        p = kin.fk_arm_pose("right_arm", np.rad2deg(qseed), waist_q_deg=1.0, use_tcp=True)
        p[0] += rng.uniform(-80, 80)
        p[1] += rng.uniform(-80, 80)
        p[2] += rng.uniform(-50, 80)
        p[3:] = [0, 0, rng.uniform(-40, 40)]
        cases.append(([float(v) for v in p], qseed, bool(rng.choice([True, False]))))

    md = 0.0
    mism = 0
    for pose, qs, po in cases:
        a = kin.ik_arm("right_arm", pose, q_seed_deg=np.rad2deg(qs), waist_q_deg=1.0,
                       use_tcp=True, position_only=po, max_iters=200)
        b = ik_arm_cpp(kin, "right_arm", pose, q_seed_deg=np.rad2deg(qs), waist_q_deg=1.0,
                       use_tcp=True, position_only=po, max_iters=200)
        if a.success and b.success:
            md = max(md, float(np.max(np.abs(np.asarray(a.q_deg) - np.asarray(b.q_deg)))))
        if a.success != b.success:
            mism += 1
    t = time.perf_counter()
    for pose, qs, po in cases:
        kin.ik_arm("right_arm", pose, q_seed_deg=np.rad2deg(qs), waist_q_deg=1.0,
                   use_tcp=True, position_only=po, max_iters=200)
    tp = time.perf_counter() - t
    t = time.perf_counter()
    for pose, qs, po in cases:
        ik_arm_cpp(kin, "right_arm", pose, q_seed_deg=np.rad2deg(qs), waist_q_deg=1.0,
                   use_tcp=True, position_only=po, max_iters=200)
    tc = time.perf_counter() - t
    return {"n": n, "max_q_diff_deg": md, "success_mismatch": mism,
            "py_ms_per_solve": tp / n * 1000.0, "cpp_ms_per_solve": tc / n * 1000.0,
            "speedup": tp / tc if tc > 0 else float("inf")}


if __name__ == "__main__":
    print("cpp available:", cpp_available())
    print(benchmark())
