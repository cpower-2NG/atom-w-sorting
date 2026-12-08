# -*- coding: utf-8 -*-
import math, sys, time
import numpy as np
sys.path.insert(0, r"<团队工作区>/work/offline_pc2/atom_sorting")
import yaml
from atom_skill.kinematics import AtomKinematics, TORSO_Z_M, pose6d_mm_deg_to_se3, rot_error_vec, IKResult

cfg = yaml.safe_load(open(r"<团队工作区>/work/offline_pc2/atom_sorting/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
chain = kin._chain("right_arm")
tcp = kin.tcp_se3["right_arm"]
AX = {"x": 0, "y": 1, "z": 2}
import atom_skill.kinematics as K
PREF_Q_RAD = K.PREF_Q_RAD


def fk_jac_scalar(q, waist):
    c, s = math.cos(waist), math.sin(waist)
    r00, r01, r02 = c, -s, 0.0
    r10, r11, r12 = s, c, 0.0
    r20, r21, r22 = 0.0, 0.0, 1.0
    px, py, pz = 0.0, 0.0, TORSO_Z_M
    origins = [None] * 7
    axes = [None] * 7
    for i, (xyz, axis, _, _) in enumerate(chain):
        x, y, z = xyz
        px += r00 * x + r01 * y + r02 * z
        py += r10 * x + r11 * y + r12 * z
        pz += r20 * x + r21 * y + r22 * z
        cq, sq = math.cos(q[i]), math.sin(q[i])
        if axis == "x":
            n00, n01, n02 = r00, r01 * cq + r02 * sq, -r01 * sq + r02 * cq
            n10, n11, n12 = r10, r11 * cq + r12 * sq, -r11 * sq + r12 * cq
            n20, n21, n22 = r20, r21 * cq + r22 * sq, -r21 * sq + r22 * cq
        elif axis == "y":
            n00, n01, n02 = r00 * cq - r02 * sq, r01, r00 * sq + r02 * cq
            n10, n11, n12 = r10 * cq - r12 * sq, r11, r10 * sq + r12 * cq
            n20, n21, n22 = r20 * cq - r22 * sq, r21, r20 * sq + r22 * cq
        else:
            n00, n01, n02 = r00 * cq + r01 * sq, -r00 * sq + r01 * cq, r02
            n10, n11, n12 = r10 * cq + r11 * sq, -r10 * sq + r11 * cq, r12
            n20, n21, n22 = r20 * cq + r21 * sq, -r20 * sq + r21 * cq, r22
        r00, r01, r02, r10, r11, r12, r20, r21, r22 = n00, n01, n02, n10, n11, n12, n20, n21, n22
        origins[i] = (px, py, pz)
        k = AX[axis]
        axes[i] = (n00, n10, n20) if k == 0 else ((n01, n11, n21) if k == 1 else (n02, n12, n22))
    tx, ty, tz = tcp[:3, 3]
    pex = px + r00 * tx + r01 * ty + r02 * tz
    pey = py + r10 * tx + r11 * ty + r12 * tz
    pez = pz + r20 * tx + r21 * ty + r22 * tz
    J = np.empty((6, 7))
    for i in range(7):
        zx, zy, zz = axes[i]
        ox, oy, oz = origins[i]
        J[0, i] = zy * (pez - oz) - zz * (pey - oy)
        J[1, i] = zz * (pex - ox) - zx * (pez - oz)
        J[2, i] = zx * (pey - oy) - zy * (pex - ox)
        J[3, i] = zx
        J[4, i] = zy
        J[5, i] = zz
    T = np.empty((4, 4))
    T[0, 0], T[0, 1], T[0, 2], T[0, 3] = r00, r01, r02, pex
    T[1, 0], T[1, 1], T[1, 2], T[1, 3] = r10, r11, r12, pey
    T[2, 0], T[2, 1], T[2, 2], T[2, 3] = r20, r21, r22, pez
    T[3, 0], T[3, 1], T[3, 2], T[3, 3] = 0.0, 0.0, 0.0, 1.0
    return J, T


def rot_err_scalar(Rc, Rt):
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
        return np.array([0.5 * (a21 - a12), 0.5 * (a02 - a20), 0.5 * (a10 - a01)])
    if abs(math.pi - ang) < 1e-5:
        return rot_error_vec(Rc, Rt)
    s = 2.0 * math.sin(ang)
    return ang * np.array([(a21 - a12) / s, (a02 - a20) / s, (a10 - a01) / s])


def ik_fast(arm, target_pose6d, q_seed_deg=None, waist_q_deg=0.0, use_tcp=True,
            pos_tol_mm=1.0, rot_tol_deg=0.5, position_only=False, max_iters=120,
            damping=0.03, nullspace_weight=0.05, joint_margin_deg=2.0):
    arm = kin._norm_arm(arm)
    chain_ = kin._chain(arm)
    margin = math.radians(joint_margin_deg)
    q_lo = np.array([c[2] + margin for c in chain_], dtype=np.float64)
    q_hi = np.array([c[3] - margin for c in chain_], dtype=np.float64)
    T_tgt = pose6d_mm_deg_to_se3(target_pose6d)
    p_tgt = T_tgt[:3, 3]
    R_tgt = T_tgt[:3, :3]
    waist_rad = math.radians(waist_q_deg)
    q_pref = PREF_Q_RAD[arm]
    seeds = []
    if q_seed_deg is not None:
        seeds.append(np.clip(np.deg2rad(q_seed_deg), q_lo, q_hi))
    seeds.append(np.clip(q_pref.copy(), q_lo, q_hi))
    s_sign = 1.0 if arm == "left_arm" else -1.0
    seeds.append(np.clip(np.deg2rad([-15.0, 20.0 * s_sign, 15.0 * s_sign, -45.0, 0.0, 0.0, 0.0]), q_lo, q_hi))
    seeds.append(np.clip(np.deg2rad([25.0, 5.0 * s_sign, -15.0 * s_sign, -20.0, 15.0 * s_sign, 0.0, 0.0]), q_lo, q_hi))
    best = None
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
            J, T_cur = fk_jac_scalar(q, waist_rad)
            e_p = p_tgt - T_cur[:3, 3]
            pos_err_mm = float(np.linalg.norm(e_p) * 1000.0)
            if position_only:
                if pos_err_mm <= pos_tol_mm:
                    return IKResult(True, q.copy(), np.rad2deg(q), pos_err_mm, 0.0, it, "converged")
                e_r = None
            else:
                e_r = rot_err_scalar(T_cur[:3, :3], R_tgt)
                rot_err_deg = math.degrees(float(np.linalg.norm(e_r)))
                if pos_err_mm <= pos_tol_mm and rot_err_deg <= rot_tol_deg:
                    return IKResult(True, q.copy(), np.rad2deg(q), pos_err_mm, rot_err_deg, it, "converged")
            if position_only:
                Je = J[:3, :]
                ee = e_p
                lam2 = damping * damping
                JJt = Je @ Je.T + lam2 * np.eye(3)
                Jp = np.linalg.solve(JJt, Je).T
            else:
                W = np.diag([w_pos, w_pos, w_pos, w_rot, w_rot, w_rot])
                Je = W @ J
                ee = W @ np.concatenate([e_p, e_r])
                lam = max(0.005, min(damping, 0.01 + 0.1 * float(np.linalg.norm(ee))))
                JJt = Je @ Je.T + (lam * lam) * np.eye(6)
                Jp = np.linalg.solve(JJt, Je).T
            dq_task = Jp @ ee
            dq_null = nullspace_weight * (q_null_ref - q)
            dq = dq_task + dq_null - Jp @ (Je @ dq_null)
            mx = float(np.max(np.abs(dq)))
            if mx > 0.25:
                dq *= 0.25 / mx
            q = np.clip(q + dq, q_lo, q_hi)
        cand = IKResult(False, q.copy(), np.rad2deg(q), pos_err_mm,
                        0.0 if position_only else rot_err_deg, iters_done,
                        "not converged (pos=%.2fmm, rot=%.2fdeg)" % (pos_err_mm, rot_err_deg))
        if best is None or (cand.pos_err_mm + cand.rot_err_deg) < (best.pos_err_mm + best.rot_err_deg):
            best = cand
    return best


# compare on random reachable targets
rng = np.random.default_rng(1)
cases = []
for _ in range(120):
    qseed = np.deg2rad(rng.uniform(-100, 100, 7))
    p = kin.fk_arm_pose("right_arm", np.rad2deg(qseed), waist_q_deg=1.0, use_tcp=True)
    p[0] += rng.uniform(-80, 80)
    p[1] += rng.uniform(-80, 80)
    p[2] += rng.uniform(-50, 80)
    p[3:] = [0, 0, rng.uniform(-40, 40)]
    cases.append(([float(v) for v in p], qseed, bool(rng.choice([True, False]))))

maxq = 0.0
maxpos = 0.0
diffs = 0
both = 0
for pose, qseed, posonly in cases:
    r0 = kin.ik_arm("right_arm", pose, q_seed_deg=np.rad2deg(qseed), waist_q_deg=1.0, use_tcp=True,
                    position_only=posonly, max_iters=200)
    r1 = ik_fast("right_arm", pose, q_seed_deg=np.rad2deg(qseed), waist_q_deg=1.0, use_tcp=True,
                 position_only=posonly, max_iters=200)
    if r0.success and r1.success:
        both += 1
        d = float(np.max(np.abs(np.asarray(r0.q_deg) - np.asarray(r1.q_deg))))
        maxq = max(maxq, d)
        maxpos = max(maxpos, abs(r0.pos_err_mm - r1.pos_err_mm))
        if d > 1e-6:
            diffs += 1
    elif r0.success != r1.success:
        diffs += 1
print("both converged", both, "diff>1e-6", diffs, "max q diff", maxq, "max pos diff", maxpos)

t = time.perf_counter()
for pose, qseed, posonly in cases[:80]:
    kin.ik_arm("right_arm", pose, q_seed_deg=np.rad2deg(qseed), waist_q_deg=1.0, use_tcp=True,
               position_only=posonly, max_iters=200)
t0 = time.perf_counter() - t
t = time.perf_counter()
for pose, qseed, posonly in cases[:80]:
    ik_fast("right_arm", pose, q_seed_deg=np.rad2deg(qseed), waist_q_deg=1.0, use_tcp=True,
            position_only=posonly, max_iters=200)
t1 = time.perf_counter() - t
print("orig %.1f ms/solve, fast %.1f ms/solve, speedup %.1fx" % (t0 / 80 * 1000, t1 / 80 * 1000, t0 / t1))
