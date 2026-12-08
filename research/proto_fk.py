# -*- coding: utf-8 -*-
import math, sys, time
import numpy as np
sys.path.insert(0, r"<团队工作区>/work/offline_pc2/atom_sorting")
import yaml
from atom_skill.kinematics import AtomKinematics, make_se3, rot_axis, rot_z, TORSO_Z_M

cfg = yaml.safe_load(open(r"<团队工作区>/work/offline_pc2/atom_sorting/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
chain = kin._chain("right_arm")
tcp = kin.tcp_se3["right_arm"]
axis_idx = {"x":0,"y":1,"z":2}

def fk_jac_fast(q7, waist):
    q = q7
    c, s = math.cos(waist), math.sin(waist)
    R = np.array([[c,-s,0.0],[s,c,0.0],[0.0,0.0,1.0]])
    p = np.array([0.0,0.0,TORSO_Z_M])
    origins = np.empty((7,3)); axes = np.empty((7,3))
    for i,(xyz,axis,_,_) in enumerate(chain):
        cq, sq = math.cos(q[i]), math.sin(q[i])
        if axis == "x":
            Rj = np.array([[1.0,0.0,0.0],[0.0,cq,-sq],[0.0,sq,cq]])
        elif axis == "y":
            Rj = np.array([[cq,0.0,sq],[0.0,1.0,0.0],[-sq,0.0,cq]])
        else:
            Rj = np.array([[cq,-sq,0.0],[sq,cq,0.0],[0.0,0.0,1.0]])
        p = p + R @ np.asarray(xyz)
        R = R @ Rj
        origins[i] = p
        axes[i] = R[:, axis_idx[axis]]
    p_ee = p + R @ tcp[:3,3]
    R_ee = R @ tcp[:3,:3]
    J = np.empty((6,7))
    for i in range(7):
        J[:3,i] = np.cross(axes[i], p_ee - origins[i])
        J[3:,i] = axes[i]
    T = np.eye(4); T[:3,:3] = R_ee; T[:3,3] = p_ee
    return J, T

rng = np.random.default_rng(0)
qs = [np.deg2rad(rng.uniform(-90,90,7)) for _ in range(2000)]
waist = math.radians(1.1)
# correctness
maxd=0.0; maxT=0.0
for q in qs[:200]:
    J0,T0 = kin.geometric_jacobian("right_arm", q, waist_q_rad=waist, use_tcp=True)
    J1,T1 = fk_jac_fast(q, waist)
    maxd=max(maxd,float(np.max(np.abs(J0-J1))))
    maxT=max(maxT,float(np.max(np.abs(T0-T1))))
print("max jac diff", maxd, "max T diff", maxT)
# timing
t=time.perf_counter()
for q in qs[:1000]:
    kin.geometric_jacobian("right_arm", q, waist_q_rad=waist, use_tcp=True)
t0=time.perf_counter()-t
t=time.perf_counter()
for q in qs[:1000]:
    fk_jac_fast(q, waist)
t1=time.perf_counter()-t
print("orig %.3f ms/call, fast %.3f ms/call, speedup %.1fx" % (t0, t1, t0/t1))
