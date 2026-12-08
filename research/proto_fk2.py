# -*- coding: utf-8 -*-
import math, sys, time
import numpy as np
sys.path.insert(0, r"<团队工作区>/work/offline_pc2/atom_sorting")
import yaml
from atom_skill.kinematics import AtomKinematics, TORSO_Z_M

cfg = yaml.safe_load(open(r"<团队工作区>/work/offline_pc2/atom_sorting/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
chain = kin._chain("right_arm")
tcp = kin.tcp_se3["right_arm"]
AX = {"x":0,"y":1,"z":2}

def fk_jac_scalar(q, waist):
    c, s = math.cos(waist), math.sin(waist)
    # R row-major 3x3
    r00,r01,r02 = c,-s,0.0
    r10,r11,r12 = s, c,0.0
    r20,r21,r22 = 0.0,0.0,1.0
    px,py,pz = 0.0,0.0,TORSO_Z_M
    origins=[None]*7; axes=[None]*7
    for i,(xyz,axis,_,_) in enumerate(chain):
        # p += R @ xyz
        x,y,z = xyz
        px += r00*x + r01*y + r02*z
        py += r10*x + r11*y + r12*z
        pz += r20*x + r21*y + r22*z
        cq, sq = math.cos(q[i]), math.sin(q[i])
        # R = R @ Rj ; Rj axis-aligned
        if axis == "x":
            n00,n01,n02 = r00, r01*cq + r02*sq, -r01*sq + r02*cq
            n10,n11,n12 = r10, r11*cq + r12*sq, -r11*sq + r12*cq
            n20,n21,n22 = r20, r21*cq + r22*sq, -r21*sq + r22*cq
        elif axis == "y":
            n00,n01,n02 = r00*cq - r02*sq, r01, r00*sq + r02*cq
            n10,n11,n12 = r10*cq - r12*sq, r11, r10*sq + r12*cq
            n20,n21,n22 = r20*cq - r22*sq, r21, r20*sq + r22*cq
        else:
            n00,n01,n02 = r00*cq + r01*sq, -r00*sq + r01*cq, r02
            n10,n11,n12 = r10*cq + r11*sq, -r10*sq + r11*cq, r12
            n20,n21,n22 = r20*cq + r21*sq, -r20*sq + r21*cq, r22
        r00,r01,r02,r10,r11,r12,r20,r21,r22 = n00,n01,n02,n10,n11,n12,n20,n21,n22
        origins[i]=(px,py,pz)
        k=AX[axis]
        axes[i]=(n00,n10,n20) if k==0 else ((n01,n11,n21) if k==1 else (n02,n12,n22))
    # TCP
    tx,ty,tz = tcp[:3,3]
    pex = px + r00*tx + r01*ty + r02*tz
    pey = py + r10*tx + r11*ty + r12*tz
    pez = pz + r20*tx + r21*ty + r22*tz
    J = np.empty((6,7))
    for i in range(7):
        zx,zy,zz = axes[i]; ox,oy,oz = origins[i]
        J[0,i] = zy*(pez-oz) - zz*(pey-oy)
        J[1,i] = zz*(pex-ox) - zx*(pez-oz)
        J[2,i] = zx*(pey-oy) - zy*(pex-ox)
        J[3,i] = zx; J[4,i] = zy; J[5,i] = zz
    # T (only needed for error computation; return as numpy 4x4)
    T = np.eye(4)
    T[0,0],T[0,1],T[0,2]=r00,r01,r02
    T[1,0],T[1,1],T[1,2]=r10,r11,r12
    T[2,0],T[2,1],T[2,2]=r20,r21,r22
    T[0,3],T[1,3],T[2,3]=pex,pey,pez
    return J,T

rng = np.random.default_rng(0)
qs = [np.deg2rad(rng.uniform(-90,90,7)) for _ in range(3000)]
waist = math.radians(1.1)
maxd=0.0; maxT=0.0
for q in qs[:200]:
    J0,T0 = kin.geometric_jacobian("right_arm", q, waist_q_rad=waist, use_tcp=True)
    J1,T1 = fk_jac_scalar(q, waist)
    maxd=max(maxd,float(np.max(np.abs(J0-J1))))
    maxT=max(maxT,float(np.max(np.abs(T0-T1))))
print("max jac diff", maxd, "max T diff", maxT)
for label, fn in [("orig", lambda q: kin.geometric_jacobian("right_arm", q, waist_q_rad=waist, use_tcp=True)), ("scalar", lambda q: fk_jac_scalar(q, waist))]:
    t=time.perf_counter()
    for q in qs: fn(q)
    dt=time.perf_counter()-t
    print(label, "%.3f ms/call" % (dt/len(qs)*1000))
