# -*- coding: utf-8 -*-
"""临时：抓取构型的手↔桌精确距离（护栏几何）"""
import json, sys, os
import numpy as np, yaml, pinocchio as pin
ROOT="/home/dobotpc2/atom_sorting"; PT="/home/dobotpc2/pipeline_test"
sys.path.insert(0, ROOT); sys.path.insert(0, ROOT+"/atom_skill")
from atom_skill.kinematics import AtomKinematics
from atom_skill.guardrail import Guardrail, table_box_from_depth
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics
from ik_multiseed import solve_best, default_seeds
D=json.load(open(PT+"/cl_measure.json")); P=json.load(open(PT+"/cl_plan.json"))
depth=np.load(PT+"/cl_depth_m.npy").astype(np.float32); H,W=depth.shape
intr=CameraIntrinsics(fx=426.8,fy=426.6,cx=426.0,cy=238.5,width=W,height=H,depth_scale=0.001)
calib_dict=yaml.safe_load(open(ROOT+"/config/calibration.yaml",encoding="utf-8")); calib=CameraExtrinsics(calib_dict)
pose=D["pose"]; T_bc=calib.get_T_base_cam(pose["waist_deg"],pose["head_deg"][0],pose["head_deg"][1])
box=table_box_from_depth(depth,intr,T_bc,down_mm=500.0); x0,x1,y0,y1,zt,zb=box
print("table box x0=%.1f z_top=%.1f"%(x0,zt))
kin=AtomKinematics.from_config(yaml.safe_load(open(ROOT+"/config/robot_config.yaml",encoding="utf-8")))
waist=float(P["waist"]); head=pose["head_deg"]; left=pose["left_arm_deg"]; cur=pose["right_arm_deg"]
def solve(gz):
    poses={"pre_approach":[423.5,-190.8,gz+30.0,0,0,0],
           "approach_side":[423.5,-90.8,gz,0,0,0],
           "grasp":[423.5,-90.8,gz,0,0,0],
           "lift":[423.5,-90.8,gz+120.0,0,0,0]}
    qs={}; seed=cur
    for n,p in poses.items():
        ik,_=solve_best(kin,"right_arm",p,default_seeds("right_arm",seed),waist,position_only=False,pos_tol=1.5)
        qs[n]=[float(v) for v in ik.q_deg]; seed=qs[n]
    return qs
for gz in (18.9,43.7):
    qs=solve(gz); qg=qs["grasp"]
    gr=Guardrail(table_z_mm=zt,table_box=box,policy="warn")
    q=gr._q(waist,left,qg,head)
    pin.forwardKinematics(gr.model,gr.data,q); pin.computeDistances(gr.model,gr.data,gr.geom,gr.gdata,q)
    rows=[]
    for k in range(len(gr.pairs), len(gr.pairs)+len(gr.tbl_pairs)):
        i,j=gr.tbl_pairs[k-len(gr.pairs)]
        d=gr.gdata.distanceResults[k].min_distance*1000
        rows.append((d,gr.names[i],gr.names[j]))
    rows.sort()
    hand=[r for r in rows if "right_o6_hand" in (r[1],r[2])]
    print("gz=%.1f: hand-table %.1f mm   all-table worst %.1f (%s <-> %s)"%(
        gz, hand[0][0] if hand else -1, rows[0][0], rows[0][1], rows[0][2]))
