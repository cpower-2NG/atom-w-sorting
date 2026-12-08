# -*- coding: utf-8 -*-
"""临时：80cm 桌面 + 桌面箱体 + 抓取高度验证（只读）"""
import json, sys, os, math
import numpy as np, yaml, pinocchio as pin
ROOT="/home/dobotpc2/atom_sorting"
URDF="/home/dobotpc2/atom-w-p2-local.urdf"
PT="/home/dobotpc2/pipeline_test"
sys.path.insert(0, ROOT); sys.path.insert(0, ROOT+"/atom_skill")
from atom_skill.kinematics import AtomKinematics
from atom_skill.guardrail import Guardrail, table_box_from_depth
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac
from ik_multiseed import solve_best, default_seeds

D=json.load(open(PT+"/cl_measure.json")); P=json.load(open(PT+"/cl_plan.json"))
depth=np.load(PT+"/cl_depth_m.npy").astype(np.float32); H,W=depth.shape
intr=CameraIntrinsics(fx=426.8,fy=426.6,cx=426.0,cy=238.5,width=W,height=H,depth_scale=0.001)
calib_dict=yaml.safe_load(open(ROOT+"/config/calibration.yaml",encoding="utf-8"))
calib=CameraExtrinsics(calib_dict); pose=D["pose"]
T_bc=calib.get_T_base_cam(pose["waist_deg"],pose["head_deg"][0],pose["head_deg"][1])
box=table_box_from_depth(depth,intr,T_bc,down_mm=500.0)
x0,x1,y0,y1,zt,zb=box
print("== 桌面箱体 ==")
print("  x[%.1f, %.1f]  y[%.1f, %.1f]  z_top=%.1f  z_bottom=%.1f (骨盆系 mm)"%(x0,x1,y0,y1,zt,zb))
print("  体积 %.3f m^3  向下 %.0f mm" % ((x1-x0)*(y1-y0)*(zt-zb)/1e9, zt-zb))

# 当前姿态的 URDF 地面（轮底）
q17=np.array(pose["right_arm_deg"]); ql=np.array([-0.39582163095474243,1.3662700653076172,-0.9546397924423218])
q17_all=np.array([pose["waist_deg"],*pose["left_arm_deg"],*pose["right_arm_deg"],*pose["head_deg"]])
model=pin.buildModelFromUrdf(URDF); q=pin.neutral(model)
MAP={"crus_pitch_joint":-22.68,"thigh_pitch_joint":78.28,"plevis_pitch_joint":-54.7,
     "body_yaw_joint":pose["waist_deg"],"head_yaw_joint":pose["head_deg"][0],"head_pitch_joint":pose["head_deg"][1]}
for i,nm in enumerate(["left_shoulder_pitch_joint","left_shoulder_roll_joint","left_shoulder_yaw_joint","left_elbow_pitch_joint","left_elbow_roll_joint","left_wrist_pitch_joint","left_wrist_yaw_joint"]): MAP[nm]=pose["left_arm_deg"][i]
for i,nm in enumerate(["right_shoulder_pitch_joint","right_shoulder_roll_joint","right_shoulder_yaw_joint","right_elbow_pitch_joint","right_elbow_roll_joint","right_wrist_pitch_joint","right_wrist_yaw_joint"]): MAP[nm]=pose["right_arm_deg"][i]
for nm,a in MAP.items(): q[model.joints[model.getJointId(nm)].idx_q]=np.radians(a)
data=model.createData(); pin.forwardKinematics(model,data,q); pin.updateFramePlacements(model,data)
gmodel=pin.buildGeomFromUrdf(model,URDF,pin.GeometryType.VISUAL); gdata=gmodel.createData()
pin.updateGeometryPlacements(model,data,gmodel,gdata,q)
import trimesh
floor=1e9
for i,go in enumerate(gmodel.geometryObjects):
    if "ag95" in go.name.lower() or not go.meshPath or not os.path.exists(go.meshPath): continue
    m=trimesh.load(go.meshPath,force='mesh',process=False); V=np.asarray(m.vertices)
    T=gdata.oMg[i]; Vw=(T.rotation@V.T).T+T.translation
    floor=min(floor,float(Vw[:,2].min()*1000))
pelvis_z=float(data.oMf[model.getFrameId("plevis_pitch_link")].translation[2]*1000)
table_root=pelvis_z+zt
print("\n== 80cm 对齐 ==")
print("  pelvis root z = %.1f  轮底(URDF) z = %.1f"%(pelvis_z,floor))
print("  桌面箱体顶 root z = %.1f"%table_root)
print("  桌面高于轮底 = %.1f mm"%(table_root-floor))
print("  若桌面实际 800mm -> 实际地面 z = %.1f mm（比轮底低 %.1f mm）"%(table_root-800, floor-(table_root-800)))
print("  瓶底 root z = %.1f -> 高于实际地面 %.1f mm"%(pelvis_z+(-29.8), pelvis_z-29.8-(table_root-800)))
print("  cvol tz = %.1f mm（比箱体顶低 %.1f mm）"%(D["table_z"], zt-D["table_z"]))

# 护栏：当前 gz=18.9 vs 推荐 gz=43.7
kin=AtomKinematics.from_config(yaml.safe_load(open(ROOT+"/config/robot_config.yaml",encoding="utf-8")))
waist=float(P["waist"]); head=pose["head_deg"]; left=pose["left_arm_deg"]; cur=pose["right_arm_deg"]
N=json.load(open(PT+"/natural_pose.json")); Wp=json.load(open(PT+"/path_preapproach.json"))["waypoints"]
def solve_stages(gz):
    poses={"pre_approach":[423.5,-190.8,gz+30.0,0,0,0],
           "approach_side":[423.5,-90.8,gz,0,0,0],
           "grasp":[423.5,-90.8,gz,0,0,0],
           "lift":[423.5,-90.8,gz+120.0,0,0,0]}
    qs={}; seed=cur
    for n,p in poses.items():
        ik,_=solve_best(kin,"right_arm",p,default_seeds("right_arm",seed),waist,position_only=False,pos_tol=1.5)
        if ik is None or not ik.success:
            print("  IK FAIL",n,ik.message if ik else "none"); return None,None
        qs[n]=[float(v) for v in ik.q_deg]; seed=qs[n]
    p_t=kin.fk_arm_pose("right_arm",qs["grasp"],waist_q_deg=waist,use_tcp=True)
    return qs,p_t
for gz,tag in ((18.9,"当前 gz=18.9"),(43.7,"推荐 gz=43.7（桌面上 75mm）")):
    qs,p_t=solve_stages(gz)
    if qs is None: continue
    gr=Guardrail(table_z_mm=zt,table_box=box,policy="warn")
    chain=[cur,N["right"],Wp[1],Wp[2],qs["pre_approach"],qs["approach_side"],qs["grasp"],qs["lift"]]
    r=gr.check_arm_path("right_arm",chain,left,waist,head,steps_per_seg=20)
    w=r.get("worst") or {}
    # 单看抓取段
    r2=gr.check_arm_path("right_arm",[qs["pre_approach"],qs["approach_side"],qs["grasp"],qs["lift"]],left,waist,head,steps_per_seg=20)
    w2=r2.get("worst") or {}
    print("\n== %s =="%tag)
    print("  抓取 TCP = [%.1f %.1f %.1f]  掌心距箱体顶 %.1f mm"%(p_t[0],p_t[1],p_t[2],p_t[2]-zt))
    print("  整链: min=%+.1f mm  %s  ok=%s blocked=%s"%(r["min_mm"]," <-> ".join(w["pair"]) if w.get("pair") else "-",r["ok"],r["blocked"]))
    print("  抓取段: min=%+.1f mm  %s  ok=%s blocked=%s"%(r2["min_mm"]," <-> ".join(w2["pair"]) if w2.get("pair") else "-",r2["ok"],r2["blocked"]))
