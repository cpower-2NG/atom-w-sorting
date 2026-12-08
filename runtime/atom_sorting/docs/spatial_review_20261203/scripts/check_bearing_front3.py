# -*- coding: utf-8 -*-
"""临时：body_yaw 下段（大轴承）最前端，逐 z 细带"""
import json, sys, os
import numpy as np, pinocchio as pin, trimesh, yaml
ROOT="/home/dobotpc2/atom_sorting"; URDF="/home/dobotpc2/atom-w-p2-local.urdf"; PT="/home/dobotpc2/pipeline_test"
sys.path.insert(0, ROOT); sys.path.insert(0, ROOT+"/atom_skill")
D=json.load(open(PT+"/cl_measure.json")); pose=D["pose"]
model=pin.buildModelFromUrdf(URDF); q=pin.neutral(model)
MAP={"crus_pitch_joint":-22.68,"thigh_pitch_joint":78.28,"plevis_pitch_joint":-54.7,
     "body_yaw_joint":pose["waist_deg"],"head_yaw_joint":pose["head_deg"][0],"head_pitch_joint":pose["head_deg"][1]}
for nm,a in MAP.items(): q[model.joints[model.getJointId(nm)].idx_q]=np.radians(a)
data=model.createData(); pin.forwardKinematics(model,data,q); pin.updateFramePlacements(model,data)
gmodel=pin.buildGeomFromUrdf(model,URDF,pin.GeometryType.VISUAL); gdata=gmodel.createData(); pin.updateGeometryPlacements(model,data,gmodel,gdata,q)
pelvis=float(data.oMf[model.getFrameId("plevis_pitch_link")].translation[0]*1000)
body=float(data.oMf[model.getFrameId("body_yaw_link")].translation[0]*1000)
bodyz=float(data.oMf[model.getFrameId("body_yaw_link")].translation[2]*1000)
i=next(k for k,g in enumerate(gmodel.geometryObjects) if g.name=="body_yaw_link_0")
go=gmodel.geometryObjects[i]; m=trimesh.load(go.meshPath,force='mesh',process=False); V=np.asarray(m.vertices)
T=gdata.oMg[i]; Vw=((T.rotation@V.T).T+T.translation)*1000
edge=564.4
print("pelvis axis x=%.1f body_yaw axis x=%.1f z=%.1f; table edge x=%.1f"%(pelvis,body,bodyz,edge))
for z0,z1 in ((597,620),(620,650),(650,680),(680,700),(700,730),(730,760),(760,800),(800,850),(850,900)):
    msk=(Vw[:,2]>=z0)&(Vw[:,2]<z1)
    if not msk.sum(): continue
    xm=float(Vw[msk,0].max()); p=Vw[msk][np.argmax(Vw[msk,0])]
    print("  z[%3d,%3d] n=%6d xmax=%7.1f front->edge=%7.1f  point=[%.0f %.0f %.0f]"%(z0,z1,msk.sum(),xm,edge-xm,p[0],p[1],p[2]))
# 最接近 23cm 的点
target=edge-230.0
msk=(np.abs(Vw[:,0]-target)<6.0)
print("\n  x near %.1f (front->edge 230): %d points, z range [%.0f, %.0f]"%(target,msk.sum(),Vw[msk,2].min() if msk.sum() else -1,Vw[msk,2].max() if msk.sum() else -1))
