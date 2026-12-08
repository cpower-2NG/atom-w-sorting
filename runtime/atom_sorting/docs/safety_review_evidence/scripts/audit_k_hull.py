# -*- coding: utf-8 -*-
"""审查脚本 K（纯计算，只读）：凸包几何 + 桌面环境体，测精度与速度。

  K1 每个连杆用 trimesh 凸包替换网格（保守包络），比较与原始网格的最近距离
  K2 同一 ACM 下凸包距离查询耗时（200 点轨迹需要多久）
  K3 加一张桌面 box（基座系，z=-48.6mm），测臂/手到桌面的最近距离与耗时
  K4 用凸包复现"抓取姿态"的手-桌净空，与 b_clearance 的球形包络结果对照
不碰相机、不碰 DDS、不改项目文件。
"""
import json
import math
import sys
import time

import numpy as np

ROOT = "/home/dobotpc2/atom_sorting"
URDF = "/home/dobotpc2/atom-w-p2-local.urdf"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
import pinocchio as pin  # noqa: E402
import trimesh  # noqa: E402
import hppfcl  # noqa: E402

model = pin.buildModelFromUrdf(URDF)
geom = pin.buildGeomFromUrdf(model, URDF, pin.GeometryType.COLLISION)
data = model.createData()


def q_from(waist, left7, right7, head, hips=(-22.671, 77.24, -54.396)):
    q = pin.neutral(model)
    pairs = [("crus_pitch_joint", hips[0]), ("thigh_pitch_joint", hips[1]), ("plevis_pitch_joint", hips[2]),
             ("body_yaw_joint", waist), ("head_yaw_joint", head[0]), ("head_pitch_joint", head[1])]
    for side, arr in (("left", left7), ("right", right7)):
        for i, nm in enumerate(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                                "elbow_roll", "wrist_pitch", "wrist_yaw")):
            pairs.append(("%s_%s_joint" % (side, nm), arr[i]))
    for nm, deg in pairs:
        q[model.idx_qs[model.getJointId(nm)]] = math.radians(deg)
    return q


print("=" * 96)
print("K1  凸包替换（每个连杆一个凸包）")
print("=" * 96)
geom_h = pin.GeometryModel()
t0 = time.time()
info = []
for go in geom.geometryObjects:
    path = go.meshPath
    if not path or not path.lower().endswith((".stl", ".dae", ".obj")):
        continue
    m = trimesh.load(path, force="mesh", process=False)
    hull = m.convex_hull
    V = np.array(hull.vertices, dtype=float)
    F = np.array(hull.faces, dtype=int)
    Vv = hppfcl.StdVec_Vec3f()
    for v in V:
        Vv.append(np.array(v, dtype=float))
    Tt = hppfcl.StdVec_Triangle()
    for a, b, c in F:
        Tt.append(hppfcl.Triangle(int(a), int(b), int(c)))
    shape = hppfcl.Convex(Vv, Tt)
    gob = pin.GeometryObject(go.name, go.parentJoint, go.parentFrame, go.placement, shape)
    geom_h.addGeometryObject(gob)
    info.append((go.name, len(m.vertices), len(V), m.volume, hull.volume))
print("  构建 %.1fs  原始顶点合计 %d -> 凸包顶点合计 %d" % (
    time.time() - t0, sum(i[1] for i in info), sum(i[2] for i in info)))
print("  凸包体积膨胀最大的 5 个连杆：")
for name, nv0, nv1, vol0, vol1 in sorted(info, key=lambda x: (x[4] / max(1e-9, x[3])), reverse=True)[:5]:
    print("    %-42s %6.0f cm3 -> %6.0f cm3  (x%.2f)" % (name.replace("_0", ""), vol0 / 1e3, vol1 / 1e3, vol1 / max(1e-9, vol0)))

print()
print("=" * 96)
print("K2  距离查询：凸包 vs 网格（同一 ACM）")
print("=" * 96)
names = [g.name for g in geom_h.geometryObjects]
orig = {g.name: i for i, g in enumerate(geom.geometryObjects)}


def joint_of(nm):
    return geom.geometryObjects[orig[nm]].parentJoint


def cluster(nm):
    if "ag95" in nm:
        return "grip_" + ("L" if nm.startswith("left") else "R")
    if "camera_bracket" in nm or nm.startswith("head_"):
        return "headgrp"
    return None


def excluded(a, b):
    ca, cb = cluster(a), cluster(b)
    if ca and ca == cb:
        return True
    ja, jb = joint_of(a), joint_of(b)
    if ja == jb:
        return True
    if model.parents[jb] == ja or model.parents[ja] == jb:
        return True
    if model.parents[model.parents[jb]] == ja or model.parents[model.parents[ja]] == jb:
        return True
    return False


hpairs = [(i, j) for i in range(len(names)) for j in range(i + 1, len(names)) if not excluded(names[i], names[j])]
geom_h.removeAllCollisionPairs()
for i, j in hpairs:
    geom_h.addCollisionPair(pin.CollisionPair(i, j))
gdh = geom_h.createData()

q = q_from(-12.46, [4.44, 1.37, -16.13, 98.16, -38.69, -23.69, -22.35],
           [6.33, -5.24, -7.24, 76.63, 9.64, -7.66, 16.49], [-2.7, 39.75])
pin.forwardKinematics(model, data, q)
pin.computeDistances(model, data, geom_h, gdh, q)
dh = np.array([d.min_distance for d in gdh.distanceResults])
t0 = time.time()
N = 30
for _ in range(N):
    pin.computeDistances(model, data, geom_h, gdh, q)
t_h = (time.time() - t0) / N
print("  凸包: %d 对  最小 %+7.1f mm  单次 %6.3f ms  200 点预计 %.2f s" % (len(hpairs), dh.min() * 1000, t_h * 1000, t_h * 200))

mpairs = [(orig[names[i]], orig[names[j]]) for i, j in hpairs]
geom.removeAllCollisionPairs()
for i, j in mpairs:
    geom.addCollisionPair(pin.CollisionPair(i, j))
gdm = geom.createData()
t0 = time.time()
pin.computeDistances(model, data, geom, gdm, q)
t_m = time.time() - t0
dm = np.array([d.min_distance for d in gdm.distanceResults])
print("  网格: %d 对  最小 %+7.1f mm  单次 %6.1f ms" % (len(mpairs), dm.min() * 1000, t_m * 1000))

res = []
for k, d in enumerate(gdm.distanceResults):
    i, j = mpairs[k]
    res.append((d.min_distance * 1000, geom.geometryObjects[i].name, geom.geometryObjects[j].name))
res.sort()
print("  网格最近 5 对：")
for dd, a, b in res[:5]:
    print("     %7.1f mm  %-40s %-40s" % (dd, a, b))
rh = []
for k, d in enumerate(gdh.distanceResults):
    i, j = hpairs[k]
    rh.append((d.min_distance * 1000, geom_h.geometryObjects[i].name, geom_h.geometryObjects[j].name))
rh.sort()
print("  凸包最近 5 对：")
for dd, a, b in rh[:5]:
    print("     %7.1f mm  %-40s %-40s" % (dd, a, b))
print("  -> 凸包最小距离应 <= 网格（保守），差值为包络保守量")

print()
print("=" * 96)
print("K3  加入桌面 box（基座系 z=-48.6mm，900x1200x30mm，中心 x=+450）")
print("=" * 96)
TZ = -48.6
table_shape = hppfcl.Box(0.9, 1.2, 0.03)
table_place = pin.SE3(np.eye(3), np.array([0.45, 0.0, (TZ - 15.0) / 1000.0]))
table_go = pin.GeometryObject("table_box", 0, 0, table_place, table_shape)
geom_ht = pin.GeometryModel()
for go in geom_h.geometryObjects:
    geom_ht.addGeometryObject(go)
tbl_id = len(geom_ht.geometryObjects)
geom_ht.addGeometryObject(table_go)
tpairs = [(i, tbl_id) for i in range(tbl_id)]
geom_ht.removeAllCollisionPairs()
for i, j in hpairs:
    geom_ht.addCollisionPair(pin.CollisionPair(i, j))
for i in tpairs:
    geom_ht.addCollisionPair(pin.CollisionPair(i, tbl_id))
gdt = geom_ht.createData()
t0 = time.time()
pin.computeDistances(model, data, geom_ht, gdt, q)
t_first = time.time() - t0
t0 = time.time()
N = 30
for _ in range(N):
    pin.computeDistances(model, data, geom_ht, gdt, q)
t_t = (time.time() - t0) / N
res_t = []
for k, d in enumerate(gdt.distanceResults):
    i, j = hpairs[k] if k < len(hpairs) else (tpairs[k - len(hpairs)][0], tbl_id)
    res_t.append((d.min_distance * 1000, geom_ht.geometryObjects[i].name, geom_ht.geometryObjects[j].name))
res_t.sort()
print("  自碰撞 %d 对 + 环境 %d 对  单次 %6.3f ms  200 点预计 %.2f s" % (len(hpairs), len(tpairs), t_t * 1000, t_t * 200))
print("  最近 5 对（含桌面）：")
for dd, a, b in res_t[:5]:
    print("     %7.1f mm  %-40s %-40s" % (dd, a, b))
tbl = [x for x in res_t if x[2] == "table_box"][:4]
print("  离桌面最近的 4 个连杆：")
for dd, a, b in tbl:
    print("     %7.1f mm  %s" % (dd, a))

print()
print("=" * 96)
print("K4  抓取姿态下的手-桌净空（凸包，含掌部）")
print("=" * 96)
sp = json.load(open("/home/dobotpc2/pipeline_test/sorting_plan.json"))
t0_ = sp["tasks"][0]
for stage in ("pre_approach", "grasp", "lift"):
    s = t0_["pick"]["stages"].get(stage) or {}
    if not s.get("q_deg"):
        continue
    qs = q_from(sp["state"]["waist_deg"], t0_["place"]["stages"].get("transit_high", {}).get("q_deg") or sp["state"]["left_arm_deg"],
                s["q_deg"], sp["state"]["head_deg"])
    pin.forwardKinematics(model, data, qs)
    pin.computeDistances(model, data, geom_ht, gdt, qs)
    rr = []
    for k, d in enumerate(gdt.distanceResults):
        if k < len(hpairs):
            continue
        i = tpairs[k - len(hpairs)][0]
        rr.append((d.min_distance * 1000, geom_ht.geometryObjects[i].name))
    rr.sort()
    print("  %-13s 离桌面最近: %7.1f mm  (%s)   离桌面最近的前2: %s" % (
        stage, rr[0][0], rr[0][1].replace("_0", ""), [(round(a, 1), b.replace("_0", "")) for a, b in rr[:2]]))
print("\n[脚本 K 结束 · 纯计算，未触碰相机/DDS]")
