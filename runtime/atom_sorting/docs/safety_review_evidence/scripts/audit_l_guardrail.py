# -*- coding: utf-8 -*-
"""审查脚本 L（纯计算，只读）：贴近实机的几何护栏原型。

  - 机身连杆用凸包（URDF 机身网格单位是 m）
  - 排除 URDF 里的 AG95 夹爪（实际装的是 Linker O6；且其 STL 是 mm 单位）
  - 用 177x76.5x40 mm 的盒体代理 O6 掌，挂到两侧 wrist_yaw
  - 加桌面 box（基座系 z=-48.6、900x1200x30）
测：单次距离查询耗时、200 点轨迹耗时、抓取三阶段的手/桌净空。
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
base_geom = pin.buildGeomFromUrdf(model, URDF, pin.GeometryType.COLLISION)
data = model.createData()


def mk_convex(V, F):
    Vv = hppfcl.StdVec_Vec3f()
    for v in V:
        Vv.append(np.array(v, float))
    Tt = hppfcl.StdVec_Triangle()
    for a, b, c in F:
        Tt.append(hppfcl.Triangle(int(a), int(b), int(c)))
    return hppfcl.Convex(Vv, Tt)


# 先确认 hppfcl.Box 的 x/y/z 是全长还是半长
_b = hppfcl.Box(1.0, 1.0, 1.0)
_sp = hppfcl.Sphere(0.1)
_req = hppfcl.DistanceRequest()
_res = hppfcl.DistanceResult()
_d = hppfcl.distance(_b, hppfcl.Transform3f(np.eye(3), np.zeros(3)), _sp,
                     hppfcl.Transform3f(np.eye(3), np.array([2.0, 0.0, 0.0])), _req, _res)
print("[Box 尺寸约定] Box(1,1,1) 对 x=2 处 r=0.1 球的距离 = %.2f  -> %s" % (
    _d, "全长(side)" if abs(_d - 1.4) < 1e-3 else ("半长(half-extent)" if abs(_d - 0.9) < 1e-3 else "未知")))

print("=" * 96)
print("L1  建几何：机身凸包 + O6 代理 + 桌面")
print("=" * 96)
g = pin.GeometryModel()
n_skip = 0
t0 = time.time()
for go in base_geom.geometryObjects:
    nm = go.name
    if "ag95" in nm:
        n_skip += 1
        continue
    if not go.meshPath:
        continue
    m = trimesh.load(go.meshPath, force="mesh", process=False)
    hull = m.convex_hull
    shape = mk_convex(hull.vertices, hull.faces)
    g.addGeometryObject(pin.GeometryObject(nm, go.parentJoint, go.parentFrame, go.placement, shape))
print("  机身连杆 %d 个（跳过 AG95 %d 个）  %.1fs" % (len(g.geometryObjects), n_skip, time.time() - t0))

# O6 掌代理：盒体 177 x 76.5 x 40 mm，沿腕 +X 伸出，中心在 +88.5mm
for side in ("left", "right"):
    jn = "%s_wrist_yaw_joint" % side
    jid = model.getJointId(jn)
    place = pin.SE3(np.eye(3), np.array([0.0885, 0.0, 0.0]))
    box = hppfcl.Box(0.177, 0.0765, 0.040)
    g.addGeometryObject(pin.GeometryObject("%s_o6_hand" % side, jid, model.getJointId(jn), place, box))
n_hand = 2

# 桌面 box
TZ = -48.6
# 桌面：近边 x=250mm，向远端延伸 800mm，宽 1000mm，顶面 z=TZ
tbl_shape = hppfcl.Box(0.80, 1.00, 0.03)
tbl_place = pin.SE3(np.eye(3), np.array([0.65, 0.0, (TZ - 15.0) / 1000.0]))
g.addGeometryObject(pin.GeometryObject("table", 0, 0, tbl_place, tbl_shape))
tbl_id = len(g.geometryObjects) - 1

names = [x.name for x in g.geometryObjects]


def joint_of(nm):
    return g.geometryObjects[names.index(nm)].parentJoint


def cluster(nm):
    if nm.startswith(("left_o6", "right_o6")):
        return "hand_" + nm[0]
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


body_ids = [i for i, n in enumerate(names) if n != "table"]
pairs = [(i, j) for i in body_ids for j in body_ids if i < j and not excluded(names[i], names[j])]
tbl_pairs = [(i, tbl_id) for i in body_ids if "chassis" not in names[i] and "whell" not in names[i]]
g.removeAllCollisionPairs()
for i, j in pairs:
    g.addCollisionPair(pin.CollisionPair(i, j))
for i, _t in tbl_pairs:
    g.addCollisionPair(pin.CollisionPair(i, tbl_id))
gd = g.createData()
print("  自碰撞 %d 对 + 环境 %d 对，共 %d 对" % (len(pairs), len(tbl_pairs), len(pairs) + len(tbl_pairs)))
print("  %-44s %-10s %s" % ("O6 代理", "尺寸mm", "位置"))
print("  %-44s %-10s %s" % ("left_o6_hand / right_o6_hand", "177x76.5x40", "腕 +X 88.5mm 处"))


def q_from(waist, left7, right7, head, hips=(-22.671, 77.24, -54.396)):
    q = pin.neutral(model)
    pairs_ = [("crus_pitch_joint", hips[0]), ("thigh_pitch_joint", hips[1]), ("plevis_pitch_joint", hips[2]),
              ("body_yaw_joint", waist), ("head_yaw_joint", head[0]), ("head_pitch_joint", head[1])]
    for side, arr in (("left", left7), ("right", right7)):
        for i, nm in enumerate(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                                "elbow_roll", "wrist_pitch", "wrist_yaw")):
            pairs_.append(("%s_%s_joint" % (side, nm), arr[i]))
    for nm, deg in pairs_:
        q[model.idx_qs[model.getJointId(nm)]] = math.radians(deg)
    return q


def dist_report(q, tag):
    pin.forwardKinematics(model, data, q)
    pin.computeDistances(model, data, g, gd, q)
    rr = []
    for k, d in enumerate(gd.distanceResults):
        if k < len(pairs):
            i, j = pairs[k]
        else:
            i, j = tbl_pairs[k - len(pairs)][0], tbl_id
        rr.append((d.min_distance * 1000.0, names[i], names[j]))
    rr.sort()
    print("  [%s]" % tag)
    for dd, a, b in rr[:4]:
        print("      %+8.1f mm  %-34s %-34s" % (dd, a, b))
    tbl = [x for x in rr if x[2] == "table"]
    if tbl:
        print("      离桌面最近: %+7.1f mm (%s)" % (tbl[0][0], tbl[0][1]))
    return rr


print()
print("=" * 96)
print("L2  速度：单次距离查询 / 200 点轨迹")
print("=" * 96)
q = q_from(-12.46, [4.44, 1.37, -16.13, 98.16, -38.69, -23.69, -22.35],
           [6.33, -5.24, -7.24, 76.63, 9.64, -7.66, 16.49], [-2.7, 39.75])
pin.forwardKinematics(model, data, q)
t0 = time.time()
pin.computeDistances(model, data, g, gd, q)
t_first = time.time() - t0
t0 = time.time()
N = 40
for _ in range(N):
    pin.computeDistances(model, data, g, gd, q)
t_one = (time.time() - t0) / N
print("  首次 %6.1f ms（含 BVH 预热）  稳态 %6.3f ms  -> 200 点 %.2f s" % (t_first * 1000, t_one * 1000, t_one * 200))
print("  （对比：全网格 742 ms/次；单胶囊 0.048 ms/次但几何失真）")

print()
print("=" * 96)
print("L3  抓取三阶段净空（贴实机的几何）")
print("=" * 96)
sp = json.load(open("/home/dobotpc2/pipeline_test/plan.json"))
t0_ = sp["targets"][0]["plan"]
_lp = "/home/dobotpc2/pipeline_test/live2_pose.json"
other = json.load(open(_lp))["left_arm_deg"] if __import__("os").path.exists(_lp) else [0.0] * 7
for stage in ("pre_approach", "grasp", "lift"):
    s = t0_["stages"].get(stage) or {}
    if not s.get("q_deg"):
        print("  %-13s 无解，跳过" % stage)
        continue
    qs = q_from(sp["state"]["waist_deg"], other, s["q_deg"], sp["state"]["head_deg"])
    dist_report(qs, stage)

def mesh_pair_distance(a, b, q):
    ga = base_geom.geometryObjects[names.index(a)] if a in [x.name for x in base_geom.geometryObjects] else None
    gb = base_geom.geometryObjects[names.index(b)] if b in [x.name for x in base_geom.geometryObjects] else None
    if ga is None or gb is None or not ga.meshPath or not gb.meshPath:
        return None
    gm = pin.GeometryModel()
    gm.addGeometryObject(ga)
    gm.addGeometryObject(gb)
    gm.removeAllCollisionPairs()
    gm.addCollisionPair(pin.CollisionPair(0, 1))
    gdm2 = gm.createData()
    pin.computeDistances(model, data, gm, gdm2, q)
    return gdm2.distanceResults[0].min_distance * 1000.0


print()
print("=" * 96)
print("L3b  对凸包报负的自碰撞对，用原网格复核")
print("=" * 96)
s_ = t0_["stages"].get("grasp") or {}
if s_.get("q_deg"):
    qs = q_from(sp["state"]["waist_deg"], other, s_["q_deg"], sp["state"]["head_deg"])
    pin.forwardKinematics(model, data, qs)
    pin.computeDistances(model, data, g, gd, qs)
    negs = []
    for k, d in enumerate(gd.distanceResults):
        if k >= len(pairs):
            continue
        i, j = pairs[k]
        if d.min_distance < 0.002 and "table" not in names[i] and "table" not in names[j]:
            negs.append((d.min_distance * 1000.0, names[i], names[j]))
    negs.sort()
    for dd, a, b in negs[:6]:
        md = mesh_pair_distance(a, b, qs)
        print("  %-38s %-38s 凸包 %+7.1f mm  原网格 %s" % (
            a, b, dd, ("%+7.1f mm" % md) if md is not None else "无法复核"))

print()
print("=" * 96)
print("L4  对照组：用错位的旧桌面 +40.0mm（plan.json 的解算值）")
print("=" * 96)
TZ2 = 40.0
tbl2 = hppfcl.Box(0.80, 1.00, 0.03)
pl2 = pin.SE3(np.eye(3), np.array([0.65, 0.0, (TZ2 - 15.0) / 1000.0]))
g2 = pin.GeometryModel()
for x in g.geometryObjects:
    g2.addGeometryObject(x)
g2.geometryObjects[-1].placement = pl2
g2.removeAllCollisionPairs()
for i, j in pairs:
    g2.addCollisionPair(pin.CollisionPair(i, j))
for i, _t in tbl_pairs:
    g2.addCollisionPair(pin.CollisionPair(i, tbl_id))
gd2 = g2.createData()
s = t0_["stages"]["grasp"]
qs = q_from(sp["state"]["waist_deg"], other, s["q_deg"], sp["state"]["head_deg"])
pin.forwardKinematics(model, data, qs)
pin.computeDistances(model, data, g2, gd2, qs)
rr = []
for k, d in enumerate(gd2.distanceResults):
    if k < len(pairs):
        continue
    i = tbl_pairs[k - len(pairs)][0]
    rr.append((d.min_distance * 1000.0, names[i]))
rr.sort()
print("  grasp 阶段离'错位桌面'最近: %+7.1f mm (%s)" % (rr[0][0], rr[0][1]))
print("  -> 若真按 +40 的桌面规划，grasp 时 %s 已进入桌面以下" % rr[0][1])
print("\n[脚本 L 结束 · 纯计算，未触碰相机/DDS]")
