# -*- coding: utf-8 -*-
"""审查脚本 I（纯计算，只读）：能否用已装的 pinocchio+hppfcl 做真几何护栏。

  I1 collision 几何加载 + 网格规模
  I2 URDF FK vs 项目解析 FK（相对 body_yaw 系）
  I3 精确距离：全对全 vs 排除父子，耗时/RSS
  I4 组员球链近似 vs 精确距离
  I5 人为交叉臂构型：两种方法各自判定
不碰相机、不碰 DDS、不改项目文件。
"""
import sys
import time

import numpy as np

ROOT = "/home/dobotpc2/atom_sorting"
URDF = "/home/dobotpc2/atom-w-p2-local.urdf"

sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
import pinocchio as pin  # noqa: E402


def rss_mb():
    for line in open("/proc/self/status"):
        if line.startswith("VmRSS"):
            return int(line.split()[1]) / 1024.0
    return -1.0


print("=" * 96)
print("I1  加载模型与几何")
print("=" * 96)
t0 = time.time()
model = pin.buildModelFromUrdf(URDF)
print("  buildModelFromUrdf : %.2fs  nq=%d njoints=%d  RSS %.0f MB" % (time.time() - t0, model.nq, model.njoints, rss_mb()))
t0 = time.time()
geom = pin.buildGeomFromUrdf(model, URDF, pin.GeometryType.COLLISION)
print("  buildGeomFromUrdf  : %.2fs  %d 个碰撞几何体  RSS %.0f MB" % (time.time() - t0, len(geom.geometryObjects), rss_mb()))
print()
print("  %-46s %-10s %8s %8s" % ("几何体", "类型", "顶点", "面片"))
rows = []
for go in geom.geometryObjects:
    g = go.geometry
    nv = int(getattr(g, "num_vertices", 0) or 0)
    nf = int(getattr(g, "num_tris", 0) or 0)
    if nv == 0 and hasattr(g, "vertices"):
        try:
            nv = len(g.vertices())
        except Exception:
            nv = 0
    rows.append((nv, go.name, type(g).__name__, nf))
for nv, name, typ, nf in sorted(rows, reverse=True)[:12]:
    print("  %-46s %-10s %8d %8d" % (name, typ, nv, nf))
print("  ...（共 %d 个）合计顶点 %d 面片 %d   RSS %.0f MB" % (len(rows), sum(r[0] for r in rows), sum(r[3] for r in rows), rss_mb()))

print()
print("=" * 96)
print("I2  URDF FK vs 项目解析 FK（相对 body_yaw 系）")
print("=" * 96)
import yaml  # noqa: E402
from atom_skill.kinematics import AtomKinematics  # noqa: E402

cfg = yaml.safe_load(open(ROOT + "/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
pose = {"waist_deg": -12.46, "head_deg": [-2.7, 39.75],
        "left_arm_deg": [4.44, 1.37, -16.13, 98.16, -38.69, -23.69, -22.35],
        "right_arm_deg": [6.33, -5.24, -7.24, 76.63, 9.64, -7.66, 16.49],
        "hips_q_deg": [-22.671, 77.24, -54.396]}


def q_from(pose_d):
    q = pin.neutral(model)
    pairs = [("crus_pitch_joint", pose_d["hips_q_deg"][0]), ("thigh_pitch_joint", pose_d["hips_q_deg"][1]),
             ("plevis_pitch_joint", pose_d["hips_q_deg"][2]), ("body_yaw_joint", pose_d["waist_deg"]),
             ("head_yaw_joint", pose_d["head_deg"][0]), ("head_pitch_joint", pose_d["head_deg"][1])]
    for side, key in (("left", "left_arm_deg"), ("right", "right_arm_deg")):
        for i, nm in enumerate(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                                "elbow_roll", "wrist_pitch", "wrist_yaw")):
            pairs.append(("%s_%s_joint" % (side, nm), pose_d[key][i]))
    for nm, deg in pairs:
        jid = model.getJointId(nm)
        if jid == 0:
            raise KeyError("URDF 里没有关节 " + nm)
        q[model.idx_qs[jid]] = np.radians(deg)
    return q


q = q_from(pose)
data = model.createData()
pin.forwardKinematics(model, data, q)
pin.updateFramePlacements(model, data)
Tb = data.oMf[model.getFrameId("body_yaw_link")]

print("  %-24s %-30s %-30s %s" % ("量", "URDF(相对 body_yaw)", "项目解析 FK", "差 mm"))
for arm, key, urdf_wrist in (("left_arm", "left_arm_deg", "left_wrist_yaw_link"),
                             ("right_arm", "right_arm_deg", "right_wrist_yaw_link")):
    Tw = Tb.inverse() * data.oMf[model.getFrameId(urdf_wrist)]
    pw = Tw.translation * 1000.0
    p = np.asarray(kin.fk_arm_pose(arm, pose[key], waist_q_deg=pose["waist_deg"], use_tcp=False))[:3]
    print("  %-24s [%7.1f %7.1f %7.1f]      [%7.1f %7.1f %7.1f]      %6.1f" % (
        arm + " 腕原点", *pw, *p, np.linalg.norm(pw - p)))
    pt = (Tw.translation + Tw.rotation @ np.array([0.170, 0.0, 0.0])) * 1000.0
    p2 = np.asarray(kin.fk_arm_pose(arm, pose[key], waist_q_deg=pose["waist_deg"], use_tcp=True))[:3]
    print("  %-24s [%7.1f %7.1f %7.1f]      [%7.1f %7.1f %7.1f]      %6.1f" % (
        arm + " 腕+170mm", *pt, *p2, np.linalg.norm(pt - p2)))

print()
print("=" * 96)
print("I3  精确距离：全对全 vs 排除父子")
print("=" * 96)


def pairs_all():
    n = len(geom.geometryObjects)
    return [(i, j) for i in range(n) for j in range(i + 1, n)]


def pairs_nonadjacent():
    out = []
    for i in range(len(geom.geometryObjects)):
        for j in range(i + 1, len(geom.geometryObjects)):
            pi_, pj_ = geom.geometryObjects[i].parentJoint, geom.geometryObjects[j].parentJoint
            if pi_ == pj_:
                continue
            if model.parents[pj_] == pi_ or model.parents[pi_] == pj_:
                continue
            out.append((i, j))
    return out


def set_pairs(plist):
    geom.removeAllCollisionPairs()
    for i, j in plist:
        geom.addCollisionPair(pin.CollisionPair(i, j))
    return geom.createData()


for tag, fn in (("全对全", pairs_all), ("排除父子", pairs_nonadjacent)):
    plist = fn()
    gd = set_pairs(plist)
    t0 = time.time()
    pin.computeDistances(model, data, geom, gd, q)
    t_first = time.time() - t0
    t0 = time.time()
    N = 3
    for _ in range(N):
        pin.computeDistances(model, data, geom, gd, q)
    t_avg = (time.time() - t0) / N
    d = np.array([dd.min_distance for dd in gd.distanceResults])
    print("  %-8s 对数 %4d  最小 %+8.1f mm  <0 的对数 %3d  首次 %7.2f ms  稳态 %7.2f ms  RSS %.0f MB" % (
        tag, len(plist), d.min() * 1000, int((d < 0).sum()), t_first * 1000, t_avg * 1000, rss_mb()))

print()
print("=" * 96)
print("I4  组员球链近似 vs 精确（同一位姿）")
print("=" * 96)
import self_collision_check as SCC  # noqa: E402

r = SCC.check_pose(kin, pose["waist_deg"], pose["left_arm_deg"], pose["right_arm_deg"], pose["head_deg"], detail=True)
print("  球链: level=%-9s min=%6.1f mm  pair=%s  球数=%d" % (r["level"], r["min_mm"], r["min_pair"], r["n_balls"]))
for dd, a, b in r["top"][:5]:
    print("     %7.1f mm  %-20s %-20s" % (dd, a, b))

plist = pairs_nonadjacent()
gd = set_pairs(plist)
pin.computeDistances(model, data, geom, gd, q)
res = []
for k, dd in enumerate(gd.distanceResults):
    i, j = plist[k]
    res.append((dd.min_distance * 1000.0, geom.geometryObjects[i].name, geom.geometryObjects[j].name))
res.sort()
print("  精确最近 8 对（排除父子）:")
for dd, a, b in res[:8]:
    print("     %7.1f mm  %-42s %-42s" % (dd, a, b))

print()
print("=" * 96)
print("I5  人为交叉臂构型（右臂甩到左臂前方）")
print("=" * 96)
p2 = dict(pose)
p2["right_arm_deg"] = [60.0, 35.0, 55.0, 80.0, 0.0, -10.0, 0.0]
q2 = q_from(p2)
pin.forwardKinematics(model, data, q2)
gd2 = set_pairs(plist)
pin.computeDistances(model, data, geom, gd2, q2)
res2 = []
for k, dd in enumerate(gd2.distanceResults):
    i, j = plist[k]
    res2.append((dd.min_distance * 1000.0, geom.geometryObjects[i].name, geom.geometryObjects[j].name))
res2.sort()
r2 = SCC.check_pose(kin, p2["waist_deg"], p2["left_arm_deg"], p2["right_arm_deg"], p2["head_deg"])
print("  右臂 q =", p2["right_arm_deg"])
print("  精确最近 3 对:", [(round(d, 1), a.replace("_link", ""), b.replace("_link", "")) for d, a, b in res2[:3]])
print("  球链判定    : level=%-9s min=%.1f mm  pair=%s" % (r2["level"], r2["min_mm"], r2["min_pair"]))
print("\n[脚本 I 结束 · 纯计算，未触碰相机/DDS]")
