# -*- coding: utf-8 -*-
"""审查脚本 J（纯计算，只读）：URDF 与项目运动学是否同一套；精确碰撞能不能做到实时。

  J1 打印项目右臂链 与 URDF body_yaw→右腕 各关节 origin/axis
  J2 30 个随机构型：URDF 腕位 vs 项目 FK 腕位，Kabsch 拟合刚体变换 + 残差
  J3 自动拟合胶囊（PCA）替代网格，测距离查询耗时（含 ACM 式排除）
  J4 胶囊 vs 网格：同一位姿最近距离对比
不碰相机、不碰 DDS、不改项目文件。
"""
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
import yaml  # noqa: E402
from atom_skill.kinematics import AtomKinematics  # noqa: E402

cfg = yaml.safe_load(open(ROOT + "/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
model = pin.buildModelFromUrdf(URDF)
geom = pin.buildGeomFromUrdf(model, URDF, pin.GeometryType.COLLISION)
data = model.createData()

print("=" * 96)
print("J1  项目链 vs URDF 链（右臂）")
print("=" * 96)
print("  项目 _chain('right_arm')  [xyz(mm), axis]:")
for i, (xyz, axis, lo, hi) in enumerate(kin._chain("right_arm")):
    print("    %d  xyz=[%7.1f %7.1f %7.1f] mm  axis=%s  limit[%+.0f, %+.0f]"
          % (i, xyz[0] * 1000, xyz[1] * 1000, xyz[2] * 1000, axis, math.degrees(lo), math.degrees(hi)))

print()
print("  URDF 从 body_yaw 到 right_wrist_yaw 的关节 origin（相对父连杆）:")
for jn in ("body_yaw_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
           "right_shoulder_yaw_joint", "right_elbow_pitch_joint", "right_elbow_roll_joint",
           "right_wrist_pitch_joint", "right_wrist_yaw_joint"):
    j = model.joints[model.getJointId(jn)]
    o = model.jointPlacements[model.getJointId(jn)]
    print("    %-30s xyz=[%7.1f %7.1f %7.1f] mm" % (
        jn, o.translation[0] * 1000, o.translation[1] * 1000, o.translation[2] * 1000))
for jn in ("right_shoulder_roll_joint", "right_elbow_roll_joint", "right_wrist_yaw_joint"):
    j = model.joints[model.getJointId(jn)]
    rpy = pin.rpy.matrixToRpy(model.jointPlacements[model.getJointId(jn)].rotation)
    print("    %-30s rpy=[%6.2f %6.2f %6.2f] deg" % (jn, *np.degrees(rpy)))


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


print()
print("=" * 96)
print("J2  30 个随机构型：URDF 腕位 vs 项目 FK（找最佳刚体变换）")
print("=" * 96)
rng = np.random.default_rng(7)
lim = [(math.degrees(lo), math.degrees(hi)) for (_, _, lo, hi) in kin._chain("right_arm")]
lim = [(max(-170, a), min(170, b)) for a, b in lim]
A, B = [], []
for _ in range(30):
    q7 = [float(rng.uniform(a, b)) for a, b in lim]
    q = q_from(5.0, [0.0] * 7, q7, [0.0, 30.0])
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    p_urdf = (data.oMf[model.getFrameId("right_wrist_yaw_link")].translation) * 1000.0
    p_proj = np.asarray(kin.fk_arm_pose("right_arm", q7, waist_q_deg=5.0, use_tcp=False))[:3]
    A.append(p_urdf)
    B.append(p_proj)
A = np.array(A)
B = np.array(B)
ca, cb = A.mean(0), B.mean(0)
H = (A - ca).T @ (B - cb)
U, S, Vt = np.linalg.svd(H)
R = Vt.T @ U.T
if np.linalg.det(R) < 0:
    Vt[-1] *= -1
    R = Vt.T @ U.T
t = cb - R @ ca
res = (R @ A.T).T + t - B
print("  最佳刚体变换 URDF->项目: 平移 [%7.1f %7.1f %7.1f] mm" % tuple(t))
print("                          旋转（等效轴角）%.3f°" % math.degrees(math.acos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
print("  残差: RMS %.2f mm  最大 %.2f mm" % (np.sqrt((res ** 2).sum(1).mean()), np.linalg.norm(res, axis=1).max()))
print("  -> 残差接近 0 表示两套链只差一个固定基座变换；否则是链本身不同")

print()
print("=" * 96)
print("J3  自动胶囊拟合 + 距离查询耗时")
print("=" * 96)


def mesh_vertices(go):
    g = go.geometry
    if not hasattr(g, "vertices"):
        return None
    try:
        v = np.array(g.vertices(), dtype=float)
    except Exception:
        return None
    if v.size == 0:
        return None
    # 顶点在 mesh 系；乘 placement 转到父关节系
    pl = go.placement
    return (pl.rotation @ v.T).T + pl.translation


def fit_capsule(v):
    """PCA 主轴 + 端点 + 最大半径"""
    c = v.mean(0)
    M = v - c
    cov = M.T @ M / max(1, len(M))
    w, vec = np.linalg.eigh(cov)
    ax = vec[:, -1]
    proj = M @ ax
    lo, hi = np.percentile(proj, [1, 99])
    p0 = c + ax * lo
    p1 = c + ax * hi
    seg = p1 - p0
    L = np.linalg.norm(seg)
    if L < 1e-9:
        r = np.linalg.norm(M, axis=1).max()
        return p0, p1, float(r), L
    u = seg / L
    rel = M - np.outer(M @ u, u)
    r = float(np.percentile(np.linalg.norm(rel, axis=1), 99.9))
    return p0, p1, r, L


caps = {}
for go in geom.geometryObjects:
    v = mesh_vertices(go)
    if v is None or len(v) < 8:
        continue
    p0, p1, r, L = fit_capsule(v)
    caps[go.name] = (p0, p1, r, L)
print("  %-46s %7s %7s %7s" % ("连杆", "半径mm", "长mm", "顶点"))
for name, (p0, p1, r, L) in list(caps.items())[:8]:
    print("  %-46s %7.1f %7.1f" % (name.replace("_0", ""), r * 1000, L * 1000))
print("  ... 共 %d 个胶囊" % len(caps))

# 用 hppfcl 胶囊重建几何
import hppfcl  # noqa: E402

geom_cap = pin.GeometryModel()
name2id = {}
for go in geom.geometryObjects:
    if go.name not in caps:
        continue
    p0, p1, r, L = caps[go.name]
    c = (p0 + p1) / 2
    # hppfcl Capsule 沿 z 轴，中心在原点
    R = np.eye(3)
    seg = p1 - p0
    Ln = np.linalg.norm(seg)
    if Ln > 1e-9:
        u = seg / Ln
        z = np.array([0.0, 0.0, 1.0])
        v = np.cross(z, u)
        sv = np.linalg.norm(v)
        if sv > 1e-9:
            R = pin.exp3(v / sv * math.atan2(sv, float(z @ u)))
    place = pin.SE3(R, c)
    shape = hppfcl.Capsule(max(1e-4, L / 2.0), r)
    gob = pin.GeometryObject(go.name, go.parentJoint, go.parentFrame, place, shape)
    geom_cap.addGeometryObject(gob)
    name2id[go.name] = len(geom_cap.geometryObjects) - 1

# ACM 式排除：同链相邻/隔一个、同侧夹爪内部、头-相机支架
links = list(name2id.keys())


def fixed_cluster(name):
    if "ag95" in name:
        return "gripper_" + ("left" if name.startswith("left") else "right")
    return None


def joint_of(name):
    return geom.geometryObjects[[g.name for g in geom.geometryObjects].index(name)].parentJoint


def excluded(a, b):
    if a == b:
        return True
    ca, cb = fixed_cluster(a), fixed_cluster(b)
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


pairs = [(i, j) for i in range(len(geom_cap.geometryObjects)) for j in range(i + 1, len(geom_cap.geometryObjects))
         if not excluded(links[i], links[j])]
geom_cap.removeAllCollisionPairs()
for i, j in pairs:
    geom_cap.addCollisionPair(pin.CollisionPair(i, j))
gdc = geom_cap.createData()

q = q_from(-12.46, [4.44, 1.37, -16.13, 98.16, -38.69, -23.69, -22.35],
           [6.33, -5.24, -7.24, 76.63, 9.64, -7.66, 16.49], [-2.7, 39.75])
pin.forwardKinematics(model, data, q)
pin.computeDistances(model, data, geom_cap, gdc, q)
t0 = time.time()
N = 20
for _ in range(N):
    pin.computeDistances(model, data, geom_cap, gdc, q)
dt = (time.time() - t0) / N
dcap = np.array([d.min_distance for d in gdc.distanceResults])
print("  胶囊: %d 个几何体 / %d 对   单次 %6.3f ms   最小 %+7.1f mm" % (
    len(geom_cap.geometryObjects), len(pairs), dt * 1000, dcap.min() * 1000))
print("  200 点轨迹检查预计 %.2f s" % (dt * 200))

print()
print("=" * 96)
print("J4  胶囊 vs 网格（同一 ACM，同一位姿）")
print("=" * 96)
mesh_ids = {g.name: i for i, g in enumerate(geom.geometryObjects)}
mpairs = []
for a, b in pairs:
    na, nb = links[a], links[b]
    mpairs.append((mesh_ids[na], mesh_ids[nb]))
geom.removeAllCollisionPairs()
for i, j in mpairs:
    geom.addCollisionPair(pin.CollisionPair(i, j))
gd = geom.createData()
t0 = time.time()
pin.computeDistances(model, data, geom, gd, q)
t_mesh = time.time() - t0
dm = np.array([d.min_distance for d in gd.distanceResults])
print("  网格: %d 对  单次 %7.1f ms  最小 %+7.1f mm" % (len(mpairs), t_mesh * 1000, dm.min() * 1000))
res = []
for k, d in enumerate(gd.distanceResults):
    i, j = mpairs[k]
    res.append((d.min_distance * 1000, geom.geometryObjects[i].name, geom.geometryObjects[j].name))
res.sort()
print("  网格最近 6 对:")
for dd, a, b in res[:6]:
    print("     %7.1f mm  %-42s %-42s" % (dd, a, b))
rc = []
for k, d in enumerate(gdc.distanceResults):
    i, j = pairs[k]
    rc.append((d.min_distance * 1000, geom_cap.geometryObjects[i].name, geom_cap.geometryObjects[j].name))
rc.sort()
print("  胶囊最近 6 对:")
for dd, a, b in rc[:6]:
    print("     %7.1f mm  %-42s %-42s" % (dd, a, b))
print("\n[脚本 J 结束 · 纯计算，未触碰相机/DDS]")
