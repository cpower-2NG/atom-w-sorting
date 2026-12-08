# -*- coding: utf-8 -*-
"""临时：ATOM-W 当前全身 + O6 手 + 桌面/瓶/篮 场景图（只读）
O6：官方掌网格 R/L_hand_base_link.STL + 官方 link origin 生成的指/拇指胶囊代理
输出：/home/dobotpc2/pipeline_test/body_scene.png
"""
import os, sys, json, time, math, re
import numpy as np
import pinocchio as pin
import trimesh
import yaml
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.font_manager import FontProperties

ROOT = "/home/dobotpc2/atom_sorting"
URDF = "/home/dobotpc2/atom-w-p2-local.urdf"
OFFICIAL_URDF = "/home/dobotpc2/py_viewer_1120/py_viewer/urdf/atom/urdf/atom.urdf"
HAND_MESH_DIR = "/home/dobotpc2/py_viewer_1120/py_viewer/urdf/atom/meshes"
PT = "/home/dobotpc2/pipeline_test"
OUT = PT + "/body_scene.png"
FONT = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FONTB = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")

sys.path.insert(0, ROOT); sys.path.insert(0, ROOT + "/atom_skill")

# ---------------- 读当前 DDS 状态 ----------------
sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
os.environ["CYCLONEDDS_URI"] = (
    '<CycloneDDS><Domain Id="0"><General><Interfaces>'
    '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
    '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
    '<MaxMessageSize>65500B</MaxMessageSize><DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from dobot_atom.msg import dds_
dp = DomainParticipant(0)
ru = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
rl = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
time.sleep(0.8)
u = [s for s in ru.take(64) if s][-1]; l = [s for s in rl.take(64) if s][-1]
q17 = np.array([float(m.q) for m in u.motor_state[:17]])          # rad
q3_raw = np.array([float(l.motor_state[i].q) for i in range(3)])  # rad
q3_deg = np.degrees(q3_raw)
fsm = int(u.fsm_id)
print("FSM", fsm)
print("q17 deg", np.round(np.degrees(q17), 2).tolist())
print("q3 raw", q3_raw.tolist(), "-> deg", np.round(q3_deg, 2).tolist())

# ---------------- URDF / FK ----------------
model = pin.buildModelFromUrdf(URDF)
q = pin.neutral(model)
MAP = {"crus_pitch_joint": q3_deg[0], "thigh_pitch_joint": q3_deg[1], "plevis_pitch_joint": q3_deg[2],
       "body_yaw_joint": np.degrees(q17[0]), "head_yaw_joint": np.degrees(q17[15]),
       "head_pitch_joint": np.degrees(q17[16]),
       "left_shoulder_pitch_joint": np.degrees(q17[1]), "left_shoulder_roll_joint": np.degrees(q17[2]),
       "left_shoulder_yaw_joint": np.degrees(q17[3]), "left_elbow_pitch_joint": np.degrees(q17[4]),
       "left_elbow_roll_joint": np.degrees(q17[5]), "left_wrist_pitch_joint": np.degrees(q17[6]),
       "left_wrist_yaw_joint": np.degrees(q17[7]),
       "right_shoulder_pitch_joint": np.degrees(q17[8]), "right_shoulder_roll_joint": np.degrees(q17[9]),
       "right_shoulder_yaw_joint": np.degrees(q17[10]), "right_elbow_pitch_joint": np.degrees(q17[11]),
       "right_elbow_roll_joint": np.degrees(q17[12]), "right_wrist_pitch_joint": np.degrees(q17[13]),
       "right_wrist_yaw_joint": np.degrees(q17[14])}
for nm, ang in MAP.items():
    j = model.joints[model.getJointId(nm)]; q[j.idx_q] = np.radians(ang)
data = model.createData(); pin.forwardKinematics(model, data, q); pin.updateFramePlacements(model, data)
T_pelvis = data.oMf[model.getFrameId("plevis_pitch_link")]
print("pelvis root mm:", np.round(T_pelvis.translation*1000, 1))

# ---------------- 视觉网格 ----------------
gmodel = pin.buildGeomFromUrdf(model, URDF, pin.GeometryType.VISUAL)
gdata = gmodel.createData(); pin.updateGeometryPlacements(model, data, gmodel, gdata, q)

def color_of(name):
    n = name.lower()
    if "whell" in n or "chassis" in n: return "#2f3438"
    if "crus" in n or "thigh" in n or "plevis" in n: return "#9aa3a8"
    if "body_yaw" in n: return "#e8ecef"
    if "head" in n: return "#f2f4f6"
    if "camera_bracket" in n: return "#4a5056"
    if "flange" in n: return "#b8c0c6"
    if "shoulder" in n or "elbow" in n or "wrist" in n: return "#cfd6db"
    return "#c8ced3"

def add_box(center, extents, color, alpha=1.0):
    m = trimesh.creation.box(extents=extents)
    return {"V": np.asarray(m.vertices, float) + np.asarray(center, float),
            "F": np.asarray(m.faces), "color": color, "alpha": alpha}

def add_cyl(center_xy, z0, radius, height, color, alpha=1.0, sections=40):
    m = trimesh.creation.cylinder(radius=radius, height=height, sections=sections)
    V = np.asarray(m.vertices, float) + np.array([center_xy[0], center_xy[1], z0 + height/2])
    return {"V": V, "F": np.asarray(m.faces), "color": color, "alpha": alpha}

meshes = []
for i, go in enumerate(gmodel.geometryObjects):
    name = go.name
    if "ag95" in name.lower():
        continue
    path = go.meshPath
    if not path or not os.path.exists(path):
        continue
    m = trimesh.load(path, force="mesh", process=False)
    V = np.asarray(m.vertices, float); F = np.asarray(m.faces)
    if len(F) > 4000:
        hull = m.convex_hull
        V = np.asarray(hull.vertices, float); F = np.asarray(hull.faces)
    T = gdata.oMg[i]
    V = (T.rotation @ V.T).T + T.translation
    meshes.append({"V": V*1000.0, "F": F, "color": color_of(name), "alpha": 1.0})

# ---------------- O6 手：官方掌网格 + 指/拇指代理 ----------------
def se3(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = pin.rpy.rpyToMatrix(np.array(rpy, float))
    T[:3, 3] = np.array(xyz, float)
    return T

def capsule_between(p0, p1, radius, color, alpha=1.0):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    d = p1 - p0; L = np.linalg.norm(d)
    if L < 1e-6: return None
    m = trimesh.creation.cylinder(radius=radius, height=L, sections=12)
    # cylinder along Z -> rotate to d
    z = np.array([0, 0, 1.0]); dn = d / L
    v = np.cross(z, dn); s = np.linalg.norm(v)
    if s < 1e-9:
        R = np.eye(3) if dn[2] > 0 else np.diag([1, -1, -1])
    else:
        k = v / s; ang = math.acos(np.clip(z @ dn, -1, 1))
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = np.eye(3) + math.sin(ang)*K + (1-math.cos(ang))*(K @ K)
    V = (R @ np.asarray(m.vertices, float).T).T + (p0 + p1) / 2.0
    return {"V": V, "F": np.asarray(m.faces), "color": color, "alpha": alpha}

# 解析官方 URDF 的 O6 手关节
s_urdf = open(OFFICIAL_URDF, encoding="utf-8").read()
hand_joints = []
for mm in re.finditer(r'<joint name="([^"]+)" type="([^"]+)">(.*?)</joint>', s_urdf, re.S):
    name, typ, body = mm.group(1), mm.group(2), mm.group(3)
    if not (name.startswith("R_") or name.startswith("L_")):
        continue
    if not any(k in name for k in ("thumb", "index", "middle", "ring", "pinky")):
        continue
    o = re.search(r'<origin[^>]*xyz="([^"]+)"[^>]*rpy="([^"]+)"', body)
    par = re.search(r'<parent link="([^"]+)"', body)
    ch = re.search(r'<child link="([^"]+)"', body)
    if not (o and par and ch):
        continue
    hand_joints.append({"name": name, "parent": par.group(1), "child": ch.group(1),
                        "xyz": [float(v) for v in o.group(1).split()],
                        "rpy": [float(v) for v in o.group(2).split()]})
print("O6 hand joints parsed:", len(hand_joints))

# 手 base 到腕的固定变换（官方 URDF R/L_base_link_joint）
BASE_JOINT = {
    "right": se3([0.052, 0, 0], [math.pi, 0, -math.pi/2]),
    "left":  se3([0.052, 0, 0], [0, 0, math.pi/2]),
}
HAND_LINK = {"right": "R_hand_base_link", "left": "L_hand_base_link"}
WRIST_LINK = {"right": "right_wrist_yaw_link", "left": "left_wrist_yaw_link"}

for side in ("right", "left"):
    prefix = "R_" if side == "right" else "L_"
    hb = HAND_LINK[side]
    # 手 base 内各 link 变换
    T = {hb: np.eye(4)}
    changed = True
    joints_side = [j for j in hand_joints if j["name"].startswith(prefix)]
    while changed:
        changed = False
        for j in joints_side:
            if j["parent"] in T and j["child"] not in T:
                T[j["child"]] = T[j["parent"]] @ se3(j["xyz"], j["rpy"])
                changed = True
    # 掌网格
    pm = trimesh.load(os.path.join(HAND_MESH_DIR, prefix + "hand_base_link.STL"),
                      force="mesh", process=False)
    Pv = np.asarray(pm.vertices, float); Pf = np.asarray(pm.faces)
    hull = pm.convex_hull
    Pv = np.asarray(hull.vertices, float); Pf = np.asarray(hull.faces)
    T_wrist = data.oMf[model.getFrameId(WRIST_LINK[side])]
    T_wh = T_wrist * pin.SE3(BASE_JOINT[side][:3,:3], BASE_JOINT[side][:3,3])
    Pw = (T_wh.rotation @ Pv.T).T + T_wh.translation
    meshes.append({"V": Pw*1000.0, "F": Pf, "color": "#dfe5e9", "alpha": 1.0})
    # 指/拇指胶囊
    chains = {
        "index":  [prefix+"index_proximal_joint",  prefix+"index_intermediate_joint"],
        "middle": [prefix+"middle_proximal_joint", prefix+"middle_intermediate_joint"],
        "ring":   [prefix+"ring_proximal_joint",   prefix+"ring_intermediate_joint"],
        "pinky":  [prefix+"pinky_proximal_joint",  prefix+"pinky_intermediate_joint"],
    }
    for finger, jn in chains.items():
        j0 = next((j for j in joints_side if j["name"] == jn[0]), None)
        j1 = next((j for j in joints_side if j["name"] == jn[1]), None)
        if not (j0 and j1): continue
        # 手 base 坐标系下的 proximal / intermediate 原点
        p0 = (T[j0["parent"]] @ se3(j0["xyz"], j0["rpy"]))[:3, 3]
        p1 = (T[j1["parent"]] @ se3(j1["xyz"], j1["rpy"]))[:3, 3]
        for p, q_, r, c in ((p0, p1, 0.0075, "#c8ced3"),
                            (p1, p1 + (p1-p0)/np.linalg.norm(p1-p0)*0.022, 0.0065, "#c8ced3")):
            cap = capsule_between(p, q_, r, c)
            if cap is None: continue
            V = (T_wh.rotation @ cap["V"].T).T + T_wh.translation
            meshes.append({"V": V*1000.0, "F": cap["F"], "color": c, "alpha": 1.0})
    # 拇指 4 段
    thumb_names = [prefix+"thumb_proximal_yaw_joint", prefix+"thumb_proximal_pitch_joint",
                   prefix+"thumb_intermediate_joint", prefix+"thumb_distal_joint"]
    pts = []
    for nm in thumb_names:
        j = next((j for j in joints_side if j["name"] == nm), None)
        if j and j["parent"] in T:
            pts.append((T[j["parent"]] @ se3(j["xyz"], j["rpy"]))[:3, 3])
    for p, q_ in zip(pts[:-1], pts[1:]):
        cap = capsule_between(p, q_, 0.009, "#b8c0c6")
        if cap is None: continue
        V = (T_wh.rotation @ cap["V"].T).T + T_wh.translation
        meshes.append({"V": V*1000.0, "F": cap["F"], "color": "#b8c0c6", "alpha": 1.0})
    if len(pts) >= 2:
        d = pts[-1] - pts[-2]; d = d/np.linalg.norm(d)
        cap = capsule_between(pts[-1], pts[-1] + d*0.020, 0.0085, "#b8c0c6")
        if cap is not None:
            V = (T_wh.rotation @ cap["V"].T).T + T_wh.translation
            meshes.append({"V": V*1000.0, "F": cap["F"], "color": "#b8c0c6", "alpha": 1.0})
    # TCP 名义点
    tcp_local = np.array([0.170, 0.035 if side=="right" else -0.035, 0.0])
    tcp_w = T_wrist.rotation @ tcp_local + T_wrist.translation
    meshes.append({"V": np.array([[tcp_w[0]*1000, tcp_w[1]*1000, tcp_w[2]*1000]]),
                   "F": np.zeros((0,3), int), "color": "#ef4444", "alpha": 1.0})

# 头部 D455 相机
calib_dict = yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8"))
T_hc = np.array(calib_dict["T_head_pitch_cam"], float)
T_head = data.oMf[model.getFrameId("head_pitch_link")]
R = T_head.rotation; p = T_head.translation*1000.0
cam_c = p + R @ (T_hc[:3, 3]*1000.0)
m = trimesh.creation.box(extents=(90.0, 25.0, 25.0))
V = np.asarray(m.vertices, float); V = (R @ V.T).T + cam_c
meshes.append({"V": V, "F": np.asarray(m.faces), "color": "#1f6feb", "alpha": 1.0})

# ---------------- 桌面箱体 ----------------
from atom_skill.guardrail import table_box_from_depth
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics
from atom_skill.kinematics import AtomKinematics
D = json.load(open(PT + "/cl_measure.json"))
depth = np.load(PT + "/cl_depth_m.npy").astype(np.float32)
H, W = depth.shape
intr = CameraIntrinsics(fx=426.8, fy=426.6, cx=426.0, cy=238.5, width=W, height=H, depth_scale=0.001)
calib = CameraExtrinsics(calib_dict)
pose = D["pose"]
T_bc = calib.get_T_base_cam(pose["waist_deg"], pose["head_deg"][0], pose["head_deg"][1])
box = table_box_from_depth(depth, intr, T_bc, down_mm=500.0)
print("table box(pelvis):", [round(v,1) for v in box])
T_pr = T_pelvis
def p2r(p_mm):
    return (T_pr.rotation @ (np.asarray(p_mm, float)/1000.0))*1000.0 + T_pr.translation*1000.0
x0,x1,y0,y1,zt,zb = box
meshes.append(add_box(p2r([(x0+x1)/2, (y0+y1)/2, zt-10.0]),
                      ((x1-x0), (y1-y0), 20.0), "#c9a87c", 0.55))
corners = np.array([[x0,y0,zb],[x1,y0,zb],[x1,y1,zb],[x0,y1,zb],
                    [x0,y0,zt],[x1,y0,zt],[x1,y1,zt],[x0,y1,zt]], float)
table_edges = []
for a,b in [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]:
    table_edges.append((p2r(corners[a]), p2r(corners[b])))

# ---------------- 物体 ----------------
objs = []
tg = None
for m in D["measured"]:
    if m["name"]=="orange_bottle" and 400 < m["axis_xy"][0] < 500 and -150 < m["axis_xy"][1] < 0:
        tg = m; break
if tg:
    objs.append(add_cyl(tg["axis_xy"], tg["z_low"], tg["radius_mm"], tg["height_mm"], "#f59e0b", 0.95))

for o in D["objects"]:
    if o["cls"] in ("red_basket","blue_basket"):
        b = o["base_xyz_mm"]
        col = "#ef4444" if o["cls"]=="red_basket" else "#3b82f6"
        z0 = -25.9 if o["cls"]=="red_basket" else -27.5
        objs.append(add_box([b[0], b[1], z0+50.0], (420.0, 250.0, 100.0), col, 0.38))

for mm in D["measured"]:
    if mm["name"]=="green_bottle" and mm["axis_xy"][0] > 800:
        objs.append(add_cyl(mm["axis_xy"], mm["z_low"], mm["radius_mm"], mm["height_mm"], "#22c55e", 0.35))
    if mm["name"]=="cola_bottle" and mm["axis_xy"][0] > 800 and mm["radius_mm"] > 40:
        objs.append(add_cyl(mm["axis_xy"], mm["z_low"], mm["radius_mm"], mm["height_mm"], "#6b7280", 0.30))
for o in objs:
    o["V"] = np.array([p2r(v) for v in o["V"]])

# ---------------- 关键点 / 距离 ----------------
kin = AtomKinematics.from_config(yaml.safe_load(open(ROOT + "/config/robot_config.yaml", encoding="utf-8")))
waist_deg = math.degrees(q17[0])
left_tcp = kin.fk_arm_pose("left_arm", np.degrees(q17[1:8]), waist_q_deg=waist_deg, use_tcp=True)
right_tcp = kin.fk_arm_pose("right_arm", np.degrees(q17[8:15]), waist_q_deg=waist_deg, use_tcp=True)
left_tcp_r = p2r(left_tcp[:3]); right_tcp_r = p2r(right_tcp[:3])
print("TCP pelvis L/R:", np.round(left_tcp[:3],1), np.round(right_tcp[:3],1))
grasp_pelvis = [423.5, -90.8, 43.7]
grasp_root = p2r(grasp_pelvis)
allV = np.vstack([m["V"] for m in meshes] + [o["V"] for o in objs])
floor_z = float(allV[:,2].min()); top_z = float(allV[:,2].max())
zt_root = p2r([0,0,zt])[2]
print("scene z: floor=%.1f top=%.1f height=%.1f" % (floor_z, top_z, top_z-floor_z))
print("table top root=%.1f  above floor=%.1f" % (zt_root, zt_root-floor_z))
print("target root:", np.round(p2r([tg["axis_xy"][0], tg["axis_xy"][1], tg["z_low"]]),1))

# ---------------- 渲染 ----------------
def normalize(v):
    v = np.asarray(v, float); return v/np.linalg.norm(v)

class View:
    def __init__(self, right, up, depth):
        self.r = normalize(right); self.u = normalize(up); self.d = normalize(depth)
    def proj(self, P):
        P = np.asarray(P, float)
        return np.c_[P @ self.r, P @ self.u], P @ self.d

def draw_meshes(ax, view, items, light):
    tris, cols, deps = [], [], []
    for item in items:
        V = item["V"]; F = item["F"]; col = np.array(matplotlib.colors.to_rgb(item["color"]))
        P2, dep = view.proj(V)
        for f in F:
            n = np.cross(V[f[1]]-V[f[0]], V[f[2]]-V[f[0]])
            nn = np.linalg.norm(n)
            if nn < 1e-9: continue
            n = n/nn
            sh = 0.42 + 0.58*abs(float(n @ light))
            c = np.clip(col*sh, 0, 1)
            tris.append(P2[f]); cols.append((c[0], c[1], c[2], item["alpha"]))
            deps.append(float(dep[f].mean()))
    if not tris: return
    order = np.argsort(deps)
    pc = PolyCollection([tris[i] for i in order], facecolors=[cols[i] for i in order],
                        edgecolors="none", closed=True)
    ax.add_collection(pc)

views = {
    "side":  View([1,0,0], [0,0,1], [0,1,0]),
    "front": View([0,1,0], [0,0,1], [1,0,0]),
    "top":   View([1,0,0], [0,1,0], [0,0,1]),
    "iso":   View([1.25,1.15,0.0], [0,0,1], [1.2,-1.35,0.85]),
}
light = normalize([0.35,-0.45,0.82])

fig, axes = plt.subplots(2, 2, figsize=(18, 13), dpi=150)
titles = {"side":"① 侧视（X–Z）","front":"② 前视（Y–Z）","top":"③ 俯视（X–Y）","iso":"④ 斜视（当前全身 + 桌面场景）"}
for ax, key in zip(axes.ravel(), ["side","front","top","iso"]):
    view = views[key]
    draw_meshes(ax, view, meshes, light)
    draw_meshes(ax, view, objs, light)
    for a,b in table_edges:
        pa,_ = view.proj([a]); pb,_ = view.proj([b])
        ax.plot([pa[0,0],pb[0,0]],[pa[0,1],pb[0,1]], color="#8a6a43", lw=0.6, alpha=0.45)
    p1,_ = view.proj([[-400, -700, floor_z]]); p2,_ = view.proj([[1000, -700, floor_z]])
    ax.plot([p1[0,0],p2[0,0]],[p1[0,1],p2[0,1]], color="#9aa0a6", lw=0.8, alpha=0.5)
    for pp,cc in ((left_tcp_r,"#1f6feb"),(right_tcp_r,"#ef4444"),(grasp_root,"#f59e0b")):
        q2,_ = view.proj([pp]); ax.scatter(q2[0,0],q2[0,1],s=30,c=cc,edgecolors="white",linewidths=0.8,zorder=30)
    ax.set_title(titles[key], fontproperties=FONTB, fontsize=15, loc="left")
    ax.set_aspect("equal"); ax.axis("off")
    if key=="side":
        ax.set_xlim(-450, 950); ax.set_ylim(floor_z-120, top_z+180)
    elif key=="front":
        ax.set_xlim(-750, 750); ax.set_ylim(floor_z-120, top_z+180)
    elif key=="top":
        ax.set_xlim(-450, 1050); ax.set_ylim(-750, 950)
    else:
        P2,_ = view.proj(allV)
        ax.set_xlim(P2[:,0].min()-250, P2[:,0].max()+350)
        ax.set_ylim(P2[:,1].min()-250, P2[:,1].max()+300)

def txt(ax, view, p, s, off=(0,0), fs=9, color="black", ha="left", va="center"):
    q2,_ = view.proj([p])
    ax.annotate(s, xy=(q2[0,0],q2[0,1]), xytext=(q2[0,0]+off[0], q2[0,1]+off[1]),
                fontproperties=FONT, fontsize=fs, color=color, ha=ha, va=va,
                bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="none", alpha=0.82),
                arrowprops=dict(arrowstyle="-", lw=0.6, color="#777", shrinkA=0, shrinkB=2))
def dim(ax, view, p1, p2, s, off=(0,0), fs=9):
    a,_ = view.proj([p1]); b,_ = view.proj([p2])
    ax.annotate("", xy=(b[0,0],b[0,1]), xytext=(a[0,0],a[0,1]),
                arrowprops=dict(arrowstyle="<->", lw=0.8, color="#333"))
    mx,my = (a[0,0]+b[0,0])/2+off[0], (a[0,1]+b[0,1])/2+off[1]
    ax.text(mx,my,s,fontproperties=FONT,fontsize=fs,ha="center",va="center",
            bbox=dict(boxstyle="round,pad=0.2",fc="white",ec="none",alpha=0.85))

# ---- 侧视 ----
ax = axes[0,0]; view = views["side"]
base0 = p2r([0,0,0]); edge0 = p2r([box[0],0,0])
bearing_front = [334.8, 0.0, 687.0]
dim(ax, view, [base0[0]-450,-700,floor_z], [base0[0]-450,-700,top_z], "整身高 1561 mm（轮底；实际 1544）", (-10,0))
floor_actual = floor_z - 16.9
dim(ax, view, [edge0[0]+50,-700,floor_actual], [edge0[0]+50,-700,zt_root], "桌面 800 mm（实际地面）", (10,0))
dim(ax, view, [base0[0],-350,zt_root+60], [edge0[0],-350,zt_root+60], "骨盆转轴→桌沿 %.0f mm（实测 35cm）" % box[0], (0,45))
if tg:
    bx,by = tg["axis_xy"]; p_bot = p2r([bx,by,tg["z_low"]]); p_top = p2r([bx,by,tg["z_high"]])
    dim(ax, view, [p_bot[0],-350,p_bot[2]], [p_top[0],-350,p_top[2]], "瓶高 %.0f mm" % (p_top[2]-p_bot[2]), (45,0))
    txt(ax, view, [p_top[0],p_top[1],p_top[2]], "橙瓶 Ø%.0f×%.0f mm\n距基座 %.0f mm"
        % (2*tg["radius_mm"], tg["height_mm"], math.hypot(bx,by)), (80,100), 9, "#b45309")
dim(ax, view, [bearing_front[0],-350,bearing_front[2]], [edge0[0],-350,bearing_front[2]],
    "大轴承前端→桌沿 230mm（实测 23cm）", (0,18))
txt(ax, view, bearing_front, "大轴承最前端\n到桌沿约 230mm", (35,50), 8.5, "#111827")
ax.scatter(*view.proj([bearing_front])[0][0], s=36, c="#111827", edgecolors="white", linewidths=0.8, zorder=31)
ax.scatter(*view.proj([base0])[0][0], s=36, c="#10b981", edgecolors="white", linewidths=0.8, zorder=31)
txt(ax, view, right_tcp_r, "右手 TCP（名义）\n到桌沿约 281mm", (-180,-145), 8.5, "#b91c1c", ha="right")
txt(ax, view, [0,0,top_z-100], "URDF 整身\n当前实测姿态\nFSM=%d\nO6 手" % fsm, (-190,60), 9, "#111827", ha="right")

# ---- 前视 ----
ax = axes[0,1]; view = views["front"]
sh_l = data.oMf[model.getFrameId("left_shoulder_pitch_link")].translation*1000
sh_r = data.oMf[model.getFrameId("right_shoulder_pitch_link")].translation*1000
dim(ax, view, sh_r, sh_l, "肩宽 ≈ %.0f mm" % abs(sh_l[1]-sh_r[1]), (0,35))
for o in D["objects"]:
    if o["cls"] in ("red_basket","blue_basket"):
        b=o["base_xyz_mm"]; col="#b91c1c" if o["cls"]=="red_basket" else "#1d4ed8"
        txt(ax, view, p2r([b[0],b[1],zt]), o["cls"]+" y=%.0f" % b[1],
            (-110,25) if b[1] < 0 else (80,25), 8, col,
            ha="right" if b[1] < 0 else "left")
txt(ax, view, left_tcp_r, "左 TCP", (65,-20), 8, "#111827")
txt(ax, view, right_tcp_r, "右 TCP", (-65,-20), 8, "#111827", ha="right")


# ---- 俯视 ----
ax = axes[1,0]; view = views["top"]
dim(ax, view, p2r([0,0,0]), p2r([tg["axis_xy"][0],tg["axis_xy"][1],0]),
    "瓶轴距基座 %.0f mm" % math.hypot(*tg["axis_xy"]), (0,28))
for o in D["objects"]:
    if o["cls"] in ("red_basket","blue_basket"):
        b=o["base_xyz_mm"]; col="#b91c1c" if o["cls"]=="red_basket" else "#1d4ed8"
        dim(ax, view, p2r([0,0,0]), p2r([b[0],b[1],0]),
            "%s %.0f mm" % ("红篮" if o["cls"]=="red_basket" else "蓝篮", math.hypot(b[0],b[1])),
            (35,-55) if b[1] < 0 else (35,55))
txt(ax, view, p2r([tg["axis_xy"][0],tg["axis_xy"][1],0]), "橙瓶（目标）", (25,35), 9, "#b45309")
for mm in D["measured"]:
    if mm["name"]=="green_bottle" and mm["axis_xy"][0] > 800:
        txt(ax, view, p2r([mm["axis_xy"][0],mm["axis_xy"][1],0]),
            "远处绿瓶\n距基座 %.0f mm（不可达）" % math.hypot(*mm["axis_xy"]), (-20,30), 8, "#15803d", ha="right")
        break
txt(ax, view, p2r([box[0],-600,zt]), "桌前沿 %.0f mm（骨盆系）" % box[0], (15,10), 8.5)
txt(ax, view, p2r([0,0,0]), "机器人基座 O", (-170,-40), 8.5, "#111827", ha="right")

# ---- 斜视 ----
ax = axes[1,1]; view = views["iso"]
labels = [
    (p2r([0,0,top_z-180]), "URDF 整身\n（当前姿态）", "#111827", (-220,100)),
    (p2r([tg["axis_xy"][0],tg["axis_xy"][1],tg["z_high"]]), "橙瓶（目标）", "#b45309", (70,105)),
    (p2r([696.2,-187.5,-10]), "红篮", "#b91c1c", (50,-55)),
    (p2r([692,235.7,-10]), "蓝篮", "#1d4ed8", (50,90)),
    (right_tcp_r, "Linker Hand O6\n（掌网格 + 指/拇指代理）", "#111827", (150,140)),
]
for p,s,c,off in labels:
    q2,_=view.proj([p])
    ax.annotate(s, xy=(q2[0,0],q2[0,1]), xytext=(q2[0,0]+off[0], q2[0,1]+off[1]),
                fontproperties=FONT, fontsize=9, color=c, ha="left", va="center",
                bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.85),
                arrowprops=dict(arrowstyle="-", lw=0.7, color="#666", shrinkA=0, shrinkB=2))

fig.suptitle("ATOM-W 当前全身与桌面场景（URDF + 同帧视觉，单位 mm）",
             fontproperties=FONTB, fontsize=20, y=0.985)
fig.text(0.012, 0.955,
         "机器人：DDS 实测 FSM=%d（阻尼态，手臂为当前实测，不是抓取姿态），腰 %.2f°，头 [%.2f, %.2f]°；桌面/瓶/篮：16:52 同帧 cl_measure（基座未移动）"
         % (fsm, waist_deg, math.degrees(q17[15]), math.degrees(q17[16])),
         fontproperties=FONT, fontsize=10, color="#374151")
fig.text(0.012, 0.058,
         "关键尺寸（骨盆系 / mm）：桌面 z_top=%.1f，箱体 x[%.0f, %.0f] y[%.0f, %.0f]（向下 500）；"
         "橙瓶 轴[%.1f, %.1f]，Ø%.1f×%.1f，距基座 %.0f；红篮 721、蓝篮 731；O6 手 177×76.5×40；"
         "整身高 %.0f（轮底；实际约 1544），桌面 %.0f（轮底；实际 800，实测 80cm），"
         "骨盆转轴→桌沿 350.1（实测 35cm）；大轴承前端→桌沿 229.6（实测 23cm）；右手 TCP→桌沿 280.7（名义）；建议抓取 43.7（桌面上 75）。"
         % (zt, box[0], box[1], box[2], box[3],
            tg["axis_xy"][0], tg["axis_xy"][1], 2*tg["radius_mm"], tg["height_mm"],
            math.hypot(*tg["axis_xy"]), top_z-floor_z, zt_root-floor_z),
         fontproperties=FONT, fontsize=9, color="#111827")
fig.text(0.012, 0.012,
         "注：URDF 网格为名义值；手为 Linker Hand O6（官方掌网格 + 官方 link origin 生成的指/拇指胶囊代理；"
         "URDF 自带的旧夹爪网格未使用）；瓶高为可见拟合；篮尺寸由检测框投影估算（约 420×250×100 mm）；桌面箱体取同帧深度。"
         "规划 cvol tz=-56.2，比箱体顶 -31.3 低 24.9 mm；抓取高度应使用箱体顶/局部桌面，不用 cvol。",
         fontproperties=FONT, fontsize=8, color="#6b7280")
plt.tight_layout(rect=[0,0.075,1,0.95])
fig.savefig(OUT, dpi=150, facecolor="white")
print("saved", OUT)
