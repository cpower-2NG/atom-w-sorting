# -*- coding: utf-8 -*-
"""展示姿态离线出图（只读本地文件，不碰机器人）：手掌朝上托盘 + 四指上翘护栏 + 拇指侧护栏 + 掌上纪念品。
画风沿用 work/grasp_integration/render_waypoints.py（正交视向、按面着色、尺寸标注），
数据来源全部是本地 URDF / 采集 pose，不连 DDS。

输出：<out>/display_pose.png   六视图（侧视/俯视/斜视 + 手部三近景）
运行（工作区根）：
  python -I -X utf8 work/display_pose/render_display_pose.py --out work/display_pose/out
可选：
  --q 7个关节角(deg)   --q6 6个手部角(deg)   --target x,y,z(掌心TCP) --table-z -35
"""
from __future__ import annotations
import argparse
import json
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.font_manager import FontProperties
from matplotlib.gridspec import GridSpec
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
MIRROR = os.path.join(WS, "work", "offline_pc2", "atom_sorting")
sys.path.insert(0, MIRROR)
sys.path.insert(0, os.path.join(MIRROR, "atom_skill"))
from atom_skill.kinematics import AtomKinematics, make_se3, rot_axis as kin_rot_axis, rot_z  # noqa: E402

BODY_URDF = os.path.join(WS, "work", "vr_data", "urdf_p2_full", "atom-w-p2-local.urdf")
HAND_URDF = os.path.join(WS, "work", "vr_data", "urdf_atom_p2", "atom.urdf")
POSE_JSON = os.path.join(WS, "work", "offline_pc2", "plans", "final_01", "pose.json")
REMOTE, LOCAL = "/home/dobotpc2/atom-w-p2/", os.path.join(os.path.dirname(BODY_URDF), "atom-w-p2")
FP = FontProperties(fname="C:/Windows/Fonts/msyh.ttc")
FPB = FontProperties(fname="C:/Windows/Fonts/msyhbd.ttc")
HULL_AFTER, MAX_HULL_PTS = 600, 1100

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=os.path.join(HERE, "out"))
ap.add_argument("--pose-json", default=POSE_JSON, help="机身/腰/头/左臂/升降的离线采集 pose.json")
ap.add_argument("--target", default="430,-195,270", help="掌心 TCP 目标 x,y,z（mm，基座系）；--q 不给时用它解 IK")
ap.add_argument("--q", default=None, help="直接给 7 个右臂关节角（deg，逗号分隔），跳过 IK")
ap.add_argument("--q6", default="120,120,120,120,20,130", help="手部 6 角（deg）：小指/无名/中/食/拇指弯曲/拇指旋转")
ap.add_argument("--table-z", type=float, default=-35.0, help="桌面高度（基座系 mm）；与 12-04 现场桌面一致")
ap.add_argument("--edge-x", type=float, default=365.0, help="桌前沿 x（基座系 mm）")
ap.add_argument("--dpi", type=int, default=150)
args = ap.parse_args()

kin = AtomKinematics.from_config(yaml.safe_load(open(os.path.join(MIRROR, "config", "robot_config.yaml"), encoding="utf-8")))
pose = json.load(open(args.pose_json, encoding="utf-8"))
os.makedirs(args.out, exist_ok=True)
waist = float(pose["waist_deg"])
head_deg = [float(v) for v in pose["head_deg"]]
q_left = [float(v) for v in pose["left_arm_deg"]]
hips_mm = float(pose["hips_height_mm"])

# 水平桌面：tz_at 恒为 table_z；h_above = z - table_z
TABLE_Z = float(args.table_z)
EDGE_X = float(args.edge_x)
TX1, TY0, TY1 = 931.0, -360.0, 725.0
Z_FLOOR = TABLE_Z - 800.0


def tz_at(x, y):
    return TABLE_Z


def h_above(p):
    return np.asarray(p, float)[..., 2] - TABLE_Z


def normalize(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def rot_axis(axis, ang):
    a = normalize(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ \
        np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def se3(xyz=(0, 0, 0), R=np.eye(3)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.asarray(xyz, float)
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3], Ti[:3, 3] = T[:3, :3].T, -T[:3, :3].T @ T[:3, 3]
    return Ti


def tf(T, V_mm):
    return (T @ np.c_[np.asarray(V_mm, float) / 1000.0, np.ones(len(V_mm))].T).T[:, :3] * 1000.0


# ------------------------------------------------------------------ URDF：机身 + O6 手
def parse_urdf(path, keep):
    root = ET.parse(path).getroot()
    J, VIS = {}, {}
    for j in root.iter("joint"):
        nm = j.get("name") or ""
        pa, ch = j.find("parent"), j.find("child")
        if not nm or not keep(nm) or pa is None or ch is None:
            continue
        if "ag95" in nm or "flange" in nm:
            continue
        o, a = j.find("origin"), j.find("axis")
        xyz = [float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()]
        rp = [float(v) for v in (o.get("rpy") if o is not None else "0 0 0").split()]
        J[nm] = {"parent": pa.get("link"), "child": ch.get("link"), "T": se3(xyz, rpy_R(*rp)),
                 "axis": np.array([float(v) for v in a.get("xyz").split()]) if a is not None else None}
    for lk in root.iter("link"):
        if not keep(lk.get("name") or ""):
            continue
        vs = []
        for v in lk.findall("visual"):
            o, m = v.find("origin"), v.find("geometry/mesh")
            if m is None:
                continue
            fn = m.get("filename")
            fn = os.path.join(LOCAL, fn[len(REMOTE):].lstrip('/')) if fn.startswith(REMOTE) else (fn if os.path.isabs(fn) else os.path.join(os.path.dirname(path), fn))
            xyz = [float(x) for x in (o.get("xyz") if o is not None else "0 0 0").split()]
            rp = [float(x) for x in (o.get("rpy") if o is not None else "0 0 0").split()]
            vs.append((fn, np.array([float(x) for x in (m.get("scale") or "1 1 1").split()]), se3(xyz, rpy_R(*rp))))
        VIS[lk.get("name")] = vs
    return J, VIS


J, VIS = parse_urdf(BODY_URDF, lambda nm: not nm.startswith(("R_", "L_")))
Jh, VISh = parse_urdf(HAND_URDF, lambda nm: nm.startswith(("R_", "L_")))
J.update(Jh)
VIS.update(VISh)
CHILDREN = {}
for _nm, _j in J.items():
    CHILDREN.setdefault(_j["parent"], []).append(_nm)
ROOT = "chassis_link"
R_ARM = ["right_%s_joint" % s for s in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch", "elbow_roll", "wrist_pitch", "wrist_yaw")]
L_ARM = [n.replace("right_", "left_") for n in R_ARM]
RIGHT_LINKS = {lk for lk in VIS if lk.startswith("right_") or lk.startswith("R_")}
HAND_LINKS = {lk for lk in VIS if lk.startswith("R_")}


def hand_q(prefix, q6):
    out = {}
    for i, f in enumerate(("pinky", "ring", "middle", "index")):
        p_ = float(np.clip(math.radians(0.60 * (176.7 - q6[i])), 0.0, 1.7))
        out["%s_%s_proximal_joint" % (prefix, f)] = p_
        out["%s_%s_intermediate_joint" % (prefix, f)] = p_
    pit = float(np.clip(math.radians(0.641 * q6[4]), -0.1, 0.6))
    out[prefix + "_thumb_proximal_yaw_joint"] = float(np.clip(math.radians(165.0 - q6[5]), -0.1, 1.3))
    out[prefix + "_thumb_proximal_pitch_joint"] = pit
    out[prefix + "_thumb_intermediate_joint"] = 1.6 * pit
    out[prefix + "_thumb_distal_joint"] = 2.4 * pit
    return out


ok_lift, lift_q, _msg = AtomKinematics.ik_hips_height_rad(hips_mm)
if "hips_q_deg" in pose:
    lift_q = [math.radians(float(v)) for v in pose["hips_q_deg"]]
else:
    assert ok_lift, "升降高度反解失败"
LIFT_SRC = "采集里的升降三轴实测值" if "hips_q_deg" in pose else "按升降高度 %.1f mm 反解" % hips_mm


def joint_map(q_right, q6):
    qj = {"crus_pitch_joint": lift_q[0], "thigh_pitch_joint": lift_q[1], "plevis_pitch_joint": lift_q[2],
          "body_yaw_joint": math.radians(waist), "head_yaw_joint": math.radians(head_deg[0]), "head_pitch_joint": math.radians(head_deg[1])}
    qj.update({n: math.radians(v) for n, v in zip(R_ARM, q_right)})
    qj.update({n: math.radians(v) for n, v in zip(L_ARM, q_left)})
    qj.update(hand_q("R", q6))
    qj.update(hand_q("L", [176.7] * 4 + [53.6, 165.0]))
    return qj


def fk(qj):
    out = {}

    def rec(link, T):
        out[link] = T
        for jn in CHILDREN.get(link, ()):
            j = J[jn]
            Tc = T @ j["T"]
            if j["axis"] is not None:
                Tc = Tc @ se3(R=rot_axis(j["axis"], float(qj.get(jn, 0.0))))
            rec(j["child"], Tc)
    rec(ROOT, np.eye(4))
    return out


# ------------------------------------------------------------------ 网格
MESH = {}


def load_stl(path):
    b = open(path, "rb").read()
    if b.lstrip()[:5] == b"solid" and b"facet" in b[:400]:
        v = np.array(re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", b.decode("ascii", "ignore")), float)
        return v, np.arange(len(v), dtype=np.int64).reshape(-1, 3)
    n = struct.unpack("<I", b[80:84])[0]
    rec = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).astype(np.float64), np.arange(n * 3, dtype=np.int64).reshape(-1, 3)


def signed_vol(V, F):
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    return float(np.einsum("ij,ij->i", A, np.cross(B, C)).sum()) / 6.0


def mesh_of(path):
    if path not in MESH:
        V, F = load_stl(path)
        ext = np.maximum(V.max(0) - V.min(0), 1e-9)
        vol = signed_vol(V, F)
        closed = abs(vol) > 0.05 * float(np.prod(ext))
        if vol < 0 and closed:
            F = F[:, ::-1]
        if len(F) > HULL_AFTER:
            P = np.unique(np.round(V, 6), axis=0)
            k = int(math.ceil(len(P) / float(MAX_HULL_PTS)))
            DIRS = np.array([[a, b, c] for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)], float)
            S = np.vstack([P[::k], P[np.argmax(P @ DIRS.T, axis=0)]])
            hull = ConvexHull(S)
            V, F = S, hull.simplices.astype(np.int64)
            fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            flip = np.einsum("ij,ij->i", fn, hull.equations[:, :3]) < 0
            F[flip] = F[flip][:, ::-1]
            assert signed_vol(V, F) > 0
            closed = True
        MESH[path] = (V, F, closed)
    return MESH[path]


def color_of(link):
    n = link.lower()
    if "whell" in n or "chassis" in n:
        return "#2f3438"
    if "crus" in n or "thigh" in n or "plevis" in n:
        return "#9aa3a8"
    if "body_yaw" in n:
        return "#e8ecef"
    if "head" in n:
        return "#f2f4f6"
    if "camera_bracket" in n:
        return "#4a5056"
    if n.startswith("r_"):
        if "thumb" in n:
            return "#0f5f33"
        return "#137a3e" if ("_proximal" in n or "_intermediate" in n or "_distal" in n) else "#25b862"
    if n.startswith("l_"):
        return "#dfe5e9" if ("thumb" in n or "_proximal" in n or "_intermediate" in n or "_distal" in n) else "#c9d1d9"
    if n.startswith("right_"):
        return "#19a24f"
    if n.startswith("left_"):
        return "#cfd6db"
    return "#c8ced3"


def mesh_items(Tw, links, alpha=1.0):
    items = []
    for lk in sorted(links):
        T = Tw.get(lk)
        if T is None:
            continue
        col = np.array(matplotlib.colors.to_rgb(color_of(lk)))
        for path, sc, Tv in VIS.get(lk, ()):
            if not os.path.exists(path):
                print("[WARN] 缺网格", path)
                continue
            V, F, closed = mesh_of(path)
            if len(F):
                items.append({"V": tf(T @ Tv, V * sc * 1000.0), "F": F, "color": col, "alpha": alpha, "cull": closed, "link": lk})
    return items


# ------------------------------------------------------------------ 场景/道具（基座系 mm）
HEXA_F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])


def box_mesh(c, e):
    x0, x1, y0, y1, z0, z1 = c[0] - e[0] / 2, c[0] + e[0] / 2, c[1] - e[1] / 2, c[1] + e[1] / 2, c[2] - e[2] / 2, c[2] + e[2] / 2
    V = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    return V, HEXA_F.copy()


def cyl_mesh(r, h, n=40):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    V = np.vstack([np.c_[r * np.cos(a), r * np.sin(a), np.zeros(n)], np.c_[r * np.cos(a), r * np.sin(a), np.full(n, h)], [[0, 0, 0], [0, 0, h]]])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return V, np.array(F, dtype=np.int64)


def sphere_mesh(r, n=18):
    th = np.linspace(0, np.pi, n + 1)
    ph = np.linspace(0, 2 * np.pi, 2 * n, endpoint=False)
    V = [[r * math.sin(t) * math.cos(p), r * math.sin(t) * math.sin(p), r * math.cos(t)] for t in th for p in ph]
    V = np.array(V, float)
    F = []
    for i in range(n):
        for j in range(2 * n):
            a = i * 2 * n + j
            b = i * 2 * n + (j + 1) % (2 * n)
            c = (i + 1) * 2 * n + j
            d = (i + 1) * 2 * n + (j + 1) % (2 * n)
            F += [[a, b, d], [a, d, c]]
    return V, np.array(F, dtype=np.int64)


def merge(parts):
    Vs, Fs, off = [], [], 0
    for V, F in parts:
        Vs.append(V)
        Fs.append(F + off)
        off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def to_rgb(h):
    return np.array(matplotlib.colors.to_rgb(h))


def table_items():
    th = 30.0
    V8 = np.array([[x, y, z] for x in (EDGE_X, TX1) for y in (TY0, TY1) for z in (TABLE_Z - th, TABLE_Z)], float)
    slab = {"V": V8, "F": HEXA_F.copy(), "color": to_rgb("#c9a87c"), "alpha": 0.82, "cull": True, "link": "table"}
    return [slab]


FLOOR_RECT = np.array([[-650, -800, Z_FLOOR], [1100, -800, Z_FLOOR], [1100, 950, Z_FLOOR], [-650, 950, Z_FLOOR], [-650, -800, Z_FLOOR]])
SCENE = table_items()


# ------------------------------------------------------------------ 视图 + 画法
LIGHT = normalize([0.35, -0.45, 0.82])


class View:
    def __init__(self, right, up, eye):
        self.R = np.c_[normalize(right), normalize(up), normalize(eye)]

    def proj(self, P):
        Q = np.asarray(P, float) @ self.R
        return Q[:, :2], Q[:, 2]


V_SIDE = View([1, 0, 0], [0, 0, 1], [0, -1, 0])
V_TOP = View([1, 0, 0], [0, 1, 0], [0, 0, 1])
V_FRONT = View([0, 1, 0], [0, 0, 1], [-1, 0, 0])
V_ISO = View([1.25, 1.15, 0.0], [0, 0, 1], [1.2, -1.35, 0.85])


def vertex_normals(V, F):
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    fn = np.cross(B - A, C - A)
    N = np.zeros_like(V)
    for k in range(3):
        np.add.at(N, F[:, k], fn)
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)


def px_scale(ax):
    x0, x1 = ax.get_xlim()
    y0, y1 = ax.get_ylim()
    bb = ax.get_position()
    w = bb.width * ax.figure.get_figwidth() * ax.figure.dpi
    h = bb.height * ax.figure.get_figheight() * ax.figure.dpi
    return min(w / max(x1 - x0, 1e-9), h / max(y1 - y0, 1e-9))


def draw(ax, view, items):
    polys, cols, deps = [], [], []
    for it in items:
        V, F = it["V"], it["F"]
        if F is None or len(F) == 0:
            continue
        A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        n = np.cross(B - A, C - A)
        nn = np.linalg.norm(n, axis=1)
        keep = nn > 1e-9
        F, n = F[keep], n[keep] / nn[keep, None]
        Nv = vertex_normals(V, F)
        if it["cull"]:
            keep = n @ view.R[:, 2] > 0
            F, n = F[keep], n[keep]
            if len(F) == 0:
                continue
        Q = V @ view.R
        polys.append(Q[F][:, :, :2])
        deps.append(Q[F][:, :, 2].mean(1))
        nm = Nv[F].mean(1)
        nm /= np.maximum(np.linalg.norm(nm, axis=1, keepdims=True), 1e-12)
        sh = 0.50 + 0.50 * np.abs(nm @ LIGHT)
        cols.append(np.c_[np.clip(it["color"][None, :] * sh[:, None], 0, 1), np.full(len(F), it["alpha"])])
    if not polys:
        return
    P = np.vstack(polys)
    C = np.vstack(cols)
    order = np.argsort(np.concatenate(deps), kind="stable")
    P = P[order]
    dvec = P - P.mean(1, keepdims=True)
    dvec /= np.maximum(np.linalg.norm(dvec, axis=2, keepdims=True), 1e-9)
    ax.add_collection(PolyCollection(P + dvec * (0.3 / px_scale(ax)), facecolors=C[order], edgecolors="none", antialiaseds=True, closed=True))


def txt(ax, view, p, s, off=(0, 0), fs=9.5, color="black", ha="left", va="center"):
    q2, _ = view.proj(np.asarray(p, float)[None, :])
    ax.annotate(s, xy=(q2[0, 0], q2[0, 1]), xytext=(q2[0, 0] + off[0], q2[0, 1] + off[1]), fontproperties=FP, fontsize=fs, color=color, ha=ha, va=va,
                bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="none", alpha=0.85),
                arrowprops=dict(arrowstyle="-", lw=0.6, color="#777", shrinkA=0, shrinkB=2), zorder=20)


def dim(ax, view, p1, p2, s, off=(0, 0), fs=9.5, color="#333"):
    a, _ = view.proj(np.asarray([p1, p2], float))
    ax.annotate("", xy=(a[1, 0], a[1, 1]), xytext=(a[0, 0], a[0, 1]), arrowprops=dict(arrowstyle="<->", lw=0.9, color=color), zorder=19)
    ax.text((a[0, 0] + a[1, 0]) / 2 + off[0], (a[0, 1] + a[1, 1]) / 2 + off[1], s, fontproperties=FP, fontsize=fs, ha="center", va="center", color=color,
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.9), zorder=20)


def dot(ax, view, p, c, s=46, marker="o", z=22, hollow=False):
    q2, _ = view.proj(np.asarray(p, float)[None, :])
    kw = dict(c="none", edgecolors=c, linewidths=1.4) if hollow else dict(c=c, edgecolors="white", linewidths=0.9)
    ax.scatter([q2[0, 0]], [q2[0, 1]], s=s, marker=marker, zorder=z, **kw)


def panel_title(ax, s):
    ax.text(0.012, 0.975, s, transform=ax.transAxes, ha="left", va="top", fontproperties=FPB, fontsize=15, zorder=30,
            bbox=dict(boxstyle="square,pad=0.25", fc="white", ec="none", alpha=0.8))


def floor_wire(ax, view):
    P2, _ = view.proj(FLOOR_RECT)
    ax.plot(P2[:, 0], P2[:, 1], color="#b0b5bb", lw=0.7, zorder=11)


def set_full(ax, view, kind, items=()):
    ax.set_aspect("equal")
    ax.axis("off")
    if kind == "side":
        ax.set_xlim(-560, 1010)
        ax.set_ylim(Z_FLOOR - 50, 1010)
    elif kind == "top":
        ax.set_xlim(-560, 1010)
        ax.set_ylim(-700, 870)
    else:
        P2, _ = view.proj(np.vstack([it["V"] for it in items] + [[[0, 0, 0]]]))
        ax.set_xlim(P2[:, 0].min() - 90, P2[:, 0].max() + 90)
        ax.set_ylim(P2[:, 1].min() - 60, P2[:, 1].max() + 60)


def set_zoom(ax, view, center, half):
    hx, hy = (half, half) if np.isscalar(half) else half
    c2, _ = view.proj(np.asarray(center, float)[None, :])
    ax.set_xlim(c2[0, 0] - hx, c2[0, 0] + hx)
    ax.set_ylim(c2[0, 1] - hy, c2[0, 1] + hy)
    ax.set_aspect("equal")
    ax.axis("off")


# ------------------------------------------------------------------ 本姿态：目标 / 手型
q6 = [float(v) for v in args.q6.split(",")]
assert len(q6) == 6, "q6 需要 6 个数：小指,无名,中,食,拇指弯曲,拇指旋转"
TARGET = [float(v) for v in args.target.split(",")]
# 与 display_pose.py 规划器在同一目标/种子下解出的展示解（掌心正上、肘 −19.1°）。
# 只有显式给 --q 才换解；这样确认图与程序里的实际姿态一致。
DEFAULT_Q = [3.365, -0.871, 3.673, -19.085, 89.401, -4.531, -15.717]
if args.q:
    Q = [float(v) for v in args.q.split(",")]
    assert len(Q) == 7
else:
    Q = list(DEFAULT_Q)
    print("使用固定展示解 q=%s（与 display_pose.py 一致）" % [round(v, 1) for v in Q])

Q = [round(v, 3) for v in Q]
T_TCP = kin.fk_arm_se3("right_arm", np.radians(Q), waist_q_rad=math.radians(waist), use_tcp=True)
T_WRIST = kin.fk_arm_se3("right_arm", np.radians(Q), waist_q_rad=math.radians(waist), use_tcp=False)
TCP = T_TCP[:3, 3] * 1000.0
WRIST = T_WRIST[:3, 3] * 1000.0
TILT = math.degrees(math.acos(min(1.0, abs(float(T_TCP[2, 2])))))       # 手 Z 轴（掌宽方向）与竖直夹角；90° = 掌心朝上
PALM_UP = math.degrees(math.acos(min(1.0, abs(float(T_TCP[1, 2])))))    # 掌法线 Y 与竖直夹角；0° = 掌心正上

# 纪念品：掌面上一个很轻的小摆件（底座 Ø46×8 + 球 Ø44，总高约 52），只为示意尺度
# 掌面在 TCP 系：y≈-7.6，掌中心 x≈-45，z≈-2
SOU_X, SOU_Y0, SOU_Z = -44.0, -7.6, -2.0
SOU_PARTS = [cyl_mesh(23.0, 8.0, 32), sphere_mesh(22.0, 16)]
V1, F1 = SOU_PARTS[0]
V2, F2 = SOU_PARTS[1]
V1 = V1 + np.array([0, 0, 0]); V2 = V2 + np.array([0, 0, 8.0 + 22.0])
SOU_V, SOU_F = merge([(V1, F1), (V2, F2)])
# 纪念品局部坐标的 +Z 是“高度”；TCP 系里掌法线是 +Y → 绕 X 转 −90°，把高度转到掌法线方向
RZ2Y = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
SOU_T = T_TCP @ se3([SOU_X / 1000.0, SOU_Y0 / 1000.0, SOU_Z / 1000.0], RZ2Y)
SOU_ITEMS = [{"V": tf(SOU_T, SOU_V), "F": SOU_F, "color": to_rgb("#d4a017"), "alpha": 0.95, "cull": True, "link": "souvenir"}]

# 手型名称与指尖/拇指点（用于标注）
FINGER_NAMES = ("小指", "无名", "中", "食")
HAND_DESC = "四指 %s° 上翘；拇指 弯%.0f°/转%.0f°" % ("/".join("%.0f" % v for v in q6[:4]), q6[4], q6[5])

LINKS = fk(joint_map(Q, q6))
TB = inv(LINKS["plevis_pitch_link"])                                     # 底盘系 → 基座系
STATIC = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, set(VIS) - RIGHT_LINKS)
ARM = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, RIGHT_LINKS)
ITEMS = STATIC + SCENE + ARM + SOU_ITEMS

# 自检：URDF FK vs 本项目运动学
_err = float(np.linalg.norm((TB @ LINKS["right_wrist_yaw_link"])[:3, 3] - WRIST / 1000.0)) * 1000.0
print("URDF 臂链 FK 与本项目运动学的腕轴位置差 %.3f mm" % _err)
assert _err < 1.0, "URDF 臂链与本项目运动学不一致"
_Tg = (TB @ LINKS["right_wrist_yaw_link"]) @ np.array([0.170, 0.035, 0.0, 1.0])
_err2 = float(np.linalg.norm(_Tg[:3] * 1000.0 - TCP))
print("掌心 TCP：URDF %.1f mm vs 运动学 %.1f mm（差 %.2f）" % (np.linalg.norm(_Tg[:3] * 1000), np.linalg.norm(TCP), _err2))
assert _err2 < 1.0

# 手部网格最低点/最前点/护栏高度
hv = np.vstack([it["V"] for it in ARM if it["link"] in HAND_LINKS])
low = float((hv[:, 2] - TABLE_Z).min())
front_x = float(hv[:, 0].max())
# 四指护栏：所有指节网格点里，沿掌法线（+Y）离“掌面”最高的点。掌面在 TCP 系 y≈−7.6 mm。
PALM_SURF_Y = -7.6
finger_pts = []
for f in ("index", "middle", "ring", "pinky"):
    for lk in ("R_%s_proximal" % f, "R_%s_intermediate" % f):
        for path, sc, Tv in VIS.get(lk, ()):
            Vv, _Ff, _c = mesh_of(path)
            finger_pts.append(tf(TB @ LINKS[lk] @ Tv, Vv * sc * 1000.0))
finger_pts = np.vstack(finger_pts)
# 最前点（便于标注）：每个手指末端网格里沿 TCP +X 最远的点
fingertip_pts = []
for f in ("index", "middle", "ring", "pinky"):
    lk = "R_%s_intermediate" % f
    for path, sc, Tv in VIS.get(lk, ()):
        Vv, _Ff, _c = mesh_of(path)
        pts = tf(TB @ LINKS[lk] @ Tv, Vv * sc * 1000.0)
        fingertip_pts.append(pts[pts[:, 0].argmax()])
fingertip_pts = np.array(fingertip_pts)
fence_up = float(((finger_pts - TCP) @ T_TCP[:3, 1]).max()) - PALM_SURF_Y   # 离掌面高度
fence_fwd = float(((finger_pts - TCP) @ T_TCP[:3, 0]).max())
thumb_tip = None
thumb_pts = []
for path, sc, Tv in VIS.get("R_thumb_distal", ()):
    Vv, _Ff, _c = mesh_of(path)
    pts = tf(TB @ LINKS["R_thumb_distal"] @ Tv, Vv * sc * 1000.0)
    thumb_pts.append(pts)
    thumb_tip = pts[np.argmax(np.linalg.norm(pts - WRIST, axis=1))]
thumb_pts = np.vstack(thumb_pts)
thumb_up = float(((thumb_pts - TCP) @ T_TCP[:3, 1]).max()) - PALM_SURF_Y
thumb_side = float(((thumb_pts - TCP) @ T_TCP[:3, 2]).max())
print("手部：最低点离桌 %+.0f mm  最前端 x=%.0f  四指护栏高 %.0f mm（离掌面）  拇指尖上 %.0f / 侧 %.0f mm" % (
    low, front_x, fence_up, thumb_up, thumb_side))
print("TCP=(%.0f, %.0f, %.0f)  离桌 %+.0f  掌心朝上偏差 %.1f°  肘 %.1f°" % (
    TCP[0], TCP[1], TCP[2], TCP[2] - TABLE_Z, PALM_UP, Q[3]))
print("右手关节(°) 肩俯/肩滚/肩偏/肘/前臂滚/腕俯/腕偏 = " + " ".join("%.1f" % v for v in Q))

# ------------------------------------------------------------------ 出图
info1 = "TCP=(%.0f, %.0f, %.0f)    离桌 %+.0f    掌心朝上 %.1f°    肘 %.1f°    手最低点离桌 %+.0f    手最前端 x=%.0f    手形：%s" % (
    TCP[0], TCP[1], TCP[2], TCP[2] - TABLE_Z, PALM_UP, Q[3], low, front_x, HAND_DESC)
info2 = "右臂关节(°) 肩俯/肩滚/肩偏/肘/前臂滚/腕俯/腕偏 = " + " ".join("%.1f" % v for v in Q)
info3 = "护栏：四指尖沿掌法线上翘 %+.0f mm、前伸 %+.0f mm；拇指尖上 %+.0f / 外侧 %+.0f mm；纪念品为示意（Ø46，总高约 52），实物很轻。" % (
    fence_up, fence_fwd, thumb_up, thumb_side)
NOTE1 = ("单位 mm，基座系 = 骨盆俯仰轴原点。机身/双臂/头 = URDF 网格（大件取凸包），手 = Linker O6（指/拇指按 DDS 手形摆位）；"
         "下肢按%s摆放，仅作参照。" % LIFT_SRC)
NOTE2 = "右臂=绿色，左臂=灰蓝，机身=灰，纪念品=金色（示意），TCP=红点。桌面按水平面 z=%.0f 画，前沿 x=%.0f。" % (TABLE_Z, EDGE_X)

fig = plt.figure(figsize=(19.5, 13.6))
gs = GridSpec(2, 3, figure=fig, left=0.012, right=0.988, top=0.878, bottom=0.072, wspace=0.03, hspace=0.03)
fig.suptitle("展示姿态：前举托盘 + 四指/拇指护栏（掌心朝上）", fontproperties=FPB, fontsize=22, x=0.012, ha="left", y=0.978)
fig.text(0.012, 0.941, info1, fontproperties=FP, fontsize=13, color="#111827")
fig.text(0.012, 0.918, info2, fontproperties=FP, fontsize=13, color="#111827")
fig.text(0.012, 0.897, info3, fontproperties=FP, fontsize=11.5, color="#374151")
fig.text(0.012, 0.052, NOTE1, fontproperties=FP, fontsize=10.5, color="#374151")
fig.text(0.012, 0.034, NOTE2, fontproperties=FP, fontsize=10.5, color="#374151")
fig.text(0.012, 0.016, "注：掌心 TCP 在腕轴前 170 mm、掌面上方 35 mm；四指以近/中节各 %.0f° 上翘形成护栏，拇指转到食指侧。" % (0.6 * (176.7 - q6[0])),
         fontproperties=FP, fontsize=10, color="#6b7280")

# ① 侧视
ax = fig.add_subplot(gs[0, 0])
set_full(ax, V_SIDE, "side")
draw(ax, V_SIDE, ITEMS)
panel_title(ax, "① 右侧视（X–Z）")
ax.plot([-560, 1010], [Z_FLOOR, Z_FLOOR], color="#9aa0a6", lw=0.9, alpha=0.7, zorder=14)
z_edge = tz_at(EDGE_X, -180.0)
ax.plot([EDGE_X, EDGE_X], [z_edge - 40, z_edge + 40], color="#8a6a43", lw=2.4, zorder=15)
txt(ax, V_SIDE, [EDGE_X, -180.0, z_edge - 40], "桌前沿 x=%.0f" % EDGE_X, (14, -62), 9.5, "#8a6a43")
dot(ax, V_SIDE, [0, 0, 0], "#10b981", 40)
txt(ax, V_SIDE, [0, 0, 0], "基座 O", (-12, -30), 9.5, "#065f46", ha="right")
dot(ax, V_SIDE, TCP, "#dc2626")
dim(ax, V_SIDE, [TCP[0], TCP[1], TABLE_Z], [TCP[0], TCP[1], TCP[2]], "离桌 %+.0f" % (TCP[2] - TABLE_Z),
    (58, 0) if TCP[0] >= EDGE_X else (-62, 0), 9.5)
txt(ax, V_SIDE, [TCP[0], TCP[1], TCP[2] - 40], "掌心 TCP", (10, -40), 10, "#b91c1c")
# 肘角/上臂不伸直标注
txt(ax, V_SIDE, (TB @ LINKS["right_elbow_roll_link"])[:3, 3] * 1000.0, "肘 %.0f°（未伸直）" % abs(Q[3]), (-120, 26), 9.5, "#065f46")

# ② 俯视
ax = fig.add_subplot(gs[0, 1])
set_full(ax, V_TOP, "top")
draw(ax, V_TOP, ITEMS)
panel_title(ax, "② 俯视（X–Y）")
ax.plot([EDGE_X, EDGE_X], [-700, 870], color="#8a6a43", lw=1.2, ls="--", alpha=0.8, zorder=15)
txt(ax, V_TOP, [EDGE_X, 830, 0], "桌前沿 x=%.0f" % EDGE_X, (-8, 0), 9.5, "#8a6a43", ha="right")
dot(ax, V_TOP, [0, 0, 0], "#10b981", 40)
dot(ax, V_TOP, TCP, "#dc2626")
dim(ax, V_TOP, [EDGE_X, TCP[1], 0], [TCP[0], TCP[1], 0], "TCP 距桌前沿 %+.0f" % (TCP[0] - EDGE_X), (0, 46), 9.5)
txt(ax, V_TOP, TCP, "TCP", (-18, -38), 10, "#b91c1c", ha="right")
txt(ax, V_TOP, TCP + np.array([30, 20, 0]), "纪念品", (30, 42), 10, "#a16207")

# ③ 斜视
ax = fig.add_subplot(gs[0, 2])
set_full(ax, V_ISO, "iso", ITEMS)
draw(ax, V_ISO, ITEMS)
panel_title(ax, "③ 斜视（右前上方）")
floor_wire(ax, V_ISO)
dot(ax, V_ISO, TCP, "#dc2626")
txt(ax, V_ISO, TCP, "TCP（掌心）", (40, 70), 10, "#b91c1c")
txt(ax, V_ISO, TCP + np.array([0, 0, 30]), "纪念品（示意）", (70, 60), 10, "#a16207")

# ④⑤⑥ 手部近景：中心取掌心上方一点（让护栏和纪念品都进画面）
ctr = TCP + np.array([8.0, 0.0, 18.0])
for col, (vw, ttl) in enumerate(((V_TOP, "④ 手部俯视近景（X–Y）"), (V_SIDE, "⑤ 手部右侧视近景（X–Z）"), (V_FRONT, "⑥ 手部正前方近景（Y–Z，从纪念品那头看）"))):
    ax = fig.add_subplot(gs[1, col])
    set_zoom(ax, vw, ctr, 225.0)
    draw(ax, vw, ARM + SOU_ITEMS)
    panel_title(ax, ttl)
    dot(ax, vw, TCP, "#dc2626")
    if col == 0:
        txt(ax, vw, TCP, "TCP", (-16, -38), 10, "#b91c1c", ha="right")
        txt(ax, vw, WRIST, "腕轴", (0, 42), 10, "#065f46")
        txt(ax, vw, TCP + np.array([30, 20, 0]), "纪念品", (10, -46), 10, "#a16207")
    if col == 1:
        _top = finger_pts[np.argmax(finger_pts @ T_TCP[:3, 1])]
        txt(ax, vw, _top, "四指护栏（上翘）", (6, 34), 9.5, "#065f46")
        txt(ax, vw, thumb_tip, "拇指护栏（侧）", (-20, -36), 9.5, "#065f46")
    if col == 2:
        txt(ax, vw, fingertip_pts.mean(0), "四指（上翘）", (0, 42), 10, "#065f46")
        txt(ax, vw, thumb_tip, "拇指（侧）", (-30, -32), 10, "#065f46")

fig.savefig(os.path.join(args.out, "display_pose.png"), dpi=args.dpi, facecolor="white")
plt.close(fig)
print("图:", os.path.join(args.out, "display_pose.png"))
