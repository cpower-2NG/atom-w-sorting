# -*- coding: utf-8 -*-
"""拍照姿态离线出图（P1–P4）：六视图（侧/俯/斜 + 手部三近景），带纪念品。

数据来源：pose_show.py 生成的 plan JSON（含双臂 q、手型、头/腰、纪念品与出图参数）
          + 本地 URDF 网格 + 12-04 采集 pose.json。不连 DDS、不碰机器人。

用法（工作区根）：
  python -I -X utf8 work/pose_show/render_pose_show.py --plan-dir work/pose_show/out --out work/pose_show/figs
  python -I -X utf8 work/pose_show/render_pose_show.py --plans <a.json> <b.json> --out ...
  --overview 额外生成 2×2 总览（四姿态斜视图）
"""
from __future__ import annotations

import argparse
import glob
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
ASSETS = os.environ.get("POSE_ASSETS", os.path.join(WS, "work"))
MIRROR = os.path.join(ASSETS, "offline_pc2", "atom_sorting")
sys.path.insert(0, MIRROR)
sys.path.insert(0, os.path.join(MIRROR, "atom_skill"))
from atom_skill.kinematics import AtomKinematics, make_se3, rot_axis, rot_z  # noqa: E402

BODY_URDF = os.path.join(ASSETS, "vr_data", "urdf_p2_full", "atom-w-p2-local.urdf")
HAND_URDF = os.path.join(ASSETS, "vr_data", "urdf_atom_p2", "atom.urdf")
POSE_JSON = os.path.join(ASSETS, "offline_pc2", "plans", "final_01", "pose.json")
REMOTE = "/home/dobotpc2/atom-w-p2/"
LOCAL = os.path.join(os.path.dirname(BODY_URDF), "atom-w-p2")
FP = FontProperties(fname="C:/Windows/Fonts/msyh.ttc")
FPB = FontProperties(fname="C:/Windows/Fonts/msyhbd.ttc")
HULL_AFTER, MAX_HULL_PTS = 600, 1100

ap = argparse.ArgumentParser()
ap.add_argument("--plan-dir", default=os.path.join(HERE, "out"), help="pose_show.py 的输出目录（取每个 pose 最新计划）")
ap.add_argument("--plans", nargs="*", default=None, help="显式给 plan JSON 列表")
ap.add_argument("--out", default=os.path.join(HERE, "figs"))
ap.add_argument("--pose-json", default=POSE_JSON, help="机身/腿/升降的采集 pose.json")
ap.add_argument("--dpi", type=int, default=150)
ap.add_argument("--overview", action="store_true", help="额外生成四姿态总览")
args = ap.parse_args()

kin = AtomKinematics.from_config(yaml.safe_load(open(os.path.join(MIRROR, "config", "robot_config.yaml"), encoding="utf-8")))
pose = json.load(open(args.pose_json, encoding="utf-8"))
os.makedirs(args.out, exist_ok=True)
waist_pose = float(pose["waist_deg"])
head_pose = [float(v) for v in pose["head_deg"]]
q_left_pose = [float(v) for v in pose["left_arm_deg"]]
hips_mm = float(pose["hips_height_mm"])
TABLE_Z, EDGE_X = -35.0, 365.0
TX1, TY0, TY1 = 931.0, -360.0, 725.0
Z_FLOOR = TABLE_Z - 800.0


def tz_at(x, y):
    return TABLE_Z


def normalize(v):
    v = np.asarray(v, float)
    return v / max(np.linalg.norm(v), 1e-12)


def rot_axis_np(axis, ang):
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


# ------------------------------------------------------------------ URDF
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
            fn = os.path.join(LOCAL, fn[len(REMOTE):].lstrip('/')) if fn.startswith(REMOTE) else (
                fn if os.path.isabs(fn) else os.path.join(os.path.dirname(path), fn))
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
R_ARM = ["right_%s_joint" % s for s in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                                        "elbow_roll", "wrist_pitch", "wrist_yaw")]
L_ARM = [n.replace("right_", "left_") for n in R_ARM]
RIGHT_LINKS = {lk for lk in VIS if lk.startswith(("right_", "R_"))}
LEFT_LINKS = {lk for lk in VIS if lk.startswith(("left_", "L_"))}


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
LIFT_SRC = "采集里的升降三轴实测值" if "hips_q_deg" in pose else "按升降高度 %.1f mm 反解" % hips_mm


def joint_map(qR, qL, q6R, q6L, waist, head):
    qj = {"crus_pitch_joint": lift_q[0], "thigh_pitch_joint": lift_q[1], "plevis_pitch_joint": lift_q[2],
          "body_yaw_joint": math.radians(waist), "head_yaw_joint": math.radians(head[0]),
          "head_pitch_joint": math.radians(head[1])}
    qj.update({n: math.radians(v) for n, v in zip(R_ARM, qR)})
    qj.update({n: math.radians(v) for n, v in zip(L_ARM, qL)})
    qj.update(hand_q("R", q6R))
    qj.update(hand_q("L", q6L))
    return qj


def fk(qj):
    out = {}

    def rec(link, T):
        out[link] = T
        for jn in CHILDREN.get(link, ()):
            j = J[jn]
            Tc = T @ j["T"]
            if j["axis"] is not None:
                Tc = Tc @ se3(R=rot_axis_np(j["axis"], float(qj.get(jn, 0.0))))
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
            DIRS = np.array([[a, b, c] for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
                             if (a, b, c) != (0, 0, 0)], float)
            S = np.vstack([P[::k], P[np.argmax(P @ DIRS.T, axis=0)]])
            hull = ConvexHull(S)
            V, F = S, hull.simplices.astype(np.int64)
            fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            flip = np.einsum("ij,ij->i", fn, hull.equations[:, :3]) < 0
            F[flip] = F[flip][:, ::-1]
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
                items.append({"V": tf(T @ Tv, V * sc * 1000.0), "F": F, "color": col, "alpha": alpha,
                              "cull": closed, "link": lk})
    return items


# ------------------------------------------------------------------ 场景/道具
HEXA_F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                   [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])


def box_mesh(c, e):
    x0, x1, y0, y1, z0, z1 = c[0] - e[0] / 2, c[0] + e[0] / 2, c[1] - e[1] / 2, c[1] + e[1] / 2, c[2] - e[2] / 2, c[2] + e[2] / 2
    V = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    return V, HEXA_F.copy()


def cyl_mesh(r, h, n=32):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    V = np.vstack([np.c_[r * np.cos(a), r * np.sin(a), np.zeros(n)],
                   np.c_[r * np.cos(a), r * np.sin(a), np.full(n, h)], [[0, 0, 0], [0, 0, h]]])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return V, np.array(F, dtype=np.int64)


def sphere_mesh(r, n=16):
    th = np.linspace(0, np.pi, n + 1)
    ph = np.linspace(0, 2 * np.pi, 2 * n, endpoint=False)
    V = np.array([[r * math.sin(t) * math.cos(p), r * math.sin(t) * math.sin(p), r * math.cos(t)]
                  for t in th for p in ph], float)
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
    return [{"V": V8, "F": HEXA_F.copy(), "color": to_rgb("#c9a87c"), "alpha": 0.82, "cull": True, "link": "table"}]


FLOOR_RECT = np.array([[-650, -800, Z_FLOOR], [1100, -800, Z_FLOOR], [1100, 950, Z_FLOOR],
                       [-650, 950, Z_FLOOR], [-650, -800, Z_FLOOR]])


# ---- 纪念品模型（局部 +Z 为“上”，底面在 z=0）----
def model_parts(kind, scale=1.0):
    if kind == "orb":
        base = cyl_mesh(18.0, 5.0, 28)
        ball = sphere_mesh(16.0, 14)
        ball = (ball[0] + np.array([0, 0, 5.0 + 16.0]), ball[1])
        return [("base", base, "#b8860b"), ("ball", ball, "#e0b000")]
    if kind == "trophy":
        base = cyl_mesh(16.0, 4.0, 28)
        stem = (cyl_mesh(4.5, 14.0, 16)[0] + np.array([0, 0, 4.0]), cyl_mesh(4.5, 14.0, 16)[1])
        cup = (cyl_mesh(12.0, 12.0, 24)[0] + np.array([0, 0, 18.0]), cyl_mesh(12.0, 12.0, 24)[1])
        top = (sphere_mesh(4.0, 10)[0] + np.array([0, 0, 30.5]), sphere_mesh(4.0, 10)[1])
        return [("base", base, "#b8860b"), ("stem", stem, "#d4a017"), ("cup", cup, "#e6b800"), ("top", top, "#f0c419")]
    if kind == "platter":
        # 大而轻的纪念盘：Ø248（scale 后可达 Ø370），浅盘 + 中心宝石
        base = cyl_mesh(118.0, 8.0, 48)
        lip = (cyl_mesh(124.0, 3.0, 48)[0] + np.array([0, 0, 8.0]), cyl_mesh(124.0, 3.0, 48)[1])
        face = (cyl_mesh(104.0, 3.0, 48)[0] + np.array([0, 0, 11.0]), cyl_mesh(104.0, 3.0, 48)[1])
        gem = (sphere_mesh(18.0, 14)[0] + np.array([0, 0, 32.0]), sphere_mesh(18.0, 14)[1])
        return [("base", base, "#a67c00"), ("lip", lip, "#d4a017"),
                ("face", face, "#e6c34a"), ("gem", gem, "#b03a2e")]
    if kind == "gift":
        body = box_mesh([0, 0, 15.0], [36.0, 36.0, 30.0])
        rib1 = box_mesh([0, 0, 31.5], [40.0, 6.0, 3.0])
        rib2 = box_mesh([0, 0, 31.5], [6.0, 40.0, 3.0])
        bow = sphere_mesh(5.0, 10)
        bow = (bow[0] + np.array([0, 0, 36.0]), bow[1])
        return [("box", body, "#b03a2e"), ("rib1", rib1, "#f1c40f"), ("rib2", rib2, "#f1c40f"), ("bow", bow, "#f1c40f")]
    raise ValueError(kind)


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


def _view_from(eye, right_hint):
    e = normalize(eye)
    r = normalize(np.asarray(right_hint, float) - e * float(np.dot(right_hint, e)))
    u = normalize(np.cross(e, r))
    return View(r, u, e)


# 低角度右前上方（仰拍）：给动态版总览多一点“海报”张力
V_HERO = _view_from([0.95, -1.0, -0.28], [1.0, 0.75, 0.0])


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
    ax.add_collection(PolyCollection(P + dvec * (0.3 / px_scale(ax)), facecolors=C[order], edgecolors="none",
                                     antialiaseds=True, closed=True))


def txt(ax, view, p, s, off=(0, 0), fs=9.5, color="black", ha="left", va="center"):
    q2, _ = view.proj(np.asarray(p, float)[None, :])
    ax.annotate(s, xy=(q2[0, 0], q2[0, 1]), xytext=(q2[0, 0] + off[0], q2[0, 1] + off[1]), fontproperties=FP,
                fontsize=fs, color=color, ha=ha, va=va,
                bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="none", alpha=0.85),
                arrowprops=dict(arrowstyle="-", lw=0.6, color="#777", shrinkA=0, shrinkB=2), zorder=20)


def dim(ax, view, p1, p2, s, off=(0, 0), fs=9.5, color="#333"):
    a, _ = view.proj(np.asarray([p1, p2], float))
    ax.annotate("", xy=(a[1, 0], a[1, 1]), xytext=(a[0, 0], a[0, 1]),
                arrowprops=dict(arrowstyle="<->", lw=0.9, color=color), zorder=19)
    ax.text((a[0, 0] + a[1, 0]) / 2 + off[0], (a[0, 1] + a[1, 1]) / 2 + off[1], s, fontproperties=FP,
            fontsize=fs, ha="center", va="center", color=color,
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


# ------------------------------------------------------------------ 单姿态
def load_plan(path):
    return json.load(open(path, encoding="utf-8"))


def arm_tcp(P, side):
    T = kin.fk_arm_se3("left_arm" if side == "left" else "right_arm",
                       np.radians(P["goal"][side + "_arm_deg"]), waist_q_rad=math.radians(P["state"]["waist_deg"]),
                       use_tcp=True)
    return T


def palm_frame(P, side):
    T = arm_tcp(P, side)
    n = T[:3, 1].copy() if side == "right" else -T[:3, 1].copy()
    n = normalize(n)
    f = normalize(T[:3, 0])
    x = normalize(f - n * float(f @ n))
    y = np.cross(n, x)
    R = np.c_[x, y, n]
    return T, n, R


def souvenir_T(P, s):
    """纪念品局部坐标系（底面中心，+Z 朝上/掌法线）。"""
    host = s.get("host", "right_palm")
    if host == "both_palms":
        TR = arm_tcp(P, "right")
        TL = arm_tcp(P, "left")
        p = 0.5 * ((TR[:3, 3] + TL[:3, 3]) * 1000.0)
        p[2] = 0.5 * (TR[2, 3] + TL[2, 3]) * 1000.0 - 7.6 + 1.0
        T = np.eye(4)
        T[:3, 3] = p / 1000.0
        return T
    side = "left" if "left" in host else "right"
    T_tcp = arm_tcp(P, side)
    if host.endswith("_palm"):
        _, n, R = palm_frame(P, side)
        # 掌面在 TCP 系 y=∓7.6 mm；掌心中心在 TCP 前 -44 mm
        off = np.array([-44.0, (-7.6 if side == "right" else 7.6), -2.0])
        p = (T_tcp @ np.array([off[0] / 1000.0, off[1] / 1000.0, off[2] / 1000.0, 1.0]))[:3] * 1000.0
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p / 1000.0
    else:
        # 前臂：取肘-腕中点上方 45 mm（近似前臂半径），局部 +Z 朝上
        fr = []
        T = make_se3([0, 0, 0.1833], rot_z(math.radians(P["state"]["waist_deg"])))
        for i, (xyz, axis, _lo, _hi) in enumerate(
                kin._chain("left_arm" if side == "left" else "right_arm")):
            T = T @ make_se3(xyz, rot_axis(axis, math.radians(P["goal"][side + "_arm_deg"][i])))
            fr.append(T.copy())
        elbow, wrist = fr[3][:3, 3] * 1000.0, fr[6][:3, 3] * 1000.0
        mid = 0.55 * elbow + 0.45 * wrist
        p = mid + np.array([0, 0, 45.0])
        T = np.eye(4)
        T[:3, 3] = p / 1000.0
    return T


def souvenir_anchor(P, s):
    return souvenir_T(P, s)[:3, 3] * 1000.0


def souvenir_items(P, side=None):
    items = []
    for k, s in enumerate(P.get("souvenirs") or []):
        host = s.get("host", "right_palm")
        s_side = "both" if host == "both_palms" else ("left" if "left" in host else "right")
        if side is not None and s_side not in (side, "both"):
            continue
        kind = s.get("model", "orb")
        scale = float(s.get("scale", 1.0))
        T = souvenir_T(P, s)
        for _nm, (V, F), col in model_parts(kind, scale):
            items.append({"V": tf(T, V * scale), "F": F, "color": to_rgb(col), "alpha": 0.96,
                          "cull": True, "link": "souvenir%d" % k})
    return items


def render_plan(P, out_path, dpi=150):
    name = P["pose"]
    pose_meta = P.get("render") or {}
    qR = [float(v) for v in P["goal"]["right_arm_deg"]]
    qL = [float(v) for v in P["goal"]["left_arm_deg"]]
    head = [float(v) for v in P["goal"]["head_deg"]]
    waist = float(P["state"]["waist_deg"])
    q6R = P["goal"].get("right_hand6_deg") or P["state"].get("hand6_deg") or [176.7] * 4 + [53.6, 165.0]
    q6L = P["goal"].get("left_hand6_deg") or [176.7] * 4 + [53.6, 165.0]
    q6R = [float(v) for v in q6R]
    q6L = [float(v) for v in q6L]

    LINKS = fk(joint_map(qR, qL, q6R, q6L, waist, head))
    TB = inv(LINKS["plevis_pitch_link"])
    STATIC = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, set(VIS) - RIGHT_LINKS - LEFT_LINKS)
    ARM_R = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, RIGHT_LINKS)
    ARM_L = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, LEFT_LINKS)
    SOU = souvenir_items(P)
    SCENE = table_items()
    ITEMS = STATIC + SCENE + ARM_L + ARM_R + SOU
    _left_active = not ((P.get("meta") or {}).get("left") or {}).get("keep", True)
    HANDS = (ARM_L + ARM_R + SOU) if _left_active else (ARM_R + SOU)

    # TCP / 掌法线 / 肘
    def tcp_info(side):
        T = arm_tcp(P, side)
        p = T[:3, 3] * 1000.0
        pn = T[:3, 1] if side == "right" else -T[:3, 1]
        dev = math.degrees(math.acos(min(1.0, abs(float(pn[2])))))
        return p, dev, T

    pR, devR, TR = tcp_info("right")
    pL, devL, TL = tcp_info("left")
    # 左臂 q 的肘角（q[3]）
    elbowR, elbowL = qR[3], qL[3]

    # 自检：URDF FK vs 运动学
    for side in ("right", "left"):
        lk = "right_wrist_yaw_link" if side == "right" else "left_wrist_yaw_link"
        T_w = kin.fk_arm_se3("right_arm" if side == "right" else "left_arm",
                            np.radians(P["goal"][side + "_arm_deg"]),
                            waist_q_rad=math.radians(waist), use_tcp=False)
        wrist = T_w[:3, 3] * 1000.0
        _err = float(np.linalg.norm((TB @ LINKS[lk])[:3, 3] * 1000.0 - wrist)) if lk in LINKS else 0.0
        if _err > 2.0:
            print("[WARN] %s URDF 腕轴 FK 与运动学差 %.1f mm" % (side, _err))

    # 头/腰/手型描述
    hand_desc_R = "四指 %.0f/%.0f/%.0f/%.0f°，拇指 弯%.0f°/转%.0f°" % (q6R[0], q6R[1], q6R[2], q6R[3], q6R[4], q6R[5])
    hand_desc_L = "四指 %.0f/%.0f/%.0f/%.0f°，拇指 弯%.0f°/转%.0f°" % (q6L[0], q6L[1], q6L[2], q6L[3], q6L[4], q6L[5])
    palm_mode = pose_meta.get("palm", "up")
    meta = P.get("meta") or {}
    left_active = not (meta.get("left") or {}).get("keep", True)
    right_active = not (meta.get("right") or {}).get("keep", True)
    sou_list = P.get("souvenirs") or []
    parts = ["右 TCP=(%.0f, %.0f, %.0f)  离桌 %+.0f" % (pR[0], pR[1], pR[2], pR[2] - TABLE_Z)]
    if palm_mode == "forward":
        parts.append("右手掌朝前（挥手）")
    else:
        parts.append("右掌法线偏竖直 %.1f°" % devR)
    if left_active:
        parts.append("左 TCP=(%.0f, %.0f, %.0f)  离桌 %+.0f" % (pL[0], pL[1], pL[2], pL[2] - TABLE_Z))
        parts.append("左掌法线偏竖直 %.1f°" % devL)
    palm_txt = "；".join(parts)

    fig = plt.figure(figsize=(19.5, 13.6))
    gs = GridSpec(2, 3, figure=fig, left=0.012, right=0.988, top=0.840, bottom=0.072, wspace=0.03, hspace=0.03)
    fig.suptitle("%s · %s" % (P["title"], P["headline"]), fontproperties=FPB, fontsize=21, x=0.012, ha="left", y=0.982)
    info1 = palm_txt
    info2 = ("右臂关节(°) 肩俯/肩滚/肩偏/肘/前臂滚/腕俯/腕偏 = " + " ".join("%.1f" % v for v in qR) +
             "   肘 %.0f°" % elbowR)
    if left_active:
        info3 = ("左臂关节(°) = " + " ".join("%.1f" % v for v in qL) + "   肘 %.0f°" % elbowL +
                 "   头 [%.0f, %.0f]°  腰 %.1f°" % (head[0], head[1], waist))
        info4 = "手型：右 %s；左 %s" % (hand_desc_R, hand_desc_L)
    else:
        info3 = ("左臂保持起始（未动） = " + " ".join("%.1f" % v for v in qL) +
                 "   头 [%.0f, %.0f]°  腰 %.1f°" % (head[0], head[1], waist))
        info4 = "手型：右 %s（左手指令不动）" % hand_desc_R
    for y, s, sz, col in ((0.936, info1, 13, "#111827"), (0.916, info2, 12.5, "#111827"),
                          (0.896, info3, 12.5, "#111827"), (0.876, info4, 11.5, "#374151")):
        fig.text(0.012, y, s, fontproperties=FP, fontsize=sz, color=col)
    NOTE1 = ("单位 mm，基座系 = 骨盆俯仰轴原点。机身/双臂/头 = URDF 网格（大件取凸包），手 = Linker O6"
             "（指/拇指按 DDS 手形摆位）；下肢按%s摆放，仅作参照。" % LIFT_SRC)
    NOTE2 = "右臂=绿色，左臂=灰蓝，机身=灰，纪念品=金色/红色（示意道具），TCP=红点。桌面按水平面 z=%.0f 画，前沿 x=%.0f。" % (TABLE_Z, EDGE_X)
    fig.text(0.012, 0.052, NOTE1, fontproperties=FP, fontsize=10.5, color="#374151")
    fig.text(0.012, 0.034, NOTE2, fontproperties=FP, fontsize=10.5, color="#374151")
    fig.text(0.012, 0.016, "注：掌心 TCP 在腕轴前 170 mm、掌面上方 35 mm；纪念品只是示意尺度，实物应很轻。",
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
    dot(ax, V_SIDE, pR, "#dc2626")
    dim(ax, V_SIDE, [pR[0], pR[1], TABLE_Z], [pR[0], pR[1], pR[2]],
        "右离桌 %+.0f" % (pR[2] - TABLE_Z), (58, 0) if pR[0] >= EDGE_X else (-62, 0), 9.5)
    txt(ax, V_SIDE, pR - np.array([0, 0, 40]), "右掌心 TCP", (10, -40), 10, "#b91c1c")
    if left_active:
        txt(ax, V_SIDE, pL, "左掌心 TCP", (10, 30), 9.5, "#475569")

    # ② 俯视
    ax = fig.add_subplot(gs[0, 1])
    set_full(ax, V_TOP, "top")
    draw(ax, V_TOP, ITEMS)
    panel_title(ax, "② 俯视（X–Y）")
    ax.plot([EDGE_X, EDGE_X], [-700, 870], color="#8a6a43", lw=1.2, ls="--", alpha=0.8, zorder=15)
    txt(ax, V_TOP, [EDGE_X, 830, 0], "桌前沿 x=%.0f" % EDGE_X, (-8, 0), 9.5, "#8a6a43", ha="right")
    dot(ax, V_TOP, [0, 0, 0], "#10b981", 40)
    dot(ax, V_TOP, pR, "#dc2626")
    txt(ax, V_TOP, pR, "右 TCP", (-18, -38), 10, "#b91c1c", ha="right")
    if left_active:
        dot(ax, V_TOP, pL, "#dc2626")
        txt(ax, V_TOP, pL, "左 TCP", (18, 34), 10, "#b91c1c")
    for s_ in sou_list:
        a = souvenir_anchor(P, s_)
        txt(ax, V_TOP, a + np.array([0, 0, 20]), "纪念品", (24, 34), 10, "#a16207")

    # ③ 斜视
    ax = fig.add_subplot(gs[0, 2])
    set_full(ax, V_ISO, "iso", ITEMS)
    draw(ax, V_ISO, ITEMS)
    panel_title(ax, "③ 斜视（右前上方）")
    floor_wire(ax, V_ISO)
    dot(ax, V_ISO, pR, "#dc2626")
    txt(ax, V_ISO, pR, "右手（挥手）" if palm_mode == "forward" else "右 TCP（掌心）", (30, -62), 10, "#b91c1c")
    if left_active and pose_meta.get("focus") != "right":
        dot(ax, V_ISO, pL, "#dc2626")
        txt(ax, V_ISO, pL, "左 TCP（掌心）", (-120, 55), 9.5, "#475569")
    if sou_list and pose_meta.get("focus") != "both":
        a = souvenir_anchor(P, sou_list[0])
        txt(ax, V_ISO, a + np.array([0, 0, 20]), "纪念品", (52, 84), 10, "#a16207")

    # ④⑤⑥ 近景
    closeups = pose_meta.get("closeups") or ["right"]
    if closeups and isinstance(closeups[0], dict):
        specs = closeups[:3]
        for col, sp in enumerate(specs):
            focus = sp.get("focus", "right")
            vw = {"top": V_TOP, "side": V_SIDE, "front": V_FRONT, "iso": V_ISO}.get(sp.get("view", "top"), V_TOP)
            if focus == "both":
                ctr = 0.5 * (pR + pL) + np.array([0.0, 0.0, 30.0])
                half = float(sp.get("half", 420.0))
                hands = HANDS
            else:
                p = pR if focus == "right" else pL
                ctr = p + np.array([(-20.0 if palm_mode == "forward" else -40.0), 0.0, 18.0])
                half = 225.0
                hands = (ARM_R + souvenir_items(P, "right")) if focus == "right" else (ARM_L + souvenir_items(P, "left"))
            ax = fig.add_subplot(gs[1, col])
            set_zoom(ax, vw, ctr, half)
            draw(ax, vw, hands)
            panel_title(ax, sp.get("title", "近景"))
            if focus in ("right", "both"):
                dot(ax, vw, pR, "#dc2626")
                txt(ax, vw, pR, "右 TCP", (-16, -38), 9.5, "#b91c1c", ha="right")
                for s_ in sou_list:
                    if "left" not in s_.get("host", "right_palm"):
                        a = souvenir_anchor(P, s_)
                        txt(ax, vw, a + np.array([0, 0, 20]), "纪念品", (12, 34), 9.5, "#a16207")
            if focus in ("left", "both"):
                dot(ax, vw, pL, "#dc2626")
                txt(ax, vw, pL, "左 TCP", (16, 34), 9.5, "#b91c1c")
                for s_ in sou_list:
                    if "left" in s_.get("host", "right_palm"):
                        a = souvenir_anchor(P, s_)
                        txt(ax, vw, a + np.array([0, 0, 20]), "纪念品", (12, 34), 9.5, "#a16207")
    else:
        if palm_mode == "forward":
            views3 = [V_FRONT, V_SIDE, V_ISO]
            titles3 = ["④ 手部正前方近景（Y–Z）", "⑤ 手部右侧视近景（X–Z）", "⑥ 手部斜前近景"]
        else:
            views3 = [V_TOP, V_SIDE, V_ISO]
            titles3 = ["④ 手部俯视近景（X–Y）", "⑤ 手部右侧视近景（X–Z）", "⑥ 手部斜前近景"]
        if "both" in closeups:
            ctr = 0.5 * (pR + pL) + np.array([0.0, 0.0, 30.0])
            half = 420.0
            focus_names = [(t.replace("手部", "双手"), v) for t, v in zip(titles3, views3)]
        else:
            focus = pR if "right" in closeups else pL
            ctr = focus + np.array([(-20.0 if palm_mode == "forward" else -40.0), 0.0, 18.0])
            half = 225.0
            focus_names = list(zip(titles3, views3))
        for col, (ttl, vw) in enumerate(focus_names):
            ax = fig.add_subplot(gs[1, col])
            set_zoom(ax, vw, ctr, half)
            draw(ax, vw, HANDS)
            panel_title(ax, ttl)
            dot(ax, vw, pR, "#dc2626")
            if "both" in closeups:
                dot(ax, vw, pL, "#dc2626")
            if col == 0:
                if "both" in closeups:
                    txt(ax, vw, pR, "右 TCP", (-16, -38), 9.5, "#b91c1c", ha="right")
                    txt(ax, vw, pL, "左 TCP", (16, 34), 9.5, "#b91c1c")
                    for s_ in sou_list:
                        a = souvenir_anchor(P, s_)
                        txt(ax, vw, a + np.array([0, 0, 20]), "纪念品", (14, 30), 9.5, "#a16207")
                else:
                    p = pR if "right" in closeups else pL
                    txt(ax, vw, p, "TCP", (-16, -38), 10, "#b91c1c", ha="right")
                    for s_ in sou_list:
                        a = souvenir_anchor(P, s_)
                        txt(ax, vw, a + np.array([0, 0, 20]), "纪念品", (14, 34), 9.5, "#a16207")
            if col == 1 and "both" not in closeups:
                p = pR if "right" in closeups else pL
                txt(ax, vw, p, "掌心 TCP", (10, 40), 10, "#b91c1c")
            if col == 2 and "both" not in closeups:
                p = pR if "right" in closeups else pL
                txt(ax, vw, p, "掌心 TCP", (10, 38), 10, "#b91c1c")

    fig.savefig(out_path, dpi=dpi, facecolor="white")
    plt.close(fig)
    print("图：", out_path)


def pick_plans(plan_dir):
    files = glob.glob(os.path.join(plan_dir, "pose_plan_*.json"))
    latest = {}
    for f in files:
        base = os.path.basename(f)
        m = re.match(r"pose_plan_(\w+)_(\d{8}_\d{6})\.json", base)
        if not m:
            continue
        pose, ts = m.group(1), m.group(2)
        if pose not in latest or ts > latest[pose][0]:
            latest[pose] = (ts, f)
    order = ["star", "present", "cradle", "hero", "tray", "torch", "dual", "wave"]
    return [latest[k][1] for k in order if k in latest]


def overview(plans, out_path, dpi=150):
    n = len(plans)
    cols = 2
    rows = int(math.ceil(n / 2.0))
    fig = plt.figure(figsize=(13.0, 6.0 * rows))
    gs = GridSpec(rows, cols, figure=fig, left=0.01, right=0.99, top=0.94, bottom=0.03, wspace=0.02, hspace=0.04)
    ids = " / ".join(P["title"].split()[0] for P in plans)
    fig.suptitle("拍照姿态总览（%s）" % ids, fontproperties=FPB, fontsize=22, x=0.012, ha="left", y=0.985)
    for i, P in enumerate(plans):
        qR = [float(v) for v in P["goal"]["right_arm_deg"]]
        qL = [float(v) for v in P["goal"]["left_arm_deg"]]
        head = [float(v) for v in P["goal"]["head_deg"]]
        waist = float(P["state"]["waist_deg"])
        q6R = P["goal"].get("right_hand6_deg") or P["state"].get("hand6_deg") or [176.7] * 4 + [53.6, 165.0]
        q6L = P["goal"].get("left_hand6_deg") or [176.7] * 4 + [53.6, 165.0]
        LINKS = fk(joint_map(qR, qL, [float(v) for v in q6R], [float(v) for v in q6L], waist, head))
        TB = inv(LINKS["plevis_pitch_link"])
        STATIC = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, set(VIS) - RIGHT_LINKS - LEFT_LINKS)
        ARM_R = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, RIGHT_LINKS)
        ARM_L = mesh_items({lk: TB @ T for lk, T in LINKS.items()}, LEFT_LINKS)
        SOU = souvenir_items(P)
        dyn = P["title"].startswith(("D", "H"))
        ITEMS = STATIC + ARM_L + ARM_R + SOU + ([] if dyn else table_items())
        ax = fig.add_subplot(gs[i // 2, i % 2])
        vw = V_HERO if dyn else V_ISO
        set_full(ax, vw, "iso", ITEMS)
        draw(ax, vw, ITEMS)
        panel_title(ax, "%s  %s" % (P["title"], P["headline"]))
        if not dyn:
            floor_wire(ax, vw)
    fig.savefig(out_path, dpi=dpi, facecolor="white")
    plt.close(fig)
    print("总览：", out_path)


def main():
    if args.plans:
        plan_files = args.plans
    else:
        plan_files = pick_plans(args.plan_dir)
    if not plan_files:
        print("[BLOCK] 没找到 pose_plan_*.json；先跑 pose_show.py 干跑/仿真生成计划")
        return 2
    plans = [load_plan(f) for f in plan_files]
    for P, f in zip(plans, plan_files):
        print("渲染 %-6s ← %s" % (P["pose"], f))
        render_plan(P, os.path.join(args.out, "%s.png" % P["pose"]), dpi=args.dpi)
    if args.overview:
        overview(plans, os.path.join(args.out, "overview.png"), dpi=args.dpi)
    return 0


if __name__ == "__main__":
    sys.exit(main())
