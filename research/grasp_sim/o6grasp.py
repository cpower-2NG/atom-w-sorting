# -*- coding: utf-8 -*-
"""Linker Hand O6 (右手) 离线几何模型：官方 URDF 关节链 + 官方 STL 网格 + 粗略瓶体。

坐标系
  H  = R_hand_base_link（手根）。X_h = 腕 -Y，Y_h = 腕 -X，Z_h = 腕 -Z（来自 R_base_link_joint）。
       手指沿 -Y_h 伸出，掌面朝 -X_h，四指沿 Z_h 排开（食指 Z_h=-32 … 小指 +25）。
  W  = right_wrist_yaw_link（工具系）。右臂 rpy=(0,0,0) 时 W 与基座系同向：手指 +X，掌心 +Y。
  本模块内部全部用 H 系、毫米。

只用 numpy。网格文件是外部数据，只读入为点云，不执行其中任何内容。
"""
from __future__ import annotations

import math
import re
import struct
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as _np

FINGERS = ("pinky", "ring", "middle", "index")  # DDS ch0..ch3


def rpy_to_R(r: float, p: float, y: float) -> "_np.ndarray":
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = _np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = _np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = _np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle_R(axis: Sequence[float], ang: float) -> "_np.ndarray":
    a = _np.asarray(axis, float)
    n = _np.linalg.norm(a)
    if n < 1e-12 or abs(ang) < 1e-15:
        return _np.eye(3)
    a = a / n
    K = _np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return _np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)


def se3(xyz: Sequence[float], R: "_np.ndarray") -> "_np.ndarray":
    T = _np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = _np.asarray(xyz, float)
    return T


def load_stl_triangles(path: str) -> "_np.ndarray":
    """二进制 STL -> (n,3,3) 顶点（原始单位）。"""
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        raw = f.read(n * 50)
    if len(raw) != n * 50:
        raise ValueError("STL 截断或不是二进制格式: %s" % path)
    data = _np.frombuffer(raw, dtype=_np.uint8).reshape(n, 50)
    tri = data[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(_np.float64)
    return tri


def voxel_points(tri: "_np.ndarray", voxel_mm: float = 2.5) -> "_np.ndarray":
    """三角面顶点 + 面心 + 边中点，按体素抽稀成表面点云（mm）。STL 若是米则自动乘 1000。"""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    pts = _np.concatenate([a, b, c, (a + b) / 2, (b + c) / 2, (c + a) / 2, (a + b + c) / 3], axis=0)
    ext = float(_np.ptp(pts, axis=0).max())
    if ext < 5.0:  # 米
        pts = pts * 1000.0
    key = _np.floor(pts / voxel_mm).astype(_np.int64)
    _, idx = _np.unique(key, axis=0, return_index=True)
    return pts[idx]


class O6Hand:
    """右手几何：各 link 在 H 系下的表面点云，随关节角变化。"""

    ACTIVE = ("R_thumb_proximal_yaw_joint", "R_thumb_proximal_pitch_joint",
              "R_index_proximal_joint", "R_middle_proximal_joint", "R_ring_proximal_joint", "R_pinky_proximal_joint")

    def __init__(self, urdf_path: str, mesh_dir: str, voxel_mm: float = 2.5) -> None:
        s = open(urdf_path, encoding="utf-8").read()
        self.joints: List[dict] = []
        for m in re.finditer(r'<joint name="([^"]+)" type="([^"]+)">(.*?)</joint>', s, re.S):
            name, typ, body = m.group(1), m.group(2), m.group(3)
            if not name.startswith("R_"):
                continue
            if not any(k in name for k in ("thumb", "index", "middle", "ring", "pinky")):
                continue
            o = re.search(r'<origin[^>]*xyz="([^"]+)"[^>]*rpy="([^"]+)"', body)
            par = re.search(r'<parent link="([^"]+)"', body).group(1)
            ch = re.search(r'<child link="([^"]+)"', body).group(1)
            ax = re.search(r'<axis xyz="([^"]+)"', body)
            mim = re.search(r'<mimic joint="([^"]+)" multiplier="([^"]+)"', body)
            self.joints.append({
                "name": name, "parent": par, "child": ch,
                "xyz": [float(v) for v in o.group(1).split()],
                "rpy": [float(v) for v in o.group(2).split()],
                "axis": [float(v) for v in ax.group(1).split()] if ax else [0.0, 0.0, 1.0],
                "mimic": (mim.group(1), float(mim.group(2))) if mim else None,
            })
        # link -> mesh
        self.link_mesh: Dict[str, str] = {}
        for m in re.finditer(r'<link name="(R_[^"]+)">(.*?)</link>', s, re.S):
            mm = re.search(r'<mesh filename="meshes/([^"]+)"', m.group(2))
            if mm:
                self.link_mesh[m.group(1)] = mm.group(1)
        self.root = "R_hand_base_link"
        self.cloud: Dict[str, _np.ndarray] = {}
        for link, fn in sorted(self.link_mesh.items()):
            tri = load_stl_triangles("%s/%s" % (mesh_dir, fn))
            self.cloud[link] = voxel_points(tri, voxel_mm)
        # 关节顺序：按依赖拓扑
        order, placed = [], {self.root}
        pending = list(self.joints)
        while pending:
            for j in list(pending):
                if j["parent"] in placed:
                    order.append(j)
                    placed.add(j["child"])
                    pending.remove(j)
        self.order = order
        self.T_const = {j["name"]: se3([v * 1000.0 for v in j["xyz"]], rpy_to_R(*j["rpy"])) for j in order}  # URDF 是米，这里统一毫米

    # ------------------------------------------------------------------
    def fk(self, q_rad: Dict[str, float]) -> Dict[str, "_np.ndarray"]:
        """返回每个 link 在 H 系下的 4x4。q_rad 给主动关节弧度；mimic 关节自动耦合。"""
        q = dict(q_rad)
        for j in self.order:  # order 里 mimic 在被耦合关节之后
            if j["mimic"] is not None:
                src, k = j["mimic"]
                q[j["name"]] = k * q.get(src, 0.0)
        T = {self.root: _np.eye(4)}
        for j in self.order:
            Rq = self.T_const[j["name"]][:3, :3] @ axis_angle_R(j["axis"], q.get(j["name"], 0.0))
            T[j["child"]] = T[j["parent"]] @ se3(self.T_const[j["name"]][:3, 3], Rq)
        return T

    def points(self, q_rad: Dict[str, float]) -> Dict[str, "_np.ndarray"]:
        T = self.fk(q_rad)
        out = {}
        for link, P in self.cloud.items():
            M = T[link]
            out[link] = (M[:3, :3] @ P.T).T + M[:3, 3]
        return out

    def origins(self, q_rad: Dict[str, float]) -> Dict[str, "_np.ndarray"]:
        T = self.fk(q_rad)
        return {k: v[:3, 3].copy() for k, v in T.items()}


# ---------------------------------------------------------------- DDS 角 -> URDF 弧度
class AngleMap:
    """DDS 通道(deg) -> URDF 关节弧度。两个尺度是假设，见模块末尾说明。

    finger: proximal = kf * (Q_OPEN_F - q)，intermediate = proximal * 1（URDF mimic）
    thumb:  yaw(旋转) = kr * (165 - q5)   pitch(弯曲) = kb * q4，intermediate=1.6*pitch，distal=2.4*pitch
    """

    def __init__(self, kf: float = 0.60, kb: float = 0.641, kr: float = 1.0, q_open_f: float = 176.7) -> None:
        self.kf, self.kb, self.kr, self.q_open_f = kf, kb, kr, q_open_f

    def finger_rad(self, q_deg: float) -> float:
        return float(_np.clip(math.radians(self.kf * (self.q_open_f - q_deg)), 0.0, 1.7))

    def thumb_yaw_rad(self, q5_deg: float) -> float:
        return float(_np.clip(math.radians(self.kr * (165.0 - q5_deg)), -0.1, 1.3))

    def thumb_pitch_rad(self, q4_deg: float) -> float:
        return float(_np.clip(math.radians(self.kb * q4_deg), -0.1, 0.6))

    def q_rad(self, q6_deg: Sequence[float], finger_idx: Optional[Sequence[int]] = None) -> Dict[str, float]:
        """q6 = [小指, 无名, 中, 食, 拇指弯曲, 拇指旋转] (deg)。finger_idx 可只给部分手指下标。"""
        idx = list(range(4)) if finger_idx is None else list(finger_idx)
        out = {"R_thumb_proximal_yaw_joint": self.thumb_yaw_rad(q6_deg[5]),
               "R_thumb_proximal_pitch_joint": self.thumb_pitch_rad(q6_deg[4])}
        for i in idx:
            out["R_%s_proximal_joint" % FINGERS[i]] = self.finger_rad(q6_deg[i])
        return out


# ---------------------------------------------------------------- 瓶体 SDF
def sdf_cylinder(P: "_np.ndarray", cx: float, cy: float, R: float, z0: float, z1: float) -> "_np.ndarray":
    """点云 P (...,3) 到竖直圆柱（轴 (cx,cy)，半径 R，z∈[z0,z1]）的有符号距离，<0 为穿透。"""
    rho = _np.hypot(P[..., 0] - cx, P[..., 1] - cy) - R
    dz_out = _np.maximum(_np.maximum(z0 - P[..., 2], P[..., 2] - z1), 0.0)
    outside = _np.hypot(_np.maximum(rho, 0.0), dz_out)
    inside = _np.minimum(_np.maximum(rho, 0.0), 0.0) + _np.minimum(_np.maximum(z0 - P[..., 2], P[..., 2] - z1), 0.0)
    # inside<0 时取两者中较不负的（真实穿透深度）；否则 outside
    return _np.where((rho < 0) & (dz_out == 0), _np.maximum(rho, _np.minimum(z0 - P[..., 2], P[..., 2] - z1)), outside)


def sdf_cylinder_batch(P: "_np.ndarray", cxy: "_np.ndarray", R: float,
                       z0: "_np.ndarray", z1: "_np.ndarray") -> "_np.ndarray":
    """批量：P (n,3) 一份点云，对 K 个瓶位姿求 SDF -> (n,K)。cxy (K,2)，z0/z1 (K,)。"""
    dx = P[:, None, 0] - cxy[None, :, 0]
    dy = P[:, None, 1] - cxy[None, :, 1]
    rho = _np.hypot(dx, dy) - R
    pz = P[:, None, 2]
    dz_out = _np.maximum(_np.maximum(z0[None, :] - pz, pz - z1[None, :]), 0.0)
    d_in_z = _np.minimum(z0[None, :] - pz, pz - z1[None, :])
    inside = (rho < 0) & (dz_out == 0)
    sd_in = _np.maximum(rho, d_in_z)
    sd_out = _np.hypot(_np.maximum(rho, 0.0), dz_out)
    return _np.where(inside, sd_in, sd_out)
