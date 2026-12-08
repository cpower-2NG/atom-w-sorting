# -*- coding: utf-8 -*-
"""非圆柱瓶型：旋转体（半径随离桌面高度分段线性）+ 可选椭圆截面。供 pose_sim 使用。"""
from __future__ import annotations

import math

import numpy as np


class Bottle:
    """knots: [(离桌面高度 mm, 半径 mm), ...]，高度递增；最后一点的高度即瓶高。
    ell: 椭圆度（沿 ell_phi_deg 方向半径 ×ell，垂直方向 ÷ell，截面积近似不变）。"""

    def __init__(self, knots, ell=1.0, ell_phi_deg=0.0):
        self.h = np.array([float(k[0]) for k in knots], float)
        self.r = np.array([float(k[1]) for k in knots], float)
        self.height = float(self.h[-1])
        self.ell = float(ell)
        self.phi = math.radians(float(ell_phi_deg))
        self.name = "bottle(h=%.0f,rmax=%.1f,ell=%.2f@%.0f)" % (self.height, self.r.max(), self.ell, ell_phi_deg)

    def radius(self, z_h, ztab):
        """H 系 z（向下）处的基础半径；桌面上方 hh=ztab-z_h 不在 [0,height] 内为 0。"""
        hh = np.asarray(ztab, float) - np.asarray(z_h, float)
        return np.interp(hh, self.h, self.r, left=0.0, right=0.0)

    def sdf(self, P, pos, ztab):
        """手点 P (n,3) H 系，瓶心 pos (2,)。返回 (近似穿透深度 >0, 外法线 (n,2))。
        只对瓶子包围盒内的点计算（盒外的点深度必为 0），其余保持 0。"""
        n = len(P)
        depth = np.full(n, -1e3)      # 盒外的点：深度取大负数（既不算穿透，也不算贴面接触）
        nrm = np.zeros((n, 2))
        dx = P[:, 0] - pos[0]
        dy = P[:, 1] - pos[1]
        hh = np.asarray(ztab, float) - P[:, 2]
        ext = self.r.max() * max(self.ell, 1.0 / self.ell) + 2.0
        m = (hh >= -1.0) & (hh <= self.height + 1.0) & (np.abs(dx) < ext) & (np.abs(dy) < ext)
        if not m.any():
            return depth, nrm
        Q = P[m]
        dx, dy = dx[m], dy[m]
        r0 = self.radius(Q[:, 2], ztab)
        c, s = math.cos(self.phi), math.sin(self.phi)
        ex, ey = c * dx + s * dy, -s * dx + c * dy
        ax, ay = np.maximum(r0 * self.ell, 1e-6), np.maximum(r0 / self.ell, 1e-6)
        qx, qy = ex / ax, ey / ay
        q = np.maximum(np.hypot(qx, qy), 1e-6)
        depth[m] = np.where(r0 > 0, (1.0 - q) * r0, 0.0)
        gx, gy = qx / q / ax, qy / q / ay
        gl = np.maximum(np.hypot(gx, gy), 1e-9)
        gx, gy = gx / gl, gy / gl
        nrm[m, 0] = c * gx - s * gy
        nrm[m, 1] = s * gx + c * gy
        return depth, nrm


# 实测橙汁瓶（2026-12-03 深度+RGB，Ø 已按切点深度修正 ±2 mm）
REAL_KNOTS = [(0, 15.0), (5, 18.0), (10, 19.5), (17, 25.5), (24, 26.0), (33, 26.5), (47, 27.0), (61, 29.0),
              (75, 31.0), (88, 32.0), (100, 32.5), (113, 31.5), (118, 30.0), (126, 28.6), (141, 24.5), (147, 24.0),
              (156, 21.0), (160, 17.0), (162, 14.5), (166, 14.5)]

REAL = Bottle(REAL_KNOTS)
REAL_ELL0 = Bottle(REAL_KNOTS, ell=1.06, ell_phi_deg=0.0)     # 长轴沿 H-x（掌法线方向）
REAL_ELL90 = Bottle(REAL_KNOTS, ell=1.06, ell_phi_deg=90.0)   # 长轴沿 H-y（手指方向）
REAL_FAT = Bottle([(h, r * 1.07) for h, r in REAL_KNOTS])     # 若真瓶是 Ø70 而不是 Ø65
CYL_166 = Bottle([(0, 32.5), (166, 32.5)])                     # 同高度等径圆柱（分离"高度"与"轮廓"两个因素）
CYL_115 = Bottle([(0, 32.5), (115, 32.5)])
