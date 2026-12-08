# -*- coding: utf-8 -*-
"""实时深度 -> 防碰撞体积（在线自校正高程图）

核心思路
    外参的绝对旋转有 5~8° 俯仰偏差，但**桌面本身是水平面**。
    所以不用信任外参的旋转，改用「拟合出的桌面」来定义局部坐标系：
        z_plane = 0  在桌面上
        z 轴      桌面法向
    这样俯仰偏差被自动吸收，高程图天然水平。
    左右方向本来就只有 0.4~0.7°，验证了这条路的可行性。

输出
    - 桌面平面（基座系下的法向与高度）
    - 20mm 分辨率高程图：每格的高度 = 距桌面高度
    - 障碍物占据格（高于阈值）
    - 可直接给规划器用的「禁止 TCP 进入」的格子集合

纯离线计算，不碰相机、不碰机器人。
"""
from __future__ import annotations
import sys
import numpy as np
import cv2
import yaml

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics

K_D455 = dict(fx=645.3289184570312, fy=644.9115600585938,
              cx=642.9515380859375, cy=357.75018310546875)


class CollisionVolume:
    """由深度图生成的高程防撞体。"""

    def __init__(self, cell_mm=20.0, x_range=(-250, 900), y_range=(-700, 700)):
        """网格范围要覆盖整个操作区。

        注意：这是**桌面局部系**，原点在桌面平面上、X 轴对齐基座 X，
        但原点可能因为网格拟合偏移而落在机器人身后，
        所以 x 下限取负值，避免投放点落在图外被误判（实测曾因此失败）。
        """
        self.cell = float(cell_mm)
        self.x0, self.x1 = x_range
        self.y0, self.y1 = y_range
        self.nx = int((self.x1 - self.x0) / self.cell)
        self.ny = int((self.y1 - self.y0) / self.cell)
        self.hmap = None          # (ny,nx) 距桌面高度 mm，nan=无数据
        self.plane_height_mm = None
        self.plane_normal = None
        self.table_z_base_mm = None

    # ------------------------------------------------------------------
    def build(self, depth_m, intr, T_base_cam, ransac_iters=200, thresh_m=0.012):
        """主入口。T_base_cam: 4x4，相机光学系 -> 基座系。"""
        H, W = depth_m.shape
        # ---- 1. 下采样取点云 ----
        step = 4
        dd = depth_m[::step, ::step]
        vv, uu = np.mgrid[0:H:step, 0:W:step]
        m = (dd > 0.25) & (dd < 1.60)
        z = dd[m].astype(np.float64)
        u = uu[m].astype(np.float64)
        v = vv[m].astype(np.float64)
        if len(z) < 500:
            raise RuntimeError("有效深度点太少: %d" % len(z))
        X = (u - intr.cx) * z / intr.fx
        Y = (v - intr.cy) * z / intr.fy
        Pc = np.stack([X, Y, z], axis=1)                    # (N,3) m
        Pb = (T_base_cam[:3, :3] @ Pc.T).T + T_base_cam[:3, 3]
        Pb *= 1000.0                                        # mm

        # ---- 2. RANSAC 找桌面（最大的那张平面）----
        rng = np.random.default_rng(42)
        best = None
        for _ in range(ransac_iters):
            idx = rng.choice(len(Pb), 3, replace=False)
            p0, p1, p2 = Pb[idx]
            n = np.cross(p1 - p0, p2 - p0)
            nn = np.linalg.norm(n)
            if nn < 1e-9:
                continue
            n /= nn
            if n[2] < 0:
                n = -n
            d = -n @ p0
            cnt = int((np.abs(Pb @ n + d) < (thresh_m * 1000.0)).sum())
            if best is None or cnt > best[0]:
                best = (cnt, n, d)
        if best is None:
            raise RuntimeError("桌面拟合失败")
        cnt, n, d = best
        inlier = np.abs(Pb @ n + d) < (thresh_m * 1000.0)

        # ---- 3. 用桌面定义局部坐标系（关键：吸收外参俯仰偏差）----
        # 在桌面内点里做主成分，得到桌面内的两个正交方向
        Q = Pb[inlier]
        c = Q.mean(0)
        cov = np.cov((Q - c).T)
        w, vec = np.linalg.eigh(cov)
        e1 = vec[:, 2]                       # 桌面内最大方向（多半接近 +X）
        e1 = e1 - (e1 @ n) * n               # 正交化
        e1 /= np.linalg.norm(e1)
        if e1[0] < 0:                        # 让 e1 指向机器人正前方
            e1 = -e1
        e2 = np.cross(n, e1)                 # 右手系
        if e2[1] < 0:                        # 让 e2 指向 +Y（左）
            e2 = -e2
            e2 = np.cross(n, e1)
        R = np.stack([e1, e2, n], axis=1)    # 列 = 局部轴在基座系里的方向

        # 局部系原点：桌面平面上、X 方向对齐基座 X
        origin = np.array([0.0, 0.0, 0.0])
        origin[0] = -d / (n @ np.array([1.0, 0, 0])) if abs(n[0]) > 1e-6 else 0.0
        # 更稳：把基座原点沿 n 投到平面上
        origin = np.array([0.0, 0.0, 0.0]) - (n @ np.array([0.0, 0.0, 0.0]) + d) * n
        P_local = (Pb - origin) @ R           # 局部系坐标，z=距桌面高度

        self.plane_normal = n
        self.plane_height_mm = float(d)
        self.table_z_base_mm = float(origin[2])   # 桌面在基座系的高度
        self.R_local = R
        self.origin = origin

        # ---- 4. 高程图（局部系 XY 平面）----
        lx, ly, lz = P_local[:, 0], P_local[:, 1], P_local[:, 2]
        ix = ((lx - self.x0) / self.cell).astype(np.int32)
        iy = ((ly - self.y0) / self.cell).astype(np.int32)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        flat = iy[ok] * self.nx + ix[ok]
        zz = lz[ok]
        hm = np.full(self.nx * self.ny, -1e9)
        np.maximum.at(hm, flat, zz)
        hm = hm.reshape(self.ny, self.nx)
        hm[hm < -1e8] = np.nan
        self.hmap = hm
        self.inlier_ratio = float(inlier.mean())

        return self

    # ------------------------------------------------------------------
    def obstacles(self, min_height_mm=40.0):
        """高于桌面 min_height_mm 的格子 = 障碍物。"""
        if self.hmap is None:
            raise RuntimeError("先调 build()")
        return np.isfinite(self.hmap) & (self.hmap > min_height_mm)

    # ------------------------------------------------------------------
    def base_to_local(self, p_base_mm):
        """基座系点 (x,y,z) mm -> 桌面局部系 (x,y,z) mm。z=距桌面高度。"""
        p = np.asarray(p_base_mm, dtype=np.float64)
        return (p - self.origin) @ self.R_local

    def local_to_base(self, p_local_mm):
        p = np.asarray(p_local_mm, dtype=np.float64)
        return p @ self.R_local.T + self.origin

    def is_blocked(self, x_mm, y_mm, tcp_radius_mm=45.0, z_margin_mm=25.0,
                   exclude_xy=None, frame="local", max_height_mm=None):
        """判断 (x,y) 处 TCP 是否会被挡住。tcp_radius 用于膨胀。

        frame="local"  —— x,y 是桌面局部系（默认）
        frame="base"   —— x,y 是基座系（会自动投影到局部系）
        exclude_xy: (cx, cy, radius) —— 该圆内的障碍格忽略，用于抓取目标自身。
        max_height_mm: 若给出，只把高于该值的格子算作障碍（如抓取时忽略矮瓶身）。
        """
        if frame == "base":
            p_base = np.array([x_mm, y_mm, self.table_z_base_mm])
            lp = self.base_to_local(p_base)
            x_mm, y_mm = float(lp[0]), float(lp[1])
            if exclude_xy is not None:
                exc_base, ecy_base, er = [float(v) for v in exclude_xy]
                el = self.base_to_local(np.array([exc_base, ecy_base, self.table_z_base_mm]))
                exclude_xy = (float(el[0]), float(el[1]), er)

        obs = self.obstacles().copy()
        if max_height_mm is not None:
            obs &= np.nan_to_num(self.hmap, nan=-1e9) > float(max_height_mm)

        if exclude_xy is not None:
            exc, ecy, er = [float(v) for v in exclude_xy]
            # 排除半径必须覆盖「膨胀半径 + 目标自身半径」，
            # 否则目标自身的外圈格子会被当成障碍（实测瓶身 161mm 高会被拦）
            er_eff = float(er) + float(tcp_radius_mm)
            r_g = int(np.ceil(er_eff / self.cell)) + 1
            ex_i = int((exc - self.x0) / self.cell)
            ey_i = int((ecy - self.y0) / self.cell)
            yy, xx = np.mgrid[-r_g:r_g + 1, -r_g:r_g + 1]
            dist_mm = np.sqrt((xx * self.cell) ** 2 + (yy * self.cell) ** 2)
            mask = dist_mm <= er_eff
            iy_m = (ey_i + yy)[mask]
            ix_m = (ex_i + xx)[mask]
            valid = (iy_m >= 0) & (iy_m < self.ny) & (ix_m >= 0) & (ix_m < self.nx)
            obs[iy_m[valid], ix_m[valid]] = False

        r = int(np.ceil(tcp_radius_mm / self.cell))
        ix = int((x_mm - self.x0) / self.cell)
        iy = int((y_mm - self.y0) / self.cell)
        if not (0 <= ix < self.nx and 0 <= iy < self.ny):
            # 图外 = 无观测。不能当作"安全"（会漏撞），也不能一概拒绝（太保守）。
            # 这里判为"未知"返回 False，但在 reason 里标注，由调用方决定是否放行。
            return False, "超出高程图范围(无观测)"
        y0, y1 = max(0, iy - r), min(self.ny, iy + r + 1)
        x0, x1 = max(0, ix - r), min(self.nx, ix + r + 1)
        block = obs[y0:y1, x0:x1]
        if block.any():
            hmax = np.nanmax(self.hmap[y0:y1, x0:x1])
            return True, "周围存在障碍，最高高出桌面 %.0f mm" % hmax
        return False, "clean"

    def height_at(self, x_mm, y_mm):
        ix = int((x_mm - self.x0) / self.cell)
        iy = int((y_mm - self.y0) / self.cell)
        if 0 <= ix < self.nx and 0 <= iy < self.ny:
            h = self.hmap[iy, ix]
            return None if not np.isfinite(h) else float(h)
        return None

    def summary(self):
        obs = self.obstacles()
        hz = self.hmap[np.isfinite(self.hmap)]
        return {
            "cell_mm": self.cell,
            "grid": [self.ny, self.nx],
            "coverage": float(np.isfinite(self.hmap).mean()),
            "inlier_ratio": self.inlier_ratio,
            "table_z_base_mm": round(self.table_z_base_mm, 1),
            "table_normal_base": np.round(self.plane_normal, 4).tolist(),
            "height_p50_mm": round(float(np.percentile(hz, 50)), 1),
            "height_p95_mm": round(float(np.percentile(hz, 95)), 1),
            "obstacle_cells": int(obs.sum()),
            "obstacle_ratio": round(float(obs.mean()), 3),
            "max_obstacle_mm": round(float(np.nanmax(self.hmap[obs])), 1) if obs.any() else None,
        }

    def render(self, path, scale=8):
        """可视化：桌面高度图。绿=桌平面，黄→红=障碍物高度，黑=无数据"""
        if self.hmap is None:
            raise RuntimeError("先调 build()")
        h = self.hmap.copy()

        # 只保留合理范围内的数据（滤掉远端/噪声）
        h[(h < -60) | (h > 400)] = np.nan

        up = np.nan_to_num(h, nan=-100.0)
        # -100 -> 黑, 0 -> 绿, 60 -> 黄, 150+ -> 红
        img = np.zeros((self.ny, self.nx, 3), np.uint8)
        for iy in range(self.ny):
            for ix in range(self.nx):
                v = h[iy, ix]
                if not np.isfinite(v):
                    img[iy, ix] = (25, 25, 25)          # 无数据：深灰
                elif v < 15:
                    img[iy, ix] = (40, 160, 40)         # 桌面：绿
                elif v < 60:
                    t = (v - 15) / 45.0
                    img[iy, ix] = (40, 160 + int(60*t), int(40*(1-t)))   # 绿→黄
                elif v < 150:
                    t = (v - 60) / 90.0
                    img[iy, ix] = (int(40+215*t), int(220-160*t), 30)     # 黄→红
                else:
                    img[iy, ix] = (255, 40, 40)         # 高障碍：红
        img = cv2.flip(img, 0)
        img = cv2.resize(img, (self.nx*scale, self.ny*scale), interpolation=cv2.INTER_NEAREST)
        # 画 100mm 网格线
        step_px = int(100 / self.cell) * scale
        for x in range(0, img.shape[1], step_px):
            cv2.line(img, (x, 0), (x, img.shape[0]), (70, 70, 70), 1)
        for y in range(0, img.shape[0], step_px):
            cv2.line(img, (0, y), (img.shape[1], y), (70, 70, 70), 1)
        cv2.imwrite(path, img)
        return path


def load_calib():
    calib = CameraExtrinsics(yaml.safe_load(
        open("/home/dobotpc2/atom_sorting/config/calibration.yaml")))
    return calib


if __name__ == "__main__":
    import glob
    calib = load_calib()
    waist, head = 3.81, [-1.29, 28.31]
    T = calib.get_T_base_cam(waist, head[0], head[1])

    for tag in ("n_030", "n_010", "n_050"):
        d = cv2.imread("/home/dobotpc2/pipeline_test/%s_depth.png" % tag, cv2.IMREAD_UNCHANGED).astype(np.float32)
        if d.max() > 20:
            d /= 1000.0
        H, W = d.shape
        s = W / 1280.0
        intr = CameraIntrinsics(fx=K_D455["fx"]*s, fy=K_D455["fy"]*s,
                                cx=K_D455["cx"]*s, cy=K_D455["cy"]*s, width=W, height=H)
        cv = CollisionVolume(cell_mm=20.0).build(d, intr, T)
        print("=" * 68)
        print("[%s]" % tag)
        for k, v in cv.summary().items():
            print("  %-20s %s" % (k, v))
        out = "/home/dobotpc2/collision_%s.png" % tag
        cv.render(out)
        print("  可视化:", out)
