# -*- coding: utf-8 -*-
"""审查脚本 C（纯计算，只读）：高程图护栏 CollisionVolume 的放行(fail-open)行为实测。

用 live2 深度图 + 同帧位姿构建真实高程图，然后在其副本上做注入测试：
  C1 工作区内"无数据(nan)"格子占比 —— nan 被当作"无障碍"
  C2 查询一个无数据格 -> 结果
  C3 查询图外 -> 结果
  C4 目标瓶处：不排除 vs 排除目标
  C5 排除半径：紧挨目标的"邻瓶"会不会被一并忽略
  C6 高度过滤 max_height：低于 TCP 的篮沿/矮障碍会不会被忽略；矮障碍阈值
  C7 真实场景里工作区内的障碍簇清单（高度）
不碰相机、不碰 DDS、不写项目目录。
"""
import json
import sys

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics  # noqa: E402
from atom_skill.collision_volume import CollisionVolume  # noqa: E402
import pipeline as PL  # noqa: E402

PT = "/home/dobotpc2/pipeline_test/"
sp = json.load(open(PT + "sorting_plan.json"))
task = sp["tasks"][0]
st = json.load(open(PT + "live2_pose.json"))
calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))
d = np.load(PT + "live2_depth_m.npy").astype(np.float32)
H, W = d.shape
s = W / 1280.0
intr = CameraIntrinsics(fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s, cx=PL.K_D455["cx"] * s,
                        cy=PL.K_D455["cy"] * s, width=W, height=H, depth_scale=0.001)
T = calib.get_T_base_cam(st["waist_deg"], st["head_deg"][0], st["head_deg"][1])
cv = CollisionVolume(cell_mm=10.0).build(d, intr, T)
hm0 = cv.hmap.copy()
TZ = task["drop_xyz"][2]
bx, by, bz = task["pick_xyz"]
TCP_H_GRASP = bz + 20 - TZ           # 抓取时 TCP 高出桌面
TCP_H_PRE = bz + 40 - TZ             # 预接近时 TCP 高出桌面


def l2i(x, y):
    lp = cv.base_to_local(np.array([x, y, cv.table_z_base_mm]))
    return int((lp[0] - cv.x0) / cv.cell), int((lp[1] - cv.y0) / cv.cell)


def i2l(ix, iy):
    return np.array([cv.x0 + (ix + 0.5) * cv.cell, cv.y0 + (iy + 0.5) * cv.cell, cv.table_z_base_mm])


def put_disc(cx, cy, radius, height):
    c = cv.base_to_local(np.array([cx, cy, cv.table_z_base_mm]))
    r = int(np.ceil(radius / cv.cell)) + 1
    cx_i, cy_i = int((c[0] - cv.x0) / cv.cell), int((c[1] - cv.y0) / cv.cell)
    for iy in range(max(0, cy_i - r), min(cv.ny, cy_i + r + 1)):
        for ix in range(max(0, cx_i - r), min(cv.nx, cx_i + r + 1)):
            p = i2l(ix, iy)
            if np.hypot(p[0] - c[0], p[1] - c[1]) <= radius:
                old = cv.hmap[iy, ix]
                cv.hmap[iy, ix] = max(height, old if np.isfinite(old) else 0.0)


def q(x, y, **kw):
    kw.setdefault("frame", "base")
    return cv.is_blocked(x, y, **kw)


ys, xs = np.mgrid[0:cv.ny, 0:cv.nx]
lx = cv.x0 + (xs + 0.5) * cv.cell
ly = cv.y0 + (ys + 0.5) * cv.cell
inws = np.zeros_like(cv.hmap, dtype=bool)
bxy = np.zeros((cv.ny, cv.nx, 2))
for iy in range(cv.ny):
    for ix in range(cv.nx):
        pb = cv.local_to_base(np.array([lx[iy, ix], ly[iy, ix], 0.0]))
        bxy[iy, ix] = pb[:2]
        if 180 <= pb[0] <= 620 and -520 <= pb[1] <= 140:
            inws[iy, ix] = True

print("=" * 90)
print("C1  高程图数据完整性（右臂工作区 x[180,620] y[-520,140]）")
print("=" * 90)
n_ws = int(inws.sum())
n_nan = int((inws & ~np.isfinite(cv.hmap)).sum())
sm = cv.summary()
print("  CollisionVolume 桌面原点高度 %+.1f mm | 法向倾角 %.1f° | 覆盖率 %.1f%% | 障碍格 %d | 最高障碍 %.0f mm"
      % (sm["table_z_base_mm"], np.degrees(np.arccos(min(1.0, sm["table_normal_base"][2]))), sm["coverage"] * 100, sm["obstacle_cells"], sm["max_obstacle_mm"] or 0))
print("  工作区格子 %d 个，其中无数据(nan) %d 个 = %.1f%%  -> obstacles() = isfinite(h) & (h>40)，nan 恒为 False(=无障碍)"
      % (n_ws, n_nan, 100.0 * n_nan / max(1, n_ws)))

print()
print("=" * 90)
print("C2/C3  fail-open 实测")
print("=" * 90)
nan_pt = None
for iy in range(cv.ny):
    for ix in range(cv.nx):
        if inws[iy, ix] and not np.isfinite(cv.hmap[iy, ix]):
            nan_pt = bxy[iy, ix]
            break
    if nan_pt is not None:
        break
if nan_pt is not None:
    blk, why = q(nan_pt[0], nan_pt[1], tcp_radius_mm=35, max_height_mm=200)
    print("  C2 查询工作区内一个无数据格 (%.0f, %.0f): blocked=%-5s reason='%s'" % (nan_pt[0], nan_pt[1], blk, why))
else:
    print("  C2 工作区内没有无数据格")
for p in ((1500, 0), (-400, 900), (400, 800)):
    blk, why = q(p[0], p[1], tcp_radius_mm=35, max_height_mm=200)
    print("  C3 查询图外 (%5.0f, %4.0f):                    blocked=%-5s reason='%s'" % (p[0], p[1], blk, why))

print()
print("=" * 90)
print("C4/C5  排除目标瓶：排除半径 = 目标半径45 + TCP膨胀35 = 80mm 内的障碍全部清除")
print("=" * 90)
cv.hmap = hm0.copy()
ix_, iy_ = l2i(bx, by)
h_bottle = cv.hmap[iy_, ix_] if 0 <= iy_ < cv.ny and 0 <= ix_ < cv.nx else None
blk, why = q(bx, by, tcp_radius_mm=35, max_height_mm=None)
print("  C4 目标瓶 (%.0f, %.0f) 处高程 = %s mm | 不排除目标: blocked=%s (%s)" % (bx, by, "nan" if h_bottle is None or not np.isfinite(h_bottle) else "%.0f" % h_bottle, blk, why))
for D in (70, 90, 100, 110, 120, 140, 160, 200):
    cv.hmap = hm0.copy()
    put_disc(bx + D, by, 32.5, 161.0)
    blk, why = q(bx, by, tcp_radius_mm=35, exclude_xy=(bx, by, 45.0), max_height_mm=TCP_H_GRASP + 10)
    print("  C5 邻瓶中心距目标 %3d mm (两瓶间隙 %5.1f mm): 在抓取点查询 -> blocked=%-5s  %s" % (D, D - 65.0, blk, why))

print()
print("=" * 90)
print("C6  高度过滤 max_height = TCP高度+10：低于 TCP 的障碍不算障碍")
print("=" * 90)
cv.hmap = hm0.copy()
put_disc(bx - 75, by + 75, 30.0, 100.0)      # 高 100 mm 的篮沿/矮障碍，贴在抓入路径侧方
for tcp_h in (TCP_H_GRASP, TCP_H_PRE, 100.0, 174.0):
    for xp, tagq in ((bx, "抓取点"), (bx - 90, "预接近点")):
        blk, why = q(xp, by, tcp_radius_mm=35, max_height_mm=tcp_h + 10.0)
        blk2, _ = q(xp, by, tcp_radius_mm=35, max_height_mm=None)
        print("  TCP 高 %5.1f mm, 查询%s(%4.0f,%4.0f): 带 max_height 过滤 -> blocked=%-5s | 不过滤 -> blocked=%-5s"
              % (tcp_h, tagq, xp, by, blk, blk2))
cv.hmap = hm0.copy()
put_disc(bx - 90, by, 25.0, 35.0)
blk, why = q(bx - 90, by, tcp_radius_mm=35)
print("  35 mm 高的矮障碍(阈值 40mm): 在其正上方查询 -> blocked=%s  %s" % (blk, why))

print()
print("=" * 90)
print("C7  真实场景(live2)：工作区内高度>40mm 的障碍簇")
print("=" * 90)
cv.hmap = hm0.copy()
obs = cv.obstacles(40.0) & inws
try:
    from scipy import ndimage
    lab, n = ndimage.label(obs)
    print("  %4s %8s %10s %22s %10s" % ("#", "格数", "≈面积cm²", "中心(基座系,mm)", "最高mm"))
    sizes = ndimage.sum(obs, lab, range(1, n + 1))
    for k in np.argsort(sizes)[::-1][:10]:
        yy, xx = np.nonzero(lab == k + 1)
        cxm, cym = bxy[yy, xx][:, 0].mean(), bxy[yy, xx][:, 1].mean()
        print("  %4d %8d %10.0f (%7.0f, %7.0f)   %10.0f" % (k + 1, len(yy), len(yy) * cv.cell ** 2 / 100, cxm, cym, np.nanmax(cv.hmap[yy, xx])))
except ImportError:
    print("  (无 scipy) 障碍格总数 %d" % int(obs.sum()))
print("  规划的抓取点 (%.0f, %.0f) / 投放点 (%.0f, %.0f)" % (bx, by, task["drop_xyz"][0], task["drop_xyz"][1]))
print("\n[审查脚本 C 结束 · 纯计算，未触碰相机/DDS]")
