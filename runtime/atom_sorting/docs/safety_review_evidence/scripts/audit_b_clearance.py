# -*- coding: utf-8 -*-
"""审查脚本 B（纯计算，只读）：手/臂会不会碰到桌子。

数据：live2（12:27）图像 + live2 位姿 —— sorting_plan.json 用的就是这一组，也是目前
唯一"桌面解算水平(1°)"的一组；规划关节角取自 sorting_plan.json 的 pick 三阶段。

沿与执行器相同的关节空间 smoothstep 插值逐点做 FK，检查整条手臂 + 手部包络相对桌面的
净空，而不是只看 TCP 一个点。手部包络按 Linker O6 公称尺寸构造（wrist_yaw_Link 系, mm）。
不碰相机、不碰 DDS、不写项目目录。
"""
import json
import math
import sys

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
from atom_skill.kinematics import AtomKinematics, make_se3, rot_axis, rot_z, TORSO_Z_M  # noqa: E402
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402
from trajectory_sim import TrajectorySim  # noqa: E402
import pipeline as PL  # noqa: E402

PT = "/home/dobotpc2/pipeline_test/"
cfg = yaml.safe_load(open(ROOT + "/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
sp = json.load(open(PT + "sorting_plan.json"))
st = json.load(open(PT + "live2_pose.json"))
task = sp["tasks"][0]
TZ = task["drop_xyz"][2]                       # 规划器使用的桌面高度(-48.6)
TZ_ALT = 41.0                                  # 同场景在"头读数 28.3°"解算下得到的桌面高度(plan.json)

calib = CameraExtrinsics(yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))
d = np.load(PT + "live2_depth_m.npy").astype(np.float32)
H, W = d.shape
s = W / 1280.0
intr = CameraIntrinsics(fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s, cx=PL.K_D455["cx"] * s,
                        cy=PL.K_D455["cy"] * s, width=W, height=H, depth_scale=0.001)
plane = fit_table_plane_ransac(d, intr)
y0, y1, x0, x1 = int(H * 0.22), int(H * 0.92), int(W * 0.12), int(W * 0.88)
step = max(2, min(H, W) // 120)
ys, xs = np.mgrid[y0:y1:step, x0:x1:step]
zs = d[ys, xs]
m = (zs > 0.40) & (zs < 1.80) & np.isfinite(zs)
P = np.stack([(xs[m] - intr.cx) * zs[m] / intr.fx, (ys[m] - intr.cy) * zs[m] / intr.fy, zs[m]], 1).astype(float)
inl = np.abs(P @ plane.normal_cam + plane.d_cam) < 0.012
T = calib.get_T_base_cam(st["waist_deg"], st["head_deg"][0], st["head_deg"][1])
Pb = (T[:3, :3] @ P[inl].T).T * 1000.0 + (T[:3, 3] * 1000.0)[None, :]
ws = Pb[(Pb[:, 0] > 150) & (Pb[:, 0] < 750) & (np.abs(Pb[:, 1]) < 500)]
slope, icpt = np.polyfit(ws[:, 0], ws[:, 2], 1)
near_edge = float(np.percentile(ws[:, 0], 0.5))


def table_z(x):
    return slope * x + icpt


HAND_PTS = {
    "TCP(腕+170)":        (170, 35, 0),
    "指尖最远(腕+177)":   (177, 35, 0),
    "指尖+下沿":          (177, 35, -20),
    "指根下沿":           (100, 35, -20),
    "掌外侧(张开指)":     (140, 35 + 45, -10),
    "掌内侧":             (140, 35 - 45, -10),
    "掌外侧最远":         (177, 35 + 45, 0),
}
CHAIN_NAMES = ["j0肩pitch", "j1肩roll", "j2肩yaw", "j3肘pitch", "j4肘roll", "j5腕pitch", "j6腕yaw(腕心)"]


def chain_points(arm, q_deg, waist_deg):
    T_ = make_se3([0, 0, TORSO_Z_M], rot_z(math.radians(waist_deg)))
    out = {}
    for i, (xyz, axis, _, _) in enumerate(kin._chain(arm)):
        T_ = T_ @ make_se3(xyz, rot_axis(axis, math.radians(q_deg[i])))
        out[CHAIN_NAMES[i]] = T_[:3, 3] * 1000.0
    for nm, p in HAND_PTS.items():
        out[nm] = (T_ @ np.array([p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0, 1.0]))[:3] * 1000.0
    return out


def lowest(points):
    best = None
    for nm, p in points.items():
        c = p[2] - table_z(p[0])
        if best is None or c < best[1]:
            best = (nm, c, p)
    return best


arm = "right_arm"
q_cur = list(st["right_arm_deg"])
home = cfg["home_pose_deg"]["right_arm"]
q_pre = task["pick"]["stages"]["pre_approach"]["q_deg"]
q_gr = task["pick"]["stages"]["grasp"]["q_deg"]
q_lf = task["pick"]["stages"]["lift"]["q_deg"]
waist = st["waist_deg"]
bx, by, bz = task["pick_xyz"]

print("=" * 94)
print("B0  基准")
print("=" * 94)
print("  sorting_plan.json (12:59): 抓 %s -> %s, 臂=%s, 腰=%.2f°" % (task["cls"], task["dest"], arm, waist))
print("  桌面(该解算) z = %+.4f*x %+.1f  -> x=250:%+.1f  x=400:%+.1f  x=550:%+.1f  | 桌面近边 x≈%.0f mm"
      % (slope, icpt, table_z(250), table_z(400), table_z(550), near_edge))
print("  另一解算(头读数 28.3°, plan.json)给同一张桌子 z = %+.1f  -> 两种解算相差 %.0f mm" % (TZ_ALT, TZ_ALT - TZ))
print("  瓶子检测点 %s -> 高出桌面 %.1f mm ; 抓取点 gz = bz+20 = %+.1f -> TCP 高出桌面 %.1f mm"
      % (task["pick_xyz"], bz - table_z(bx), bz + 20, bz + 20 - table_z(bx)))

sim = TrajectorySim(kin, cvol=None, table_z_mm=TZ, margin_mm=25.0)
seq = [("① 当前(下垂) -> home", q_cur, home),
       ("② home -> pre_approach", home, q_pre),
       ("③ pre_approach -> grasp", q_pre, q_gr),
       ("④ grasp -> lift", q_gr, q_lf)]

print()
print("=" * 94)
print("B1  阶段端点：手/臂关键点相对桌面的净空 (mm)")
print("=" * 94)
for label, q in (("pre_approach", q_pre), ("grasp", q_gr), ("lift", q_lf)):
    pts = chain_points(arm, q, waist)
    kw_ = kin.fk_arm_pose(arm, q, waist_q_deg=waist, use_tcp=False)
    kt_ = kin.fk_arm_pose(arm, q, waist_q_deg=waist, use_tcp=True)
    print("  [%s]  q=%s" % (label, q))
    print("      [项目FK对照] 腕心 pose=%s | TCP pose=%s | 腕心-桌面 %.1f mm"
          % (np.round(kw_, 1).tolist(), np.round(kt_, 1).tolist(), kw_[2] - table_z(kw_[0])))
    for nm in CHAIN_NAMES[3:] + list(HAND_PTS.keys()):
        p = pts[nm]
        c = p[2] - table_z(p[0])
        flag = "  <<< 低于桌面!" if c < 0 else ("  <<< 余量<25mm(护栏值)" if c < 25 else ("  <-- 小于误差3σ(31mm)" if c < 31 else ""))
        print("      %-18s [%6.1f %6.1f %6.1f]  净空 %7.1f   若桌面实为 %+.0f: %7.1f%s"
              % (nm, p[0], p[1], p[2], c, TZ_ALT, c - (TZ_ALT - TZ), flag))
    print()

print("=" * 94)
print("B2  段间关节插值路径（与执行器同为 smoothstep）上的最低点 —— 只看 TCP vs 看全臂")
print("=" * 94)
for label, qa, qb in seq:
    Q, dt = sim.joint_trajectory(qa, qb, vel_scale=0.25)
    worst = None
    tcp_min = 1e9
    for q in Q:
        pts = chain_points(arm, q, waist)
        nm, c, p = lowest(pts)
        tcp_min = min(tcp_min, pts["TCP(腕+170)"][2] - table_z(pts["TCP(腕+170)"][0]))
        if worst is None or c < worst[1]:
            worst = (nm, c, p)
    note = "(回收段: 起点本就在桌面下方, 现有护栏对此段豁免)" if label.startswith("①") else ""
    print("  %-28s TCP最低净空 %8.1f | 全臂最低点 %-16s 净空 %8.1f  坐标[%6.1f %6.1f %6.1f]  %s"
          % (label, tcp_min, worst[0], worst[1], *worst[2], note))

print()
print("=" * 94)
print("B3  回收段(①)细看：路径上是否出现 x 在桌面范围内、但 z 低于桌面的点（= 穿桌）")
print("=" * 94)
Q, dt = sim.joint_trajectory(q_cur, home, vel_scale=0.25)
hist = [chain_points(arm, q, waist) for q in Q]
for nm in CHAIN_NAMES[3:] + ["TCP(腕+170)", "指尖最远(腕+177)", "掌外侧最远"]:
    arr = np.array([p[nm] for p in hist])
    below = arr[:, 2] - table_z(arr[:, 0]) < 0
    over = arr[:, 0] > near_edge
    print("  %-18s 路径 x[%6.1f,%6.1f] z[%7.1f,%7.1f]  低于桌面 %3d/%d 点, 其中已越过桌面近边(x>%.0f)的 %d 个 %s"
          % (nm, arr[:, 0].min(), arr[:, 0].max(), arr[:, 2].min(), arr[:, 2].max(), below.sum(), len(arr), near_edge, (below & over).sum(),
             "<<< 穿桌" if (below & over).any() else ""))

print()
print("=" * 94)
print("B4  抓取高度敏感性（TCP 高出桌面 %.1f mm 为基准）" % (bz + 20 - table_z(bx)))
print("=" * 94)
for dz in (0, -10, -20, -30, -40):
    tcp_h = bz + 20 + dz - table_z(bx)
    print("  若瓶子定位偏低 %3d mm -> TCP 高出桌面 %6.1f, 掌下沿 %6.1f, 指尖下沿 %6.1f   (护栏下限 TCP>=桌面+45; 高程图障碍阈值 40)"
          % (dz, tcp_h, tcp_h - 20, tcp_h - 20))
print("\n[审查脚本 B 结束 · 纯计算，未触碰相机/DDS]")
