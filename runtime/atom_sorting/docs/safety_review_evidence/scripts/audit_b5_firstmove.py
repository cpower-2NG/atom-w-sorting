# -*- coding: utf-8 -*-
"""审查脚本 B5（纯计算，只读）：开机后第一个动作会不会撞桌。

对右臂 / 左臂，从 live2 位姿里的"当前自然下垂姿态"出发，按执行器同样的 smoothstep 关节插值走到
  (a) home 姿态（13:12 快照的 run_sorting_plan.py "回预备位"）
  (b) pre_approach 关节角（13:55 新版 task_planner.plan_approach_ready 的目标）
逐点做 FK，用"手部球形包络"（沿腕 X 轴 0..177mm，半径 40mm）判定是否出现
"包络已越过桌面近边、却仍低于桌面"的采样点。同时给出新版 plan_approach_ready 的 2 个航点各自的结果。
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
st = json.load(open(PT + "live2_pose.json"))
sp = json.load(open(PT + "sorting_plan.json"))
task = sp["tasks"][0]
TZ = task["drop_xyz"][2]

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
NEAR = float(np.percentile(ws[:, 0], 0.5))
YLO, YHI = float(np.percentile(ws[:, 1], 0.5)), float(np.percentile(ws[:, 1], 99.5))
R_ENV = 40.0
OFFSET = np.linspace(0.0, 177.0, 8)


def wrist_T(arm, q_deg, waist_deg):
    T_ = make_se3([0, 0, TORSO_Z_M], rot_z(math.radians(waist_deg)))
    for i, (xyz, axis, _, _) in enumerate(kin._chain(arm)):
        T_ = T_ @ make_se3(xyz, rot_axis(axis, math.radians(q_deg[i])))
    return T_


def penetrate(arm, q_deg, waist_deg):
    """返回该姿态下，手包络中'在桌面 XY 范围内且低于桌面'的球数"""
    T_ = wrist_T(arm, q_deg, waist_deg)
    n = 0
    for off in OFFSET:
        p = (T_ @ np.array([off / 1000.0, 0.0, 0.0, 1.0]))[:3] * 1000.0
        if p[0] > NEAR and p[0] < 750 and YLO - 20 <= p[1] <= YHI + 20 and p[2] - R_ENV < TZ:
            n += 1
    return n


sim = TrajectorySim(kin, cvol=None, table_z_mm=TZ, margin_mm=25.0)
waist = st["waist_deg"]
pre_q = task["pick"]["stages"]["pre_approach"]["q_deg"]
print("=" * 92)
print("B5  开机后第一个动作的穿桌检查（桌面 z=%+.1f, 近边 x≈%.0f, y 范围[%.0f, %.0f], 手包络半径 %.0f mm）" % (TZ, NEAR, YLO, YHI, R_ENV))
print("=" * 92)
for arm, key in (("right_arm", "right_arm_deg"), ("left_arm", "left_arm_deg")):
    q_cur = list(st[key])
    targets = [("(a) -> home", cfg["home_pose_deg"][arm])]
    if arm == "right_arm":
        targets.append(("(b) -> pre_approach(新版过渡目标)", pre_q))
    for tag, q_t in targets:
        Q, dt = sim.joint_trajectory(q_cur, q_t, vel_scale=0.25)
        cnt = [penetrate(arm, q, waist) for q in Q]
        bad = [i for i, c in enumerate(cnt) if c > 0]
        p0 = kin.fk_arm_pose(arm, q_cur, waist_q_deg=waist, use_tcp=True)[:3]
        p1 = kin.fk_arm_pose(arm, q_t, waist_q_deg=waist, use_tcp=True)[:3]
        print("  %-9s %-32s 起点TCP[%6.1f %6.1f %6.1f] 终点TCP[%6.1f %6.1f %6.1f] Δq_max %.0f°  %.1fs"
              % (arm, tag, *p0, *p1, max(abs(np.array(q_t) - np.array(q_cur))), len(Q) * dt))
        if bad:
            i0, i1 = bad[0], bad[-1]
            qa, qb = Q[i0], Q[min(i1 + 1, len(Q) - 1)]
            worst = max(cnt)
            print("      !! 穿桌: %d/%d 个采样点(%.0f~%.0f%% of path) 手包络进入桌面范围且低于桌面, 最多同时 %d 个包络球"
                  % (len(bad), len(Q), 100.0 * i0 / len(Q), 100.0 * i1 / len(Q), worst))
            print("         首次进入时 TCP=%s" % np.round(kin.fk_arm_pose(arm, qa, waist_q_deg=waist, use_tcp=True)[:3], 1).tolist())
            print("         最后一次  TCP=%s" % np.round(kin.fk_arm_pose(arm, Q[i1], waist_q_deg=waist, use_tcp=True)[:3], 1).tolist())
        else:
            print("      OK: 无穿桌采样点")

print()
print("=" * 92)
print("B5b 新版 plan_approach_ready 的检查粒度：它只看 2 个航点的 TCP（不看手包络/中间路径）")
print("=" * 92)
qa, qb = np.array(st["right_arm_deg"]), np.array(pre_q)
segs = int(np.ceil(np.max(np.abs(qb - qa)) / 90.0))
for k in range(1, segs + 1):
    t = k / float(segs)
    sstep = t * t * (3 - 2 * t)
    q = qa + (qb - qa) * sstep
    p = kin.fk_arm_pose("right_arm", q, waist_q_deg=waist, use_tcp=True)
    print("  航点 %d/%d  TCP=[%6.1f %6.1f %6.1f]  TCP高于桌面 %.1f mm  在桌面XY范围内=%s  该姿态下手包络穿桌球数=%d"
          % (k, segs, *p[:3], p[2] - TZ, (p[0] > NEAR and YLO - 20 <= p[1] <= YHI + 20), penetrate("right_arm", q, waist)))
print("  13:49 的计划正是在这里判失败: '第1段 TCP 越界: X=163.5 out of [180,620]' —— 拦住它的恰好是 x>=180 的工作空间盒，而不是穿桌判定")
print("\n[审查脚本 B5 结束 · 纯计算，未触碰相机/DDS]")
