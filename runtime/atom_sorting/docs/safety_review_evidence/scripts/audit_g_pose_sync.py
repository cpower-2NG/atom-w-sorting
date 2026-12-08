# -*- coding: utf-8 -*-
"""审查脚本 G（纯计算，只读，仅用已保存的文件）：图像与位姿的时间配对。

起因：审查文档里写了"实测相机俯角 62°，而模型在头 pitch 28.3° 时给 50°，差 12°"。
但 28.306° 是 plan.json 在 11:53:05 读到的，而 62° 那几帧图是 11:49:40 / 12:05 / 12:27 拍的，
两边并不同秒。本脚本核对：模型到底有没有错，还是读数配错了时刻。

  G1 时间线：留存文件的保存时刻 vs 其中的头读数
  G2 唯一"同秒读数"的帧 live3（图像 12:33:33 / 位姿 12:33:34，头 39.85°）：模型俯角 vs 实测
  G3 其余 5 帧：要把水平面在基座系里摆平，头 pitch 必须是多少（腰/头 yaw 用留存读数）
  G4 复现 plan.json（11:53:05：桌面 +41.0、绿瓶 [550.5, -22.1, 75.3]、conf 0.9403）：
     用项目自己的 detect_and_locate，拿 n_010/030/050 三帧配 plan.json 里的位姿重算
  G5 同一帧换用"头 39.75°"的位姿（live2_pose）重算，看桌面高度/瓶子位置差多少
不碰相机、不碰 DDS、不写项目目录。
"""
import hashlib
import json
import math
import os
import sys
import time

import numpy as np

ROOT = "/home/dobotpc2/atom_sorting"
PT = "/home/dobotpc2/pipeline_test/"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/scripts")
import cv2  # noqa: E402
import pipeline as PL  # noqa: E402
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics, fit_table_plane_ransac  # noqa: E402

plan = json.load(open(PT + "plan.json"))
P1 = plan["state"]
P2 = json.load(open(PT + "live2_pose.json"))
P3 = json.load(open(PT + "live3_pose.json"))
calib = CameraExtrinsics(__import__("yaml").safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8")))
K = PL.K_D455


def T_of(p):
    return calib.get_T_base_cam(p["waist_deg"], p["head_deg"][0], p["head_deg"][1])


def model_pitch(p):
    T = T_of(p)
    return math.degrees(math.asin(np.clip(-T[2, 2], -1, 1))), T


def load_frame(tag):
    rgb = PT + tag + ".png"
    if not os.path.exists(rgb):                      # live* 的彩色图叫 <tag>_rgb.png
        rgb = PT + tag + "_rgb.png"
    img = cv2.imread(rgb)
    dp = PT + tag + "_depth.png"
    npy = PT + tag + "_depth_m.npy"
    if os.path.exists(npy):
        d = np.load(npy).astype(np.float32)
    else:
        d = cv2.imread(dp, cv2.IMREAD_UNCHANGED).astype(np.float32)
        if d.ndim == 3:
            d = d[:, :, 0]
        if d.max() > 20:
            d = d / 1000.0
    H, W = d.shape
    s = W / 1280.0
    intr = CameraIntrinsics(fx=K["fx"] * s, fy=K["fy"] * s, cx=K["cx"] * s, cy=K["cy"] * s,
                            width=W, height=H, depth_scale=0.001, serial="254122304597")
    if img.shape[:2] != (H, W):
        img = cv2.resize(img, (W, H), interpolation=cv2.INTER_NEAREST)
    return img, d, intr


def tilt_deg(normal_cam, p):
    nb = T_of(p)[:3, :3] @ np.asarray(normal_cam, float)
    nb = nb / np.linalg.norm(nb)
    return math.degrees(math.acos(np.clip(nb[2], -1, 1))), nb


def pitch_for_level(normal_cam, p):
    """只动头 pitch，使该平面在基座系里最接近水平"""
    best = (None, 999.0)
    for hp in np.arange(15.0, 60.0, 0.05):
        t, _ = tilt_deg(normal_cam, dict(p, head_deg=[p["head_deg"][0], float(hp)]))
        if t < best[1]:
            best = (float(hp), t)
    return best


print("=" * 96)
print("G1  时间线：文件保存时刻 vs 其中的头读数（都是留存文件，没有新读数）")
print("=" * 96)
rows = [("calib handeye_frames + meta", "/home/dobotpc2/calib_runs/atomw_a2_right_single/handeye_meta.json", "10:54~10:57 同次保存", "头 pitch 28.218° (meta.obs_head_q_deg)"),
        ("n_010/030/050 .png/_depth.png", PT + "n_030.png", "11:49:40 (三帧 0.13s 内)", "无同秒读数"),
        ("plan.json", PT + "plan.json", "11:53:05", "头 pitch %.3f°  腰 %.2f°  髋 %.1f mm  fsm %d" % (P1["head_deg"][1], P1["waist_deg"], P1["hips_height_mm"], P1["fsm_id"])),
        ("live1 .png/.npy", PT + "live1_depth_m.npy", "12:05:29", "无同秒读数"),
        ("live2 .png/.npy", PT + "live2_depth_m.npy", "12:27:38", "无同秒读数"),
        ("live3 .png/.npy + pose", PT + "live3_pose.json", "12:33:33 / 12:33:34", "头 pitch %.2f°  腰 %.2f°  髋 %.1f mm  (同秒)" % (P3["head_deg"][1], P3["waist_deg"], P3["hips_height_mm"])),
        ("live2_pose.json", PT + "live2_pose.json", "12:35:09 (比 live2 图像晚 7.5 min)", "头 pitch %.2f°  腰 %.2f°  髋 %.1f mm" % (P2["head_deg"][1], P2["waist_deg"], P2["hips_height_mm"]))]
for a, f, t, note in rows:
    mt = time.strftime("%H:%M:%S", time.localtime(os.path.getmtime(f))) if os.path.exists(f) else "?"
    print("  %-32s %-22s %-28s %s" % (a, t, "mtime " + mt, note))

frames = {}
for tag in ("n_010", "n_030", "n_050", "live1", "live2", "live3"):
    img, d, intr = load_frame(tag)
    frames[tag] = (img, d, intr, fit_table_plane_ransac(d, intr))

print()
print("=" * 96)
print("G2  同秒读数的 live3（地面也是水平面）：模型俯角 vs 实测")
print("=" * 96)
mp3, T3 = model_pitch(P3)
for tag in ("live3", "live2", "n_030"):
    n = frames[tag][3].normal_cam
    meas = math.degrees(math.acos(np.clip(-n[1], -1, 1)))
    print("  %-6s 实测光轴-水平面 %.2f°   模型@P3(头 %.2f°) %.2f°   差 %+.2f°" % (tag, meas, P3["head_deg"][1], mp3, meas - mp3))
t3, nb3 = tilt_deg(frames["live3"][3].normal_cam, P3)
print("  live3 地面在基座系的倾角（同秒位姿）= %.2f°  法向 %s  -> 模型在头 %.2f° 时是对的" % (t3, np.round(nb3, 4).tolist(), P3["head_deg"][1]))

print()
print("=" * 96)
print("G3  其余 5 帧：只动头 pitch 把水平面摆平，需要多少度？")
print("=" * 96)
print("  %-6s %-34s %-10s %-12s %s" % ("帧", "配用的读数(来源/时刻)", "该读数下倾角", "摆平所需头pitch", "结论"))
use = {"n_010": ("P1 plan.json 28.306° @11:53:05", P1), "n_030": ("P1 plan.json 28.306° @11:53:05", P1), "n_050": ("P1 plan.json 28.306° @11:53:05", P1),
       "live1": ("P1 plan.json 28.306° @11:53:05", P1), "live2": ("P2 live2_pose 39.75° @12:35:09", P2)}
for tag, (src, p) in use.items():
    n = frames[tag][3].normal_cam
    t, _ = tilt_deg(n, p)
    hp, tbest = pitch_for_level(n, p)
    mp, _ = model_pitch(p)
    print("  %-6s %-34s %8.2f°  %12.2f°   残差 %.2f°；读数 %.2f° 与所需差 %+.1f°" % (
        tag, src, t, hp, tbest, p["head_deg"][1], p["head_deg"][1] - hp))

print()
print("=" * 96)
print("G4  复现 plan.json：n_010/030/050 × P1（项目自己的 detect_and_locate）")
print("=" * 96)
print("  plan.json 记录: table_z_base_mm=%s | 目标: %s" % (plan["table_z_base_mm"], [(t["cls"], round(t["conf"], 6), t["base_xyz_mm"]) for t in plan["targets"]]))
repro = {}
for tag in ("n_010", "n_030", "n_050"):
    img, d, intr, _ = frames[tag]
    objs, plane = PL.detect_and_locate(img, d, intr, calib, P1["waist_deg"], P1["head_deg"])
    repro[tag] = (objs, plane)
    print("  [%s × P1] 桌面 z=%.1f  倾角 %.1f°" % (tag, plane.z_base_mm, tilt_deg(plane.normal_cam, P1)[0]))
    for o in objs:
        flag = ""
        tg = [t for t in plan["targets"] if t["cls"] == o["cls"]]
        if tg and o["base_xyz_mm"] is not None:
            dd = np.array(o["base_xyz_mm"]) - np.array(tg[0]["base_xyz_mm"])
            flag = "  <- 与 plan.json 同类目标相差 %s mm, conf 相差 %.2e" % (np.round(dd, 1).tolist(), o["conf"] - tg[0]["conf"])
        print("      %-14s conf=%.10f bbox=%s 相机系=%s 基座系=%s%s" % (o["cls"], o["conf"], o["bbox"], o["cam_xyz_m"], o["base_xyz_mm"], flag))

print()
print("=" * 96)
print("G5  同一帧换个位姿：P1(头28.3°) vs P2(头39.75°)，桌面高度 / 倾角 / 瓶子位置差多少")
print("=" * 96)
print("  %-6s %-30s %-30s %s" % ("帧", "P1: 桌z / 倾角", "P2: 桌z / 倾角", "绿瓶基座系 P1 -> P2 (Δx, Δy, Δz)"))
for tag in ("n_030", "n_050", "live1", "live2"):
    img, d, intr, plane = frames[tag]
    if tag in repro:
        objs = repro[tag][0]
    else:
        objs = PL.detect_and_locate(img, d, intr, calib, P1["waist_deg"], P1["head_deg"])[0]
    z1 = calib.cam_point_to_base_mm(plane.centroid_cam, waist_q_deg=P1["waist_deg"], head_yaw_deg=P1["head_deg"][0], head_pitch_deg=P1["head_deg"][1])[2]
    z2 = calib.cam_point_to_base_mm(plane.centroid_cam, waist_q_deg=P2["waist_deg"], head_yaw_deg=P2["head_deg"][0], head_pitch_deg=P2["head_deg"][1])[2]
    line = ""
    for o in objs:
        if "bottle" in o["cls"] and o["cam_xyz_m"] is not None and not o.get("in_basket"):
            b1 = calib.cam_point_to_base_mm(np.array(o["cam_xyz_m"]), waist_q_deg=P1["waist_deg"], head_yaw_deg=P1["head_deg"][0], head_pitch_deg=P1["head_deg"][1])
            b2 = calib.cam_point_to_base_mm(np.array(o["cam_xyz_m"]), waist_q_deg=P2["waist_deg"], head_yaw_deg=P2["head_deg"][0], head_pitch_deg=P2["head_deg"][1])
            line += "%s [%.0f %.0f %.0f] -> [%.0f %.0f %.0f] (%+.0f %+.0f %+.0f)  " % (o["cls"][:5], *b1, *b2, *(np.array(b2) - np.array(b1)))
    print("  %-6s %+.1f / %.1f°              %+.1f / %.1f°              %s" % (tag, z1, tilt_deg(plane.normal_cam, P1)[0], z2, tilt_deg(plane.normal_cam, P2)[0], line))

print()
print("  代码版本(md5): pipeline.py %s  perception.py %s  calibration.py %s" % tuple(
    hashlib.md5(open(ROOT + f, "rb").read()).hexdigest()[:10] for f in ("/scripts/pipeline.py", "/atom_skill/perception.py", "/atom_skill/calibration.py")))
print("\n[审查脚本 G 结束 · 纯计算，未触碰相机/DDS]")
