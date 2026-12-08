# -*- coding: utf-8 -*-
"""复核（仅用已保存的彩色图）：头读数相同的两帧，相机视角是否相同。

标定帧 frame_001/012（10:54/10:57，1280x720，头读数 28.218°）与 n_010/030/050（11:49，848x480，
头读数 28.31°）。同一只粉色篮在两帧里：取粉色像素行的 3%/97% 分位作为篮子"上沿/下沿"，
换算成视线仰角 e = atan((v - cy) / fy)（内参按分辨率缩放）。篮子位置和机器人站位没变时，
e 的变化量 ≈ 相机俯角的变化量。纯离线。
"""
import math

import cv2
import numpy as np

PT = "/home/dobotpc2/pipeline_test/"
CAL = "/home/dobotpc2/calib_runs/atomw_a2_right_single/handeye_frames/"
FX, FY, CX, CY = 645.3289184570312, 644.9115600585938, 642.9515380859375, 357.75018310546875


def pink_components(path):
    im = cv2.imread(path)
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    H, S, V = hsv[..., 0].astype(int), hsv[..., 1].astype(int), hsv[..., 2].astype(int)
    m = (((H <= 12) | (H >= 170)) & (S >= 70) & (V >= 110)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    out = []
    for k in range(1, n):
        a = int(st[k, cv2.CC_STAT_AREA])
        if a < 1200:
            continue
        ys, xs = np.nonzero(lab == k)
        out.append(dict(area=a, u=float(xs.mean()), v=float(ys.mean()),
                        v_top=float(np.percentile(ys, 3)), v_bot=float(np.percentile(ys, 97)),
                        x0=int(st[k, cv2.CC_STAT_LEFT]), x1=int(st[k, cv2.CC_STAT_LEFT] + st[k, cv2.CC_STAT_WIDTH]),
                        y0=int(st[k, cv2.CC_STAT_TOP]), y1=int(st[k, cv2.CC_STAT_TOP] + st[k, cv2.CC_STAT_HEIGHT])))
    return out, im.shape[1], im.shape[0]


def pick_basket(comps, W, H):
    """篮子：宽约 0.18~0.45 倍画宽、宽高比 1.3~2.6，且不贴画面边缘（贴边 = 被截断或与别的东西粘连）"""
    cands = [c for c in comps if 0.18 * W <= (c["x1"] - c["x0"]) <= 0.45 * W and 1.3 <= (c["x1"] - c["x0"]) / max(1, c["y1"] - c["y0"]) <= 2.6
             and c["x0"] > 2 and c["y0"] > 2 and c["x1"] < W - 2 and c["y1"] < H - 2]
    return max(cands, key=lambda c: c["area"]) if cands else None


def rgb_path(pt_tag):
    import os
    return PT + pt_tag + ".png" if os.path.exists(PT + pt_tag + ".png") else PT + pt_tag + "_rgb.png"


# 读数来源：calib = handeye_meta.json(同次保存)；n_0xx / live1 / live2 没有同秒读数（见 audit_g_pose_sync.py）
imgs = [("calib f01", CAL + "frame_001.png", "28.218(同次)"), ("calib f12", CAL + "frame_012.png", "28.218(同次)"),
        ("n_030", rgb_path("n_030"), "无同秒"), ("n_050", rgb_path("n_050"), "无同秒"),
        ("live1", rgb_path("live1"), "无同秒"), ("live2", rgb_path("live2"), "无同秒")]
rows = {}
for tag, p, note in imgs:
    comps, W, H = pink_components(p)
    b = pick_basket(comps, W, H)
    s = W / 1280.0
    rows[tag] = (b, s, comps, W, H, note)

print("=" * 100)
print("  %-9s %-9s %-12s %-26s %-22s %s" % ("帧", "分辨率", "头pitch读数", "粉篮框 x[y0..y1] (像素)", "上沿/下沿视线仰角", "候选块(面积>1200)"))
for tag, (b, s, comps, W, H, note) in rows.items():
    if b is None:
        print("  %-9s %-9s %-12s 未可靠检出粉篮（贴边/粘连/未找到）  候选: %s" % (tag, "%dx%d" % (W, H), note, [(c["area"], c["x0"], c["x1"], c["y0"], c["y1"]) for c in comps][:4]))
        continue
    e_top = math.degrees(math.atan((b["v_top"] - CY * s) / (FY * s)))
    e_bot = math.degrees(math.atan((b["v_bot"] - CY * s) / (FY * s)))
    print("  %-9s %-9s %-12s x[%4d..%4d] y[%3d..%3d]  上沿 %+6.2f°  下沿 %+6.2f°   n=%d" % (
        tag, "%dx%d" % (W, H), note, b["x0"], b["x1"], b["y0"], b["y1"], e_top, e_bot, len(comps)))

print()
ref = rows["calib f01"][0]
if ref is not None:
    s0 = rows["calib f01"][1]
    print()
    print("=" * 100)
    print("  可靠检出粉篮的帧，相对 10:54 标定帧（头读数 28.218°）：篮子在画面里'升高'了多少")
    print("  （纯转动下应≈相机俯角之差；另有头转动带来的相机平移、物品/机器人挪动的影响，只看量级）")
    e0t = math.degrees(math.atan((ref["v_top"] - CY * s0) / (FY * s0)))
    e0b = math.degrees(math.atan((ref["v_bot"] - CY * s0) / (FY * s0)))
    w0 = ref["x1"] - ref["x0"]
    print("=" * 100)
    for tag, (b, s, comps, W, H, note) in rows.items():
        if b is None or tag == "calib f01":
            continue
        et = math.degrees(math.atan((b["v_top"] - CY * s) / (FY * s)))
        eb = math.degrees(math.atan((b["v_bot"] - CY * s) / (FY * s)))
        print("  %-9s (%s)  上沿升高 %5.2f°   下沿升高 %5.2f°   篮宽 %4.0f px (标定帧 %4.0f px，按分辨率折算 %3.0f%%)" % (
            tag, note, e0t - et, e0b - eb, b["x1"] - b["x0"], w0, 100.0 * (b["x1"] - b["x0"]) / (w0 * s / s0)))
print("\n[复核结束]")
