# -*- coding: utf-8 -*-
"""pipeline_fast —— 感知前/后处理的加速版，复用原 pipeline 的取帧与运行时。

替换的三个热点：
    1. fit_table_plane_ransac：300 次 Python 循环 -> 批量三点 + 分批内点统计
    2. fit_bottle_axis：300 次 Python 循环 + 每次 3 点 lstsq -> 批量外接圆 + 分批内点统计
    3. YOLO 实例缓存：同一进程内多次检测不再重复加载模型

推理参数可通过环境变量做 A/B（默认全部关闭，保持与旧版同样的调用）：
    ATOM_YOLO_HALF=1        half=True
    ATOM_YOLO_IMGSZ=640     imgsz=640
    ATOM_YOLO_DEVICE=0      device=0
    ATOM_YOLO_INFER_MODE=1  torch.inference_mode() 包裹推理
"""
from __future__ import annotations

import math
import os
from typing import Optional

import numpy as np

import pipeline as _PL
from atom_skill.perception import (
    TablePlane,
    DetectedObject,
    robust_bbox_3d_cam,
    tag_bottles_in_baskets,
)

# 复用原 pipeline 的运行时/取帧/工具
load_runtime = _PL.load_runtime
read_live_pose = _PL.read_live_pose
grab_live_frame = _PL.grab_live_frame

# 常驻进程里复用 DDS PoseReader：原版每次 grab_frame_with_pose 新建 participant
# 要等 0.8s；常驻模式只付一次。
_POSE_READER = None


def grab_frame_with_pose(serial="254122304597", warmup=12, max_drift_deg=0.5,
                         max_tries=4, pose_reader=None):
    global _POSE_READER
    pr = pose_reader
    if pr is None:
        if _POSE_READER is None:
            _POSE_READER = _PL.PoseReader()
        pr = _POSE_READER
    try:
        return _PL.grab_frame_with_pose(serial=serial, warmup=warmup,
                                        max_drift_deg=max_drift_deg, max_tries=max_tries,
                                        pose_reader=pr)
    except Exception:
        # DDS 订阅失效（机器人重启/网络抖动）时丢弃缓存，下次重新建
        _POSE_READER = None
        raise
robust_table_z = _PL.robust_table_z
check_tcp = _PL.check_tcp
K_D455 = _PL.K_D455
URDF_YOLO = _PL.URDF_YOLO

_YOLO_CACHE = {}


def get_yolo(weights: str):
    """进程内缓存 YOLO 实例。"""
    model = _YOLO_CACHE.get(weights)
    if model is None:
        from ultralytics import YOLO
        model = YOLO(weights)
        _YOLO_CACHE[weights] = model
    return model


def _infer_options():
    opts = {}
    if os.environ.get("ATOM_YOLO_HALF"):
        opts["half"] = True
    if os.environ.get("ATOM_YOLO_IMGSZ"):
        opts["imgsz"] = int(os.environ["ATOM_YOLO_IMGSZ"])
    if os.environ.get("ATOM_YOLO_DEVICE"):
        opts["device"] = os.environ["ATOM_YOLO_DEVICE"]
    return opts


# ---------------------------------------------------------------------------
# 1. 桌面平面 RANSAC（向量化）
# ---------------------------------------------------------------------------
def fit_table_plane_ransac_fast(
    depth_m: np.ndarray,
    intr,
    roi_frac=(0.12, 0.88, 0.22, 0.92),
    z_range_m=(0.40, 1.80),
    iters: int = 300,
    thresh_m: float = 0.012,
    seed: int = 42,
) -> Optional[TablePlane]:
    H, W = depth_m.shape
    x0, x1 = int(W * roi_frac[0]), int(W * roi_frac[1])
    y0, y1 = int(H * roi_frac[2]), int(H * roi_frac[3])
    step = max(2, min(H, W) // 120)
    ys, xs = np.mgrid[y0:y1:step, x0:x1:step]
    zs = depth_m[ys, xs]
    mask = (zs > z_range_m[0]) & (zs < z_range_m[1]) & np.isfinite(zs)
    if int(mask.sum()) < 80:
        return None
    u = xs[mask].astype(np.float64)
    v = ys[mask].astype(np.float64)
    z = zs[mask].astype(np.float64)
    pts = np.stack([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z], axis=1)

    rng = np.random.default_rng(seed)
    n_pts = len(pts)
    # 保持与旧版完全相同的 RNG 调用顺序（逐次 choice），这样候选平面集一致；
    # 只把"候选评估"批量化为一次矩阵乘，不再 300 次逐候选扫全点云。
    normals = []
    ds = []
    for _ in range(int(iters)):
        i0, i1, i2 = rng.choice(n_pts, 3, replace=False)
        p0_, p1_, p2_ = pts[i0], pts[i1], pts[i2]
        normal_ = np.cross(p1_ - p0_, p2_ - p0_)
        norm_ = float(np.linalg.norm(normal_))
        if norm_ < 1e-6:
            continue
        normal_ /= norm_
        if normal_[2] > 0.0:
            normal_ = -normal_
        if normal_[1] > -0.35:
            continue
        normals.append(normal_)
        ds.append(-float(np.dot(normal_, p0_)))
    if not normals:
        return None
    normal = np.asarray(normals, dtype=np.float64)
    d = np.asarray(ds, dtype=np.float64)

    best_cnt = -1
    best_inliers = None
    thresh = float(thresh_m)
    for s in range(0, len(normal), 64):
        nb = normal[s:s + 64]
        db = d[s:s + 64]
        dist = np.abs(pts @ nb.T + db[None, :])
        cnt = (dist < thresh).sum(axis=0)
        j = int(np.argmax(cnt))
        if cnt[j] > best_cnt:
            best_cnt = int(cnt[j])
            best_inliers = dist[:, j] < thresh

    if best_inliers is None or best_cnt < 50:
        return None
    in_pts = pts[best_inliers]
    centroid = in_pts.mean(axis=0)
    _, _, vh = np.linalg.svd(in_pts - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] > 0.0:
        normal = -normal
    if normal[1] > -0.35:
        return None
    d = -float(np.dot(normal, centroid))
    rmse_mm = float(np.sqrt(np.mean((in_pts @ normal + d) ** 2)) * 1000.0)
    return TablePlane(
        normal_cam=normal,
        d_cam=d,
        centroid_cam=centroid,
        inlier_ratio=round(best_cnt / float(n_pts), 4),
        rmse_mm=round(rmse_mm, 2),
    )


# ---------------------------------------------------------------------------
# 2. 瓶轴圆拟合（向量化）
# ---------------------------------------------------------------------------
def _fit_circle(P: np.ndarray):
    """Kasa 代数圆拟合（与 pipeline._fit 的 lstsq 解等价，用于精修）。"""
    A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
    b = -(P[:, 0] ** 2 + P[:, 1] ** 2)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    D_, E_, F_ = sol
    cx_, cy_ = -D_ / 2.0, -E_ / 2.0
    return np.array([cx_, cy_]), float(np.sqrt(max(cx_ * cx_ + cy_ * cy_ - F_, 1e-9)))


def _circles_from_triplets(T: np.ndarray):
    """三点外接圆（Kasa 对 3 点的闭式解）。T: (M,3,2)。"""
    ax, ay = T[:, 0, 0], T[:, 0, 1]
    bx, by = T[:, 1, 0], T[:, 1, 1]
    cx, cy = T[:, 2, 0], T[:, 2, 1]
    dd = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    valid = np.abs(dd) > 1e-12
    ux = np.zeros_like(dd)
    uy = np.zeros_like(dd)
    ux[valid] = ((ax[valid] ** 2 + ay[valid] ** 2) * (by[valid] - cy[valid]) +
                 (bx[valid] ** 2 + by[valid] ** 2) * (cy[valid] - ay[valid]) +
                 (cx[valid] ** 2 + cy[valid] ** 2) * (ay[valid] - by[valid])) / dd[valid]
    uy[valid] = ((ax[valid] ** 2 + ay[valid] ** 2) * (cx[valid] - bx[valid]) +
                 (bx[valid] ** 2 + by[valid] ** 2) * (ax[valid] - cx[valid]) +
                 (cx[valid] ** 2 + cy[valid] ** 2) * (bx[valid] - ax[valid])) / dd[valid]
    r = np.hypot(ax - ux, ay - uy)
    return np.stack([ux, uy], axis=1), r, valid


def fit_bottle_axis_fast(depth_m, intr, T_bc, bbox, table_z_mm, ransac_iters=300, tol_mm=2.5):
    H, W = depth_m.shape
    x1, y1, x2, y2 = [int(v) for v in bbox]
    x1, x2 = max(0, x1 - 3), min(W - 1, x2 + 3)
    y1, y2 = max(0, y1 - 3), min(H - 1, y2 + 3)
    roi = depth_m[y1:y2, x1:x2]
    vv, uu = np.mgrid[y1:y2, x1:x2]
    m = (roi > 0.20) & (roi < 1.30) & np.isfinite(roi)
    if m.sum() < 30:
        return None
    z = roi[m].astype(np.float64)
    u = uu[m].astype(np.float64)
    v = vv[m].astype(np.float64)
    Pc = np.stack([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z], axis=1)
    Pb = (T_bc[:3, :3] @ Pc.T).T + T_bc[:3, 3]
    Pb *= 1000.0
    keep = Pb[:, 2] > (table_z_mm + 25.0)
    Pb = Pb[keep]
    if len(Pb) < 25:
        return None
    zmed = float(np.median(Pb[:, 2]))
    Pn = Pb[np.abs(Pb[:, 2] - zmed) < 90.0]
    if len(Pn) >= 25:
        Pb = Pn

    rng = np.random.default_rng(1)
    n_pts = len(Pb)
    # 与旧版相同的逐次 choice 顺序；三点外接圆与 Kasa/lstsq 对 3 点等价。
    triplets = np.empty((int(ransac_iters), 3, 2), dtype=np.float64)
    for i in range(int(ransac_iters)):
        i0, i1, i2 = rng.choice(n_pts, 3, replace=False)
        triplets[i, 0] = Pb[i0, :2]
        triplets[i, 1] = Pb[i1, :2]
        triplets[i, 2] = Pb[i2, :2]
    centers, radii, valid = _circles_from_triplets(triplets)
    good = valid & (radii > 5.0) & (radii < 100.0)
    centers = centers[good]
    radii = radii[good]
    if len(centers) == 0:
        return None
    xy = Pb[:, :2]
    best_cnt = -1
    best_i = -1
    for s in range(0, len(centers), 64):
        c = centers[s:s + 64]
        r = radii[s:s + 64]
        dist = np.abs(np.linalg.norm(xy[None, :, :] - c[:, None, :], axis=2) - r[:, None])
        cnt = (dist < tol_mm).sum(axis=1)
        j = int(np.argmax(cnt))
        if cnt[j] > best_cnt:
            best_cnt = int(cnt[j])
            best_i = s + j
    c = centers[best_i]
    r = float(radii[best_i])
    d = np.abs(np.linalg.norm(xy - c, axis=1) - r)
    inl = d < tol_mm
    ninl = int(inl.sum())
    # 精修（与原版一致：内点重新 lstsq，再重算内点）
    if ninl >= 10:
        c, r = _fit_circle(Pb[inl])
        d = np.abs(np.linalg.norm(Pb[:, :2] - c, axis=1) - r)
        inl = d < tol_mm
        ninl = int(inl.sum())
    P = Pb[inl] if ninl >= 10 else Pb
    return {
        "axis_xy": [float(c[0]), float(c[1])],
        "radius_mm": float(r),
        "z_low": float(np.percentile(P[:, 2], 2)),
        "z_high": float(np.percentile(P[:, 2], 98)),
        "inlier_ratio": float(ninl) / max(1, len(Pb)),
    }


# ---------------------------------------------------------------------------
# 3. 检测 + 定位（与 pipeline.detect_and_locate 同签名）
# ---------------------------------------------------------------------------
def detect_and_locate(image_bgr, depth_m, intr, calib, waist, head, conf=0.30, weights=URDF_YOLO):
    model = get_yolo(weights)
    plane = fit_table_plane_ransac_fast(depth_m, intr)

    if plane is not None and calib is not None:
        p_base = calib.cam_point_to_base_mm(
            plane.centroid_cam, waist_q_deg=waist, head_yaw_deg=head[0], head_pitch_deg=head[1])
        plane.z_base_mm = round(float(p_base[2]), 1)

    opts = _infer_options()
    if os.environ.get("ATOM_YOLO_INFER_MODE"):
        import torch
        with torch.inference_mode():
            res = model(image_bgr, conf=conf, verbose=False, **opts)[0]
    else:
        res = model(image_bgr, conf=conf, verbose=False, **opts)[0]
    dets = []
    for b in res.boxes:
        dets.append({
            "cls": model.names[int(b.cls)],
            "conf": float(b.conf),
            "bbox": [int(v) for v in b.xyxy[0]],
        })

    objects = []
    for d in dets:
        x1, y1, x2, y2 = d["bbox"]
        cam_xyz, src = robust_bbox_3d_cam((x1, y1, x2, y2), d["cls"], depth_m, intr, plane=plane)
        base_mm = None
        if cam_xyz is not None and calib is not None:
            base_mm = calib.cam_point_to_base_mm(
                cam_xyz, waist_q_deg=waist, head_yaw_deg=head[0], head_pitch_deg=head[1])
        objects.append({
            "cls": d["cls"], "conf": d["conf"], "bbox": d["bbox"],
            "cam_xyz_m": None if cam_xyz is None else [round(float(v), 4) for v in cam_xyz],
            "base_xyz_mm": None if base_mm is None else [round(float(v), 1) for v in base_mm],
            "depth_source": src,
        })

    if calib is not None and depth_m is not None and plane is not None:
        T_bc = calib.get_T_base_cam(waist, head[0], head[1])
        for o in objects:
            if "bottle" not in o["cls"]:
                continue
            fit = fit_bottle_axis_fast(depth_m, intr, T_bc, o["bbox"], plane.z_base_mm)
            if fit is None:
                continue
            z_mid = 0.5 * (fit["z_low"] + fit["z_high"])
            o["axis_fit"] = {
                "axis_xy": [round(fit["axis_xy"][0], 1), round(fit["axis_xy"][1], 1)],
                "radius_mm": round(fit["radius_mm"], 1),
                "z_low": round(fit["z_low"], 1), "z_high": round(fit["z_high"], 1),
                "inlier_ratio": round(fit["inlier_ratio"], 2),
            }
            if o["base_xyz_mm"] is not None:
                o["roi_xyz_mm"] = list(o["base_xyz_mm"])
            o["base_xyz_mm"] = [round(fit["axis_xy"][0], 1),
                                round(fit["axis_xy"][1], 1),
                                round(z_mid, 1)]
            o["depth_source"] = "cylinder_fit"

    objs_for_tag = []
    for o in objects:
        x1, y1, x2, y2 = o["bbox"]
        objs_for_tag.append(DetectedObject(
            cls_name=o["cls"], conf=o["conf"],
            bbox_xyxy=tuple(o["bbox"]), uv=((x1 + x2) // 2, (y1 + y2) // 2),
            cam_xyz_m=None if o["cam_xyz_m"] is None else np.array(o["cam_xyz_m"]),
            base_xyz_mm=None if o["base_xyz_mm"] is None else np.array(o["base_xyz_mm"])))
    tag_bottles_in_baskets(objs_for_tag)
    for o, t in zip(objects, objs_for_tag):
        o["in_basket"] = t.in_basket
    return objects, plane
