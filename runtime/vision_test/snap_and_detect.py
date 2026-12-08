# -*- coding: utf-8 -*-
"""Read-only camera snapshot (D455 + 2x D405 + DECXIN) + RANSAC table plane + YOLO v3 check.
Does NOT touch DDS or any robot actuator.
"""
import os, sys, time, json
import numpy as np
import cv2
import pyrealsense2 as rs

OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True)


def fit_table_plane_ransac(depth_m, fx, fy, cx, cy, roi_frac=(0.15, 0.85, 0.25, 0.90), iters=300, thresh=0.012):
    H, W = depth_m.shape
    x0, x1 = int(W * roi_frac[0]), int(W * roi_frac[1])
    y0, y1 = int(H * roi_frac[2]), int(H * roi_frac[3])
    step = 6
    ys, xs = np.mgrid[y0:y1:step, x0:x1:step]
    zs = depth_m[ys, xs]
    m = (zs > 0.45) & (zs < 1.60)
    if m.sum() < 100:
        return None
    u, v, z = xs[m].astype(np.float64), ys[m].astype(np.float64), zs[m].astype(np.float64)
    pts = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
    rng = np.random.default_rng(42)
    best_inliers = None
    best_cnt = 0
    n_pts = len(pts)
    for _ in range(iters):
        idx = rng.choice(n_pts, 3, replace=False)
        p0, p1, p2 = pts[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal /= norm
        # Ensure normal points toward camera (negative z component)
        if normal[2] > 0:
            normal = -normal
        d = -np.dot(normal, p0)
        dist = np.abs(pts @ normal + d)
        inliers = dist < thresh
        cnt = int(inliers.sum())
        if cnt > best_cnt:
            best_cnt = cnt
            best_inliers = inliers
    if best_inliers is None or best_cnt < 50:
        return None
    # Refine with SVD on inliers
    in_pts = pts[best_inliers]
    centroid = in_pts.mean(axis=0)
    _, _, vh = np.linalg.svd(in_pts - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] > 0:
        normal = -normal
    d = -float(np.dot(normal, centroid))
    residual_mm = float(np.sqrt(np.mean((in_pts @ normal + d) ** 2)) * 1000.0)
    return {
        "normal": [round(float(x), 5) for x in normal],
        "d": round(d, 5),
        "centroid_m": [round(float(x), 4) for x in centroid],
        "inlier_ratio": round(best_cnt / float(n_pts), 3),
        "rmse_mm": round(residual_mm, 2),
    }


ctx = rs.context()
meta = []
for dev in ctx.query_devices():
    sn = dev.get_info(rs.camera_info.serial_number)
    name = dev.get_info(rs.camera_info.name)
    is_d455 = "D455" in name
    w, h, fps = (1280, 720, 30) if is_d455 else (640, 480, 15)
    pipe = rs.pipeline(ctx)
    cfg = rs.config()
    cfg.enable_device(sn)
    cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
    cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
    try:
        prof = pipe.start(cfg)
        align = rs.align(rs.stream.color)
        for _ in range(15):
            fs = align.process(pipe.wait_for_frames(4000))
        c = fs.get_color_frame()
        d = fs.get_depth_frame()
        rgb = np.asanyarray(c.get_data()).copy()
        d_raw = np.asanyarray(d.get_data()).copy()
        scale = prof.get_device().first_depth_sensor().get_depth_scale()
        intr = c.profile.as_video_stream_profile().get_intrinsics()
        prefix = "d455" if is_d455 else "d405"
        tag = f"{prefix}_{sn}"
        cv2.imwrite(os.path.join(OUT, f"{tag}_rgb.jpg"), rgb, [cv2.IMWRITE_JPEG_QUALITY, 92])
        depth_m = d_raw.astype(np.float32) * scale
        np.save(os.path.join(OUT, f"{tag}_depth_m.npy"), depth_m)
        valid = depth_m[depth_m > 0]
        info = {
            "tag": tag, "name": name, "sn": sn, "res": [w, h], "fps": fps,
            "fx": round(intr.fx, 2), "fy": round(intr.fy, 2),
            "cx": round(intr.ppx, 2), "cy": round(intr.ppy, 2),
            "depth_scale": scale,
            "valid_pct": round(float((depth_m > 0).mean() * 100), 1),
            "median_m": round(float(np.median(valid)), 3) if len(valid) else 0.0,
        }
        meta.append(info)
        print("CAM:", json.dumps(info))
    except Exception as e:
        print(f"CAM ERR {name} {sn}: {e}")
    finally:
        try:
            pipe.stop()
        except Exception:
            pass
        time.sleep(0.3)

# Run RANSAC table plane + YOLO v3 on D455
d455_list = [m for m in meta if m["tag"].startswith("d455")]
det_out = []
plane = None
if d455_list:
    from ultralytics import YOLO
    d455 = d455_list[0]
    tag = d455["tag"]
    rgb = cv2.imread(os.path.join(OUT, f"{tag}_rgb.jpg"))
    dep = np.load(os.path.join(OUT, f"{tag}_depth_m.npy"))
    fx, fy, cx, cy = d455["fx"], d455["fy"], d455["cx"], d455["cy"]
    plane = fit_table_plane_ransac(dep, fx, fy, cx, cy)
    print("TABLE_PLANE:", json.dumps(plane))

    w_path = os.path.expanduser("~/vision_test/models/best_atomw_v3.pt")
    model = YOLO(w_path)
    t0 = time.time()
    res = model(rgb, conf=0.25, verbose=False)[0]
    dt_ms = (time.time() - t0) * 1000.0
    print(f"YOLO v3 infer: {dt_ms:.1f}ms, dets={len(res.boxes)}")
    vis = rgb.copy()
    COLORS = {
        "blue_basket": (255, 180, 0),
        "red_basket": (200, 80, 255),
        "green_bottle": (0, 220, 0),
        "orange_bottle": (0, 140, 255),
        "cola_bottle": (80, 80, 220),
    }
    for b in res.boxes:
        cls_name = model.names[int(b.cls)]
        conf = float(b.conf)
        x1, y1, x2, y2 = [int(v) for v in b.xyxy[0]]
        u, v = (x1 + x2) // 2, (y1 + y2) // 2
        rx1, rx2 = x1 + max(1, (x2 - x1) // 4), x2 - max(1, (x2 - x1) // 4)
        ry1, ry2 = y1 + max(1, (y2 - y1) // 4), y2 - max(1, (y2 - y1) // 4)
        roi_d = dep[max(0, ry1):max(1, ry2), max(0, rx1):max(1, rx2)]
        good = roi_d[(roi_d > 0.30) & (roi_d < 2.00)]
        # Use 35th percentile for bottles (closer surface/shoulder) and median for baskets
        z = float(np.percentile(good, 35 if "bottle" in cls_name else 50)) if len(good) else 0.0
        X = (u - cx) * z / fx
        Y = (v - cy) * z / fy
        h_above_table_mm = None
        if plane is not None and z > 0:
            n_vec = np.array(plane["normal"])
            h_above_table_mm = round(float((np.dot(n_vec, [X, Y, z]) + plane["d"]) * 1000.0), 1)
        item = {
            "cls": cls_name, "conf": round(conf, 3),
            "bbox": [x1, y1, x2, y2], "uv": [u, v],
            "cam_xyz_m": [round(X, 4), round(Y, 4), round(z, 4)],
            "height_above_table_mm": h_above_table_mm,
        }
        det_out.append(item)
        print(f"  {cls_name:15s} conf={conf:.2f} uv=({u:4d},{v:3d}) cam_xyz=({X:+.3f},{Y:+.3f},{z:.3f})m h_table={h_above_table_mm}mm")
        col = COLORS.get(cls_name, (0, 255, 255))
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        cv2.circle(vis, (u, v), 5, col, -1)
        txt = f"{cls_name} {conf:.2f} z={z:.2f}m h={h_above_table_mm}mm"
        cv2.putText(vis, txt, (x1, max(22, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
    cv2.imwrite(os.path.join(OUT, "d455_yolo_v3.jpg"), vis, [cv2.IMWRITE_JPEG_QUALITY, 92])

json.dump({"cameras": meta, "table_plane": plane, "detections": det_out}, open(os.path.join(OUT, "summary.json"), "w"), ensure_ascii=False, indent=2)
