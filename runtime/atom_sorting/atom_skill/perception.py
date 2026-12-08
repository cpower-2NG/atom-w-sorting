# -*- coding: utf-8 -*-
"""视觉感知与 3D 定位模块 (D455 / D405 / web_studio6 兼容)。

核心能力：
1. 自动按设备型号枚举头部 D455（不硬编码序列号，换机零修改），动态读取 RealSense 出厂 EEPROM 内参；
2. 同时支持 `web_studio` 非侵入模式（当 8899 服务正在运行时，直接读取其 /status 与 /stream）；
3. RANSAC 桌面平面拟合 + SVD 精修，输出桌面法向量、平面高度与拟合残差；
4. 稳健 3D 反投影：内缩 ROI 分位深度 + 深度空洞时自动回退到「像素射线与 RANSAC 桌面交点」，
   彻底解决反光透明饮料瓶与镂空篮底出现 `xyz: null` 的问题；
5. 自动过滤已落在篮子里的瓶子，避免重复抓取；
6. 坐标变换支持两种模式：
   - 固定观察头姿模式（推荐）：直接乘 `T_base_cam`；
   - 动头/转腰补偿模式：若标定文件包含 `T_head_pitch_cam`，自动按当前 `waist_q, head_q` 联动计算。
"""

from __future__ import annotations

import json
import math
import os
import urllib.request
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .kinematics import AtomKinematics, make_se3, rpy_deg_to_rot


@dataclass
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    depth_scale: float = 0.001
    serial: str = ""
    model: str = "D455"


@dataclass
class TablePlane:
    """相机坐标系下的桌面平面方程 n^T p + d = 0（法向量 n 指向相机，即 n_z < 0）。"""

    normal_cam: np.ndarray
    d_cam: float
    centroid_cam: np.ndarray
    inlier_ratio: float
    rmse_mm: float
    z_base_mm: Optional[float] = None  # 若已加载 T_base_cam，换算到基坐标系下的桌面高度 (mm)


@dataclass
class DetectedObject:
    cls_name: str
    conf: float
    bbox_xyxy: Tuple[int, int, int, int]
    uv: Tuple[int, int]
    cam_xyz_m: Optional[np.ndarray] = None
    base_xyz_mm: Optional[np.ndarray] = None
    height_above_table_mm: Optional[float] = None
    depth_source: str = "none"  # "roi_depth" | "plane_ray" | "web_studio" | "none"
    in_basket: Optional[str] = None  # 若瓶子已位于某篮子内，填篮子类名


@dataclass
class SceneSnapshot:
    timestamp: float
    objects: List[DetectedObject] = field(default_factory=list)
    table_plane: Optional[TablePlane] = None
    intrinsics: Optional[CameraIntrinsics] = None
    source: str = "unknown"

    def bottles(self, exclude_in_basket: bool = True) -> List[DetectedObject]:
        out = [o for o in self.objects if "bottle" in o.cls_name]
        if exclude_in_basket:
            out = [o for o in out if o.in_basket is None]
        return out

    def baskets(self) -> Dict[str, DetectedObject]:
        res: Dict[str, DetectedObject] = {}
        for o in self.objects:
            if "basket" in o.cls_name:
                if o.cls_name not in res or o.conf > res[o.cls_name].conf:
                    res[o.cls_name] = o
        return res


# ---------------------------------------------------------------------------
# 核心几何算法：RANSAC 桌面平面、稳健深度反投影、射线求交、篮内过滤
# ---------------------------------------------------------------------------

def fit_table_plane_ransac(
    depth_m: np.ndarray,
    intr: CameraIntrinsics,
    roi_frac: Tuple[float, float, float, float] = (0.12, 0.88, 0.22, 0.92),
    z_range_m: Tuple[float, float] = (0.40, 1.80),
    iters: int = 300,
    thresh_m: float = 0.012,
    seed: int = 42,
) -> Optional[TablePlane]:
    """在深度图桌面感兴趣区域内做 RANSAC 平面拟合 + 内点 SVD 精修。"""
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
    best_inliers = None
    best_cnt = 0

    for _ in range(iters):
        idx = rng.choice(n_pts, 3, replace=False)
        p0, p1, p2 = pts[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = float(np.linalg.norm(normal))
        if norm < 1e-6:
            continue
        normal /= norm
        if normal[2] > 0.0:
            normal = -normal
        # 水平桌面法向约束：D455 俯视水平桌面时，指向相机的法向量在图像上方 (-Y) 必有明显分量
        # 可避免镜头平视或场景杂乱时误拟合前方竖直墙面/纸箱堆
        if normal[1] > -0.35:
            continue
        d = -float(np.dot(normal, p0))
        inliers = np.abs(pts @ normal + d) < thresh_m
        cnt = int(inliers.sum())
        if cnt > best_cnt:
            best_cnt = cnt
            best_inliers = inliers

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


def ray_intersect_plane(
    u: float,
    v: float,
    intr: CameraIntrinsics,
    plane: TablePlane,
    height_offset_m: float = 0.0,
) -> Optional[np.ndarray]:
    """像素 (u, v) 射线与桌面（或距桌面 height_offset_m 的平行平面）求交，返回相机系 3D 点 (m)。"""
    ray = np.array([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0], dtype=np.float64)
    denom = float(np.dot(plane.normal_cam, ray))
    if abs(denom) < 1e-6:
        return None
    # 平行平面: n^T p + d = height_offset_m => n^T (t * ray) = height_offset_m - d
    t = (height_offset_m - plane.d_cam) / denom
    if t <= 0.15 or t > 3.5:
        return None
    return ray * t


def robust_bbox_3d_cam(
    bbox_xyxy: Sequence[int],
    cls_name: str,
    depth_m: np.ndarray,
    intr: CameraIntrinsics,
    plane: Optional[TablePlane] = None,
    z_range_m: Tuple[float, float] = (0.25, 2.20),
) -> Tuple[Optional[np.ndarray], str]:
    """从检测框稳健提取目标 3D 坐标 (相机系, m)，空洞自动用桌面射线求交兜底。

    策略：
    1. 取检测框中心 50% 内缩区域（避开背景边缘）；
    2. 过滤无效/超量程深度，瓶类取 35 分位（偏向瓶身前表面，抗背景穿透），篮子类取中位数；
    3. 若内缩区域深度全空，放宽到完整检测框的 20~80% 区域再试；
    4. 若仍为空且已拟合桌面平面，用像素射线与桌面（瓶子抬高 0.07m，篮子抬高 0.03m）求交兜底。
    """
    H, W = depth_m.shape
    x1, y1, x2, y2 = [int(v) for v in bbox_xyxy]
    x1, x2 = max(0, min(W - 1, x1)), max(1, min(W, x2))
    y1, y2 = max(0, min(H - 1, y1)), max(1, min(H, y2))
    u = 0.5 * (x1 + x2)
    v = 0.5 * (y1 + y2)

    is_bottle = "bottle" in cls_name
    pct = 35 if is_bottle else 50

    for pad in (0.25, 0.10):
        dx = int((x2 - x1) * pad)
        dy = int((y2 - y1) * pad)
        rx1, rx2 = max(0, x1 + dx), max(x1 + dx + 1, x2 - dx)
        ry1, ry2 = max(0, y1 + dy), max(y1 + dy + 1, y2 - dy)
        roi = depth_m[ry1:ry2, rx1:rx2]
        good = roi[(roi > z_range_m[0]) & (roi < z_range_m[1]) & np.isfinite(roi)]
        if good.size >= 8:
            z = float(np.percentile(good, pct))
            X = (u - intr.cx) * z / intr.fx
            Y = (v - intr.cy) * z / intr.fy
            return np.array([X, Y, z], dtype=np.float64), "roi_depth"

    if plane is not None:
        h_prior = 0.075 if is_bottle else 0.030
        p = ray_intersect_plane(u, v, intr, plane, height_offset_m=h_prior)
        if p is not None:
            return p, "plane_ray"

    return None, "none"


def tag_bottles_in_baskets(objects: List[DetectedObject], shrink_px: int = 8) -> None:
    """标记中心点已经位于任意篮子 2D 框内的瓶子，防止重复抓取已分拣目标。"""
    baskets = [o for o in objects if "basket" in o.cls_name]
    for o in objects:
        if "bottle" not in o.cls_name:
            continue
        u, v = o.uv
        o.in_basket = None
        for b in baskets:
            bx1, by1, bx2, by2 = b.bbox_xyxy
            if (bx1 + shrink_px) <= u <= (bx2 - shrink_px) and (by1 + shrink_px) <= v <= (by2 - shrink_px):
                o.in_basket = b.cls_name
                break


# ---------------------------------------------------------------------------
# 相机外参管理：固定头姿 T_base_cam & 动头解耦 T_head_pitch_cam
# ---------------------------------------------------------------------------

class CameraExtrinsics:
    """管理相机光学系到机器人 waist_pitch_Link 基坐标系的刚体变换。"""

    def __init__(self, calib_dict: dict) -> None:
        self.calibrated = bool(calib_dict.get("calibrated", False))
        self.obs_pose = calib_dict.get("observation_pose", {})
        self.T_base_cam = np.array(calib_dict["T_base_cam"], dtype=np.float64)
        thc = calib_dict.get("T_head_pitch_cam")
        self.T_head_pitch_cam = np.array(thc, dtype=np.float64) if thc is not None else None
        fo = calib_dict.get("fine_offset", {})
        self.T_fine = make_se3(
            fo.get("xyz_m", [0.0, 0.0, 0.0]),
            rpy_deg_to_rot(*fo.get("rpy_deg", [0.0, 0.0, 0.0])),
        )
        self.rmse_mm = calib_dict.get("rmse_mm")

    def get_T_base_cam(
        self,
        waist_q_deg: Optional[float] = None,
        head_yaw_deg: Optional[float] = None,
        head_pitch_deg: Optional[float] = None,
    ) -> np.ndarray:
        """获取当前 T_base_cam；若提供动头关节角且已解耦 T_head_pitch_cam，则动态计算。"""
        if (
            self.T_head_pitch_cam is not None
            and waist_q_deg is not None
            and head_yaw_deg is not None
            and head_pitch_deg is not None
        ):
            T_bh = AtomKinematics.fk_head_pitch_se3(
                waist_q_rad=math.radians(waist_q_deg),
                head_yaw_rad=math.radians(head_yaw_deg),
                head_pitch_rad=math.radians(head_pitch_deg),
            )
            return self.T_fine @ T_bh @ self.T_head_pitch_cam
        return self.T_fine @ self.T_base_cam

    def cam_point_to_base_mm(
        self,
        cam_xyz_m: Sequence[float],
        waist_q_deg: Optional[float] = None,
        head_yaw_deg: Optional[float] = None,
        head_pitch_deg: Optional[float] = None,
    ) -> np.ndarray:
        """相机系 3D 点 (m) -> waist_pitch_Link 基坐标系 3D 点 (mm)。"""
        T = self.get_T_base_cam(waist_q_deg, head_yaw_deg, head_pitch_deg)
        p_h = np.array([float(cam_xyz_m[0]), float(cam_xyz_m[1]), float(cam_xyz_m[2]), 1.0], dtype=np.float64)
        p_b = (T @ p_h)[:3]
        return p_b * 1000.0


# ---------------------------------------------------------------------------
# 统一感知器：离线帧 / RealSense D455 直接读取 / web_studio6 非侵入读取
# ---------------------------------------------------------------------------

class PerceptionPipeline:
    """统一桌面瓶子+篮子 3D 感知管线。"""

    def __init__(
        self,
        cfg: dict,
        calib: Optional[CameraExtrinsics] = None,
        yolo_model=None,
    ) -> None:
        self.cfg = cfg.get("perception", {})
        self.calib = calib
        self._yolo = yolo_model
        self._pipe = None
        self._align = None
        self._intr: Optional[CameraIntrinsics] = None

    def _ensure_yolo(self):
        if self._yolo is None:
            from ultralytics import YOLO
            w_path = os.path.expanduser(self.cfg.get("yolo_weights", "~/vision_test/models/best_atomw_v3.pt"))
            self._yolo = YOLO(w_path)
        return self._yolo

    @staticmethod
    def find_realsense_serial(model_keyword: str = "D455") -> Optional[str]:
        import pyrealsense2 as rs
        ctx = rs.context()
        for dev in ctx.query_devices():
            name = dev.get_info(rs.camera_info.name)
            if model_keyword.upper() in name.upper():
                return dev.get_info(rs.camera_info.serial_number)
        return None

    def open_realsense(self) -> CameraIntrinsics:
        import pyrealsense2 as rs
        serial = self.cfg.get("head_d455_serial") or self.find_realsense_serial("D455")
        if not serial:
            raise RuntimeError("No Intel RealSense D455 device found.")
        w, h, fps = [int(v) for v in self.cfg.get("head_d455_res", [1280, 720, 30])]
        pipe = rs.pipeline()
        rcfg = rs.config()
        rcfg.enable_device(serial)
        rcfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        rcfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        prof = pipe.start(rcfg)
        self._pipe = pipe
        self._align = rs.align(rs.stream.color)
        # 预热自动曝光
        for _ in range(15):
            fs = self._align.process(pipe.wait_for_frames(4000))
        c = fs.get_color_frame()
        intr_rs = c.profile.as_video_stream_profile().get_intrinsics()
        scale = prof.get_device().first_depth_sensor().get_depth_scale()
        self._intr = CameraIntrinsics(
            fx=float(intr_rs.fx),
            fy=float(intr_rs.fy),
            cx=float(intr_rs.ppx),
            cy=float(intr_rs.ppy),
            width=w,
            height=h,
            depth_scale=float(scale),
            serial=serial,
            model="D455",
        )
        return self._intr

    def close(self) -> None:
        if self._pipe is not None:
            try:
                self._pipe.stop()
            except Exception:
                pass
            self._pipe = None

    def grab_rgbd(self) -> Tuple[np.ndarray, np.ndarray, CameraIntrinsics]:
        if self._pipe is None:
            self.open_realsense()
        assert self._pipe is not None and self._align is not None and self._intr is not None
        fs = self._align.process(self._pipe.wait_for_frames(4000))
        c = fs.get_color_frame()
        d = fs.get_depth_frame()
        rgb = np.asanyarray(c.get_data()).copy()
        depth_m = np.asanyarray(d.get_data()).astype(np.float32) * self._intr.depth_scale
        return rgb, depth_m, self._intr

    def process_rgbd_frame(
        self,
        rgb_bgr: np.ndarray,
        depth_m: np.ndarray,
        intr: CameraIntrinsics,
        detections_override: Optional[List[Dict]] = None,
        waist_q_deg: Optional[float] = None,
        head_yaw_deg: Optional[float] = None,
        head_pitch_deg: Optional[float] = None,
    ) -> SceneSnapshot:
        """对任意一帧对齐后的 RGB + Depth (m) 执行 RANSAC 桌面拟合 + YOLO + 稳健 3D 定位。"""
        import time

        plane = fit_table_plane_ransac(depth_m, intr)
        if plane is not None and self.calib is not None:
            p_base = self.calib.cam_point_to_base_mm(plane.centroid_cam, waist_q_deg, head_yaw_deg, head_pitch_deg)
            plane.z_base_mm = round(float(p_base[2]), 1)

        raw_dets: List[Dict] = []
        if detections_override is not None:
            raw_dets = detections_override
        else:
            model = self._ensure_yolo()
            conf_th = float(self.cfg.get("yolo_conf", 0.30))
            res = model(rgb_bgr, conf=conf_th, verbose=False)[0]
            for b in res.boxes:
                raw_dets.append({
                    "cls": model.names[int(b.cls)],
                    "conf": float(b.conf),
                    "bbox": [int(v) for v in b.xyxy[0]],
                })

        objs: List[DetectedObject] = []
        for d in raw_dets:
            x1, y1, x2, y2 = [int(v) for v in d["bbox"]]
            u, v = (x1 + x2) // 2, (y1 + y2) // 2
            cam_xyz, src = robust_bbox_3d_cam((x1, y1, x2, y2), d["cls"], depth_m, intr, plane=plane)
            base_mm = None
            h_table = None
            if cam_xyz is not None:
                if self.calib is not None:
                    base_mm = self.calib.cam_point_to_base_mm(cam_xyz, waist_q_deg, head_yaw_deg, head_pitch_deg)
                if plane is not None:
                    h_table = round(float((np.dot(plane.normal_cam, cam_xyz) + plane.d_cam) * 1000.0), 1)
            objs.append(DetectedObject(
                cls_name=str(d["cls"]),
                conf=float(d["conf"]),
                bbox_xyxy=(x1, y1, x2, y2),
                uv=(u, v),
                cam_xyz_m=cam_xyz,
                base_xyz_mm=base_mm,
                height_above_table_mm=h_table,
                depth_source=src,
            ))

        tag_bottles_in_baskets(objs)
        return SceneSnapshot(
            timestamp=time.time(),
            objects=objs,
            table_plane=plane,
            intrinsics=intr,
            source="rgbd",
        )

    def fetch_from_web_studio(
        self,
        url: Optional[str] = None,
        waist_q_deg: Optional[float] = None,
        head_yaw_deg: Optional[float] = None,
        head_pitch_deg: Optional[float] = None,
        timeout_s: float = 2.0,
    ) -> SceneSnapshot:
        """非侵入式读取本机正在运行的 web_studio6 (/status) 检测结果。"""
        import time

        base_url = (url or self.cfg.get("web_studio_url", "http://127.0.0.1:8899")).rstrip("/")
        with urllib.request.urlopen(f"{base_url}/status", timeout=timeout_s) as resp:
            data = json.loads(resp.read().decode("utf-8"))

        objs: List[DetectedObject] = []
        for det in data.get("dets", []):
            x1, y1, x2, y2 = [int(v) for v in det["box"]]
            u, v = int(det.get("px", (x1 + x2) // 2)), int(det.get("py", (y1 + y2) // 2))
            xyz = det.get("xyz")
            cam_xyz = np.array(xyz, dtype=np.float64) if xyz is not None else None
            base_mm = None
            if cam_xyz is not None and self.calib is not None:
                base_mm = self.calib.cam_point_to_base_mm(cam_xyz, waist_q_deg, head_yaw_deg, head_pitch_deg)
            objs.append(DetectedObject(
                cls_name=str(det["cls"]),
                conf=float(det["conf"]),
                bbox_xyxy=(x1, y1, x2, y2),
                uv=(u, v),
                cam_xyz_m=cam_xyz,
                base_xyz_mm=base_mm,
                depth_source="web_studio" if cam_xyz is not None else "none",
            ))

        tag_bottles_in_baskets(objs)
        return SceneSnapshot(timestamp=time.time(), objects=objs, source="web_studio")
