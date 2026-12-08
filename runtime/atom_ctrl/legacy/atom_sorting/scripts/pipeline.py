# -*- coding: utf-8 -*-
"""ATOM-W 抓取管线整合：YOLO v3 + 手眼外参 + DLS-IK

流程
    RGB/Depth  ->  YOLO 检测  ->  深度反投影(相机系)
               ->  手眼外参(随腰/头实时)  ->  waist_pitch_Link 基座坐标
               ->  工作空间+桌面防撞校验  ->  DLS-IK  ->  7 关节目标角

安全
    本脚本 ALLOW_MOTION 硬编码为 False：
      - 只有 DDS DataReader，绝不创建 DataWriter
      - 不上使能、不切 FSM、不下发任何关节指令
      - 只输出"如果运动，会走哪里"的完整计划

用法
    python pipeline.py --image a.png --depth a_depth.png [--yolo] [--json]
    python pipeline.py --selfcheck            # 合成场景闭环数值自检
"""
from __future__ import annotations
import argparse
import json
import math
import os
import sys
import time

import numpy as np

ALLOW_MOTION = False          # 硬开关：永远保持 False，需人工改代码+二次确认才可动

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from atom_skill.kinematics import AtomKinematics
from atom_skill.perception import (
    CameraIntrinsics, CameraExtrinsics, DetectedObject,
    PerceptionPipeline, robust_bbox_3d_cam, fit_table_plane_ransac,
    tag_bottles_in_baskets,
)
from atom_skill.collision_volume import CollisionVolume

CFG_PATH = os.path.join(ROOT, "config", "robot_config.yaml")
CALIB_PATH = os.path.join(ROOT, "config", "calibration.yaml")
URDF_YOLO = os.environ.get("ATOM_YOLO", os.path.expanduser("~/vision_test/models/best_atomw_v3.pt"))

# D455 彩色内参（1280x720，手眼标定实测）
K_D455 = dict(fx=645.3289184570312, fy=644.9115600585938,
              cx=642.9515380859375, cy=357.75018310546875)


# ----------------------------------------------------------------------------
# 1. 只读状态（DDS DataReader，无 writer）
# ----------------------------------------------------------------------------
def read_live_pose(wait_s: float = 1.0):
    """只读读取 waist/head/双臂关节角。绝不创建 DataWriter。"""
    sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain Id="0"><General><Interfaces>'
        '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
        '</Interfaces><AllowMulticast>spdp</AllowMulticast><MaxMessageSize>65500B</MaxMessageSize>'
        '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.sub import DataReader
    from dobot_atom.msg import dds_

    dp = DomainParticipant(0)
    r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
    r_lo = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
    time.sleep(wait_s)
    ups = [s for s in r_up.take(64) if s]
    los = [s for s in r_lo.take(64) if s]
    if not ups:
        raise RuntimeError("未收到 rt/upper/state")
    up = ups[-1]
    lo = los[-1] if los else None
    R2D = 180.0 / math.pi
    q = [float(m.q) * R2D for m in up.motor_state[:17]]
    hips = [float(lo.motor_state[i].q) * R2D for i in range(3)] if lo else [0, 0, 0]
    return {
        "fsm_id": int(up.fsm_id),
        "waist_deg": q[0],
        "left_arm_deg": q[1:8],
        "right_arm_deg": q[8:15],
        "head_deg": q[15:17],
        "hips_q_deg": hips,
        "hips_height_mm": (0.300 * math.cos(math.radians(hips[0]))
                           + 0.400 * math.cos(math.radians(hips[0] + hips[1]))) * 1000.0,
    }


# ----------------------------------------------------------------------------
# 2. 感知：检测 + 3D
# ----------------------------------------------------------------------------
def load_runtime():
    import yaml
    from atom_skill.kinematics import AtomKinematics
    with open(CFG_PATH, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    with open(CALIB_PATH, "r", encoding="utf-8") as f:
        calib_dict = yaml.safe_load(f)
    kin = AtomKinematics.from_config(cfg)
    calib = CameraExtrinsics(calib_dict)
    perc = PerceptionPipeline(cfg, calib=calib)
    return cfg, calib_dict, kin, calib, perc


def robust_table_z(calib, waist, head, depth_m, intr, plane=None, cvol=None, table_box=None):
    """计算用于防撞校验的桌面高度（基座系 z，mm）。

    ★ 首选 table_box 的 z_top（同帧深度生成，2026-12-03 空间核查结论）：
        由 guardrail.table_box_from_depth 从本帧深度取 RANSAC 内点，
        z_top = 内点 z 中位数 + 3mm。
        实测与 80cm 实际桌面一致（root 471.4mm，高于实际地面 800.2mm），
        在瓶子处比真实桌面高 3.7mm —— 偏保守，安全。
        "桌面倾斜 2~2.7°"是外参俯仰残差(2.791°)的镜像，不是桌子真的斜，
        所以不要按平面外推，那会引入 12~18mm 假抬升。

    ★ 次选 cvol.table_z_base_mm：
        「基座原点沿法向投影到平面」的高度。跨外参极差 11mm，比质心稳，
        但实测比箱体顶低 24.9mm —— 拿它当桌面会让抓取高度系统性偏低 25mm，
        真机因此压上桌面。仅作兜底。

    ★ 不用 plane.z_base_mm：
        质心定义，跨外参极差 115mm，完全不可靠。

    返回 (tz, source)
    """
    if table_box is not None:
        return float(table_box[4]), "table_box(深度箱顶)"

    if cvol is not None and getattr(cvol, "table_z_base_mm", None) is not None:
        return float(cvol.table_z_base_mm), "cvol(原点投影，偏低约25mm)"

    if plane is not None:
        # 用平面方程在基座原点处求 z：沿法向把原点投影到平面上
        try:
            T = calib.get_T_base_cam(waist, head[0], head[1])
            n = T[:3, :3] @ plane.normal_cam          # 法向转到基座系
            c = T[:3, :3] @ plane.centroid_cam + T[:3, 3]
            # 平面过点 c、法向 n：n·(p - c) = 0 -> p_z 在 p_x=p_y=0 处的解
            if abs(n[2]) > 1e-6:
                z0 = c[2] - (n[0] * (0.0 - c[0]) + n[1] * (0.0 - c[1])) / n[2]
                return round(float(z0) * 1000.0, 1), "plane(原点投影)"
        except Exception:
            pass
        if plane.z_base_mm is not None:
            return float(plane.z_base_mm), "plane(质心)不可靠"

    return None, "无桌面"


def fit_bottle_axis(depth_m, intr, T_bc, bbox, table_z_mm, ransac_iters=300, tol_mm=2.5):
    """从检测框内点云拟合瓶子圆柱，返回真实轴心与上下边界。

    为什么需要：
        robust_bbox_3d_cam 给的是"框中心像素的深度"，落在瓶子朝向相机的
        前表面上，且 z 往往靠近瓶顶。直接拿去当抓取中心会有两个后果：
          - XY 偏出半径量级（实测 27mm），虎口对不准瓶轴
          - z 偏高，掌心停到瓶口上方（实测高出 13mm，导致握空）

    做法：
        框内有效深度 -> 基座系 -> 去掉桌面附近 -> RANSAC 圆拟合得到轴心与半径
        -> 用内点的 z 分位数给出瓶底/瓶顶
    """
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
    Pc = np.stack([(u - intr.cx) * z / intr.fx,
                   (v - intr.cy) * z / intr.fy, z], axis=1)
    Pb = (T_bc[:3, :3] @ Pc.T).T + T_bc[:3, 3]
    Pb *= 1000.0

    keep = Pb[:, 2] > (table_z_mm + 25.0)
    Pb = Pb[keep]
    if len(Pb) < 25:
        return None
    # 收窄到主簇，抑制背景
    zmed = float(np.median(Pb[:, 2]))
    Pn = Pb[np.abs(Pb[:, 2] - zmed) < 90.0]
    if len(Pn) >= 25:
        Pb = Pn

    def _fit(P):
        A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
        b = -(P[:, 0] ** 2 + P[:, 1] ** 2)
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
        D_, E_, F_ = sol
        cx_, cy_ = -D_ / 2.0, -E_ / 2.0
        return np.array([cx_, cy_]), float(np.sqrt(max(cx_ * cx_ + cy_ * cy_ - F_, 1e-9)))

    rng = np.random.default_rng(1)
    best = None
    for _ in range(ransac_iters):
        idx = rng.choice(len(Pb), 3, replace=False)
        try:
            c, r = _fit(Pb[idx])
        except Exception:
            continue
        if not (5.0 < r < 100.0):
            continue
        d = np.abs(np.linalg.norm(Pb[:, :2] - c, axis=1) - r)
        inl = d < tol_mm
        if best is None or int(inl.sum()) > best[0]:
            best = (int(inl.sum()), c, r, inl)
    if best is None:
        return None
    ninl, c, r, inl = best
    if ninl >= 10:
        c, r = _fit(Pb[inl])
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


def detect_and_locate(image_bgr, depth_m, intr, calib, waist, head, conf=0.30, weights=URDF_YOLO):
    """YOLO -> 相机系 3D -> 基座系 3D。返回 (objects, plane)"""
    from ultralytics import YOLO
    model = YOLO(weights)
    plane = fit_table_plane_ransac(depth_m, intr)

    # 桌面高度换算到基座系（防撞校验要用）
    if plane is not None and calib is not None:
        p_base = calib.cam_point_to_base_mm(
            plane.centroid_cam, waist_q_deg=waist, head_yaw_deg=head[0], head_pitch_deg=head[1])
        plane.z_base_mm = round(float(p_base[2]), 1)

    res = model(image_bgr, conf=conf, verbose=False)[0]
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

    # 瓶子：用圆柱拟合换掉前表面单点，给出真实轴心与瓶高中点
    if calib is not None and depth_m is not None and plane is not None:
        T_bc = calib.get_T_base_cam(waist, head[0], head[1])
        for o in objects:
            if "bottle" not in o["cls"]:
                continue
            fit = fit_bottle_axis(depth_m, intr, T_bc, o["bbox"], plane.z_base_mm)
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

    # 标记已落在篮子里的瓶子（不该再抓）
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


# ----------------------------------------------------------------------------
# 3. 抓取规划（工作空间校验 + IK），不运动
# ----------------------------------------------------------------------------
MAX_JOINT_DELTA_DEG = 90.0     # 单段航点最大关节跳变（超此值视为可能翻解，拒绝）
PATH_SAMPLES = 8               # 相邻航点之间采样点数（碰撞/可达性检查）


def _lerp_pose(a, b, t):
    return [a[i] + (b[i] - a[i]) * t for i in range(6)]


def plan_grasp(kin, cfg, st, obj, table_z_mm=None, cvol=None, approach_back_mm=90.0,
               grasp_z_offset_mm=20.0, lift_mm=120.0,
               max_joint_delta_deg=MAX_JOINT_DELTA_DEG, tcp_clear_radius_mm=45.0,
               target_radius_mm=40.0):
    """对单个目标做完整抓取规划。

    安全检查（逐层）：
      1. 航点在工作空间盒内
      2. 航点 TCP 高度 >= 桌面 + margin（防撞桌）
      3. 相邻航点之间按直线采样，逐点做同样校验（防"两端合规、中间穿桌"）
      4. 高程图防撞体积查询（防撞瓶子/篮子/其它物体）
         —— 抓取目标自身的占据区必须排除，否则永远抓不到它
      5. 每段关节跳变 <= max_joint_delta_deg（防 IK 翻到远端解）
    """
    if obj.get("base_xyz_mm") is None:
        return {"ok": False, "reason": "无 3D 坐标（深度缺失）"}

    bx, by, bz = [float(v) for v in obj["base_xyz_mm"]]
    arm = "left_arm" if by >= 0.0 else "right_arm"
    q_seed = list(st["left_arm_deg"] if arm == "left_arm" else st["right_arm_deg"])
    rx, ry, rz = 0.0, 0.0, 0.0     # 水平侧抓姿态

    gz = bz + grasp_z_offset_mm
    stages = {
        "pre_approach": [bx - approach_back_mm, by, gz + 20.0, rx, ry, rz],
        "grasp":        [bx, by, gz, rx, ry, rz],
        "lift":         [bx, by, gz + lift_mm, rx, ry, rz],
    }
    margin = float(cfg["robot"]["safety"].get("table_z_margin_mm", 25.0))

    out = {"ok": True, "arm": arm, "target_base_mm": [bx, by, bz],
           "table_z_mm": table_z_mm, "stages": {}, "path": {}, "violations": [],
           "collision_volume": cvol is not None}

    def validate_point(pose, tag, exclude_target=False):
        ok_ws, msg = kin.check_workspace(arm, pose, table_z_mm=table_z_mm,
                                         table_z_margin_mm=margin)
        if not ok_ws:
            out["violations"].append("%s: %s" % (tag, msg))
            return False, msg
        if cvol is not None:
            blocked, why = cvol.is_blocked(
                pose[0], pose[1], tcp_radius_mm=tcp_clear_radius_mm, frame="base",
                exclude_xy=(bx, by, target_radius_mm) if exclude_target else None)
            if blocked:
                out["violations"].append("%s: 防撞体积拒绝 (%s)" % (tag, why))
                return False, "防撞体积: " + why
        return True, "ok"

    prev_pose = None
    prev_name = None
    prev_q = list(q_seed)
    for name, pose in stages.items():
        # 抓取点及最后接近段需排除目标自身占据区
        excl = (name == "grasp")
        # --- 段内路径采样：prev_pose -> pose ---
        if prev_pose is not None:
            seg_ok = True
            msg_mid = ""
            # 进入抓取点的那一段，末段采样点靠近目标，排除目标自身
            seg_excl = (name == "grasp")
            for k in range(1, PATH_SAMPLES + 1):
                t = k / float(PATH_SAMPLES)
                mid = _lerp_pose(prev_pose, pose, t)
                ok_mid, msg_mid = validate_point(
                    mid, "%s->%s t=%.2f" % (prev_name, name, t),
                    exclude_target=seg_excl and t > 0.5)
                if not ok_mid:
                    seg_ok = False
                    break
            out["path"]["%s_segment" % name] = {
                "ok": seg_ok, "samples": PATH_SAMPLES,
                "reason": "" if seg_ok else msg_mid,
            }
            if not seg_ok:
                out["ok"] = False

        # --- 航点本身 ---
        ok_ws, msg_ws = validate_point(pose, name, exclude_target=excl)
        if not ok_ws:
            out["stages"][name] = {"ok": False, "pose": [round(v, 1) for v in pose],
                                   "reason": msg_ws}
            out["ok"] = False
            prev_pose, prev_name = pose, name
            continue

        ik = kin.ik_arm(arm, pose, q_seed_deg=prev_q, waist_q_deg=st["waist_deg"], use_tcp=True)
        delta = None
        jump_ok = True
        if ik.success:
            q = np.array(ik.q_deg, dtype=float)
            delta = (q - np.array(prev_q, dtype=float)).round(2).tolist()
            max_d = float(np.max(np.abs(delta)))
            if max_d > max_joint_delta_deg:
                jump_ok = False
                out["violations"].append(
                    "%s: 关节跳变 %.1f° > %.1f°（疑似翻解），拒绝" % (name, max_d, max_joint_delta_deg))
                out["ok"] = False
            prev_q = q.tolist()

        out["stages"][name] = {
            "ok": bool(ik.success) and jump_ok,
            "pose": [round(v, 1) for v in pose],
            "q_deg": None if not ik.success else np.round(ik.q_deg, 2).tolist(),
            "joint_delta_deg": delta,
            "max_joint_delta_deg": None if delta is None else round(float(np.max(np.abs(delta))), 2),
            "pos_err_mm": round(float(ik.pos_err_mm), 3),
            "rot_err_deg": round(float(ik.rot_err_deg), 3),
            "reason": "" if (ik.success and jump_ok) else (
                ik.message if not ik.success else "关节跳变超限"),
        }
        if not (ik.success and jump_ok):
            out["ok"] = False
        prev_pose, prev_name = pose, name
    return out


def check_tcp(kin, calib, st):
    """当前 TCP 与相机位置（只读计算）"""
    T_bc = calib.get_T_base_cam(st["waist_deg"], st["head_deg"][0], st["head_deg"][1])
    info = {
        "T_base_cam_translation_mm": np.round(T_bc[:3, 3] * 1000, 1).tolist(),
        "camera_axis_base": np.round(T_bc[:3, 2], 4).tolist(),
        "camera_pitch_down_deg": round(math.degrees(math.asin(min(1, max(-1, -T_bc[2, 2])))), 1),
    }
    for arm, key in (("left_arm", "left_arm_deg"), ("right_arm", "right_arm_deg")):
        p = kin.fk_arm_pose(arm, st[key], waist_q_deg=st["waist_deg"], use_tcp=True)
        info[arm + "_tcp_mm_deg"] = np.round(p, 1).tolist()
    return info


# ----------------------------------------------------------------------------
# 4. 合成场景自检（无相机、无 YOLO，纯数值闭环）
# ----------------------------------------------------------------------------
class PoseReader:
    """常驻 DDS 订阅，可瞬时 snap()。

    为什么需要：read_live_pose() 每次新建 DomainParticipant 要 ~0.7s，
    和抓帧分开调用就会产生秒级时间差；阻尼态下头部在重力下沉/漂移，
    这段时间里的关节变化会直接变成外参误差。
    """

    def __init__(self, wait_s=0.8):
        sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
        os.environ["CYCLONEDDS_URI"] = (
            '<CycloneDDS><Domain Id="0"><General><Interfaces>'
            '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
            '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
            '<MaxMessageSize>65500B</MaxMessageSize>'
            '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.topic import Topic
        from cyclonedds.sub import DataReader
        from dobot_atom.msg import dds_

        self.dp = DomainParticipant(0)
        self.r_up = DataReader(self.dp, Topic(self.dp, "rt/upper/state", dds_.UpperState_))
        self.r_lo = DataReader(self.dp, Topic(self.dp, "rt/lower/state", dds_.LowerState_))
        time.sleep(wait_s)

    def snap(self, tries=3):
        """立即取最新状态，不做任何等待。"""
        for _ in range(tries):
            ups = [s for s in self.r_up.take(64) if s]
            if ups:
                up = ups[-1]
                R2D = 180.0 / math.pi
                q = [float(m.q) * R2D for m in up.motor_state[:17]]
                los = [s for s in self.r_lo.take(16) if s]
                hips = ([float(los[-1].motor_state[i].q) * R2D for i in range(3)]
                        if los else [0.0, 0.0, 0.0])
                return {
                    "t": time.time(),
                    "fsm_id": int(up.fsm_id),
                    "waist_deg": q[0],
                    "left_arm_deg": q[1:8],
                    "right_arm_deg": q[8:15],
                    "head_deg": q[15:17],
                    "hips_q_deg": hips,
                    "hips_height_mm": (0.300 * math.cos(math.radians(hips[0]))
                                       + 0.400 * math.cos(math.radians(hips[0] + hips[1]))) * 1000.0,
                }
            time.sleep(0.01)
        raise RuntimeError("PoseReader.snap 失败：没有 rt/upper/state 数据")


def _grab_once(serial, warmup):
    """抓一帧已对齐的 RGB + Depth(m)。"""
    import pyrealsense2 as rs
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, 848, 480, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    pipe.start(cfg)
    align = rs.align(rs.stream.color)
    try:
        for _ in range(max(1, warmup)):
            pipe.wait_for_frames()
        fs = align.process(pipe.wait_for_frames())
        color = np.asanyarray(fs.get_color_frame().get_data())
        depth = np.asanyarray(fs.get_depth_frame().get_data()).astype(np.float32) * 0.001
        ci = fs.get_color_frame().profile.as_video_stream_profile().get_intrinsics()
    finally:
        pipe.stop()
    intr = CameraIntrinsics(fx=ci.fx, fy=ci.fy, cx=ci.ppx, cy=ci.ppy,
                            width=ci.width, height=ci.height, depth_scale=0.001, serial=serial)
    return color, depth, intr


def grab_live_frame(serial="254122304597", warmup=20):
    """直接从 D455 抓一帧对齐后的 RGB + Depth(m)。独占相机，需先关掉标定/web_studio。"""
    return _grab_once(serial, warmup)


def grab_frame_with_pose(serial="254122304597", warmup=12, max_drift_deg=0.5,
                         max_tries=4, pose_reader=None):
    """★ 原子化采集：保证"这一帧"和"这一时刻的关节角"严格对应。

    问题背景：
        抓帧（含 warmup ~0.7s）与读位姿如果分开调用，中间会差 1~2 秒。
        阻尼态（FSM=1）头部没有电机支撑，在重力下持续下沉，
        这段时间的姿态变化会直接变成手眼外参误差 ——
        实测同一张图换不同位姿解释，瓶子坐标能差几十毫米。

    做法：
        抓帧前后各 snap 一次位姿，比较两者差异。
        差异 <= max_drift_deg 说明拍这一帧时头部基本没动，取二者均值；
        否则说明画面在动，重试（重试时 warmup 缩短，抓紧时间）。

    返回 (color, depth, intr, pose, meta)
        meta = {drift_deg, tries, pose_before, pose_after}
    """
    pr = pose_reader or PoseReader()
    last = None
    for attempt in range(max_tries):
        p1 = pr.snap()
        color, depth, intr = _grab_once(serial, warmup if attempt == 0 else 3)
        p2 = pr.snap()

        d_waist = abs(p2["waist_deg"] - p1["waist_deg"])
        d_head = max(abs(p2["head_deg"][0] - p1["head_deg"][0]),
                     abs(p2["head_deg"][1] - p1["head_deg"][1]))
        drift = max(d_waist, d_head)
        last = (color, depth, intr, p1, p2, drift)

        if drift <= max_drift_deg:
            # 用两端均值作为该帧的代表位姿
            pose = dict(p1)
            pose["waist_deg"] = (p1["waist_deg"] + p2["waist_deg"]) / 2.0
            pose["head_deg"] = [(a + b) / 2.0 for a, b in zip(p1["head_deg"], p2["head_deg"])]
            pose["ts_span_s"] = round(p2["t"] - p1["t"], 3)
            return color, depth, intr, pose, {
                "drift_deg": round(drift, 3), "tries": attempt + 1,
                "pose_before": p1, "pose_after": p2,
                "ts_span_s": round(p2["t"] - p1["t"], 3),
                "stable": True,
            }

    # 全部重试仍不稳定：返回最后一次，但明确标记不可信
    color, depth, intr, p1, p2, drift = last
    pose = dict(p2)
    pose["ts_span_s"] = round(p2["t"] - p1["t"], 3)
    return color, depth, intr, pose, {
        "drift_deg": round(drift, 3), "tries": max_tries,
        "pose_before": p1, "pose_after": p2,
        "ts_span_s": round(p2["t"] - p1["t"], 3),
        "stable": False,
        "warn": "采集期间头部仍在移动（漂移 %.2f° > %.2f°），坐标不可信；"
                "请让头静止或改用固定帧" % (drift, max_drift_deg),
    }


def selfcheck(kin, calib):
    """在基座系随机放 5 个瓶子 -> 投影回相机 -> 走管线 -> 比对应还原误差"""
    st = {
        "waist_deg": 3.81, "head_deg": [-1.29, 28.3],
        "left_arm_deg": [-1.39, 1.83, -16.13, 98.16, -38.69, -23.72, -22.35],
        "right_arm_deg": [-3.71, -4.38, -7.44, 40.81, 9.67, -24.57, 16.49],
    }
    T_bc = calib.get_T_base_cam(st["waist_deg"], st["head_deg"][0], st["head_deg"][1])
    T_cb = np.linalg.inv(T_bc)
    print("\n" + "=" * 74)
    print("模拟场景自检（基座系 -> 相机系 -> 管线 -> 基座系）")
    print("=" * 74)
    rng = np.random.default_rng(7)
    max_err = 0.0
    for i in range(5):
        p_base = np.array([rng.uniform(380, 520), rng.uniform(-220, 220), rng.uniform(0, 40)]) / 1000.0
        p_cam = (T_cb @ np.append(p_base, 1.0))[:3]
        if p_cam[2] <= 0.1:
            continue
        back = calib.cam_point_to_base_mm(p_cam, waist_q_deg=st["waist_deg"],
                                          head_yaw_deg=st["head_deg"][0],
                                          head_pitch_deg=st["head_deg"][1])
        err = np.linalg.norm(back - p_base * 1000)
        max_err = max(max_err, err)
        print("  #%d 基座%s mm -> 相机%s m -> 还原%s mm  误差 %.6f mm"
              % (i + 1, np.round(p_base * 1000, 1), np.round(p_cam, 4),
                 np.round(back, 1), err))
    print("  最大往返误差: %.6f mm  (%s)" % (max_err, "PASS" if max_err < 0.01 else "FAIL"))

    # 竖直抓取可达性（用当前臂角做 seed）
    print("\n" + "=" * 74)
    print("侧抓可达性抽测（当前臂角为 seed，水平姿态 rpy=(0,0,0)）")
    print("=" * 74)
    for arm, key, ys in (("right_arm", "right_arm_deg", [-200, -120, -40]),
                         ("left_arm", "left_arm_deg", [40, 120, 200])):
        for y in ys:
            pose = [450.0, y, 40.0, 0.0, 0.0, 0.0]
            ok, msg = kin.check_workspace(arm, pose, table_z_mm=None, table_z_margin_mm=25.0)
            if not ok:
                print("  %-9s y=%+5d  SAFETY: %s" % (arm, y, msg))
                continue
            ik = kin.ik_arm(arm, pose, q_seed_deg=st[key], waist_q_deg=st["waist_deg"], use_tcp=True)
            print("  %-9s y=%+5d  IK=%s pos_err=%.2fmm rot_err=%.2fdeg iters=%d"
                  % (arm, y, "OK" if ik.success else "FAIL", ik.pos_err_mm, ik.rot_err_deg, ik.iterations))


# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image")
    ap.add_argument("--depth", help="深度图（mm 或 m，自动判）")
    ap.add_argument("--conf", type=float, default=0.30)
    ap.add_argument("--json", nargs="?", const=True, default=None, help="输出计划 JSON（可给路径）")
    ap.add_argument("--selfcheck", action="store_true")
    ap.add_argument("--no-live", action="store_true", help="不读 DDS，用固定测试位姿")
    ap.add_argument("--cam", action="store_true", help="直接从 D455 抓一帧（需独占相机）")
    ap.add_argument("--save", default=None, help="把抓到的 RGB/Depth 存到该前缀")
    ap.add_argument("--no-cvol", action="store_true", help="禁用高程防撞体积")
    ap.add_argument("--cell-mm", type=float, default=10.0, help="防撞体积格子尺寸")
    args = ap.parse_args()

    assert ALLOW_MOTION is False, "安全开关被改动，拒绝运行"

    cfg, calib_dict, kin, calib, perc = load_runtime()
    print("calibrated =", calib.calibrated, "| T_head_pitch_cam =",
          "OK" if calib.T_head_pitch_cam is not None else "缺失")
    if calib.T_head_pitch_cam is None:
        print("!! 未解耦 T_head_pitch_cam，动头/转腰时外参会错")

    if args.no_live:
        st = {"fsm_id": -1, "waist_deg": 0.0, "head_deg": [0.0, 34.0],
              "left_arm_deg": [20.0, 8.0, 0.0, -35.0, 0.0, -10.0, 0.0],
              "right_arm_deg": [20.0, -8.0, 0.0, -35.0, 0.0, -10.0, 0.0],
              "hips_q_deg": [0, 0, 0], "hips_height_mm": 0.0}
    else:
        st = read_live_pose()

    print("\n" + "=" * 74)
    print("当前状态（只读）")
    print("=" * 74)
    print("  FSM=%s | waist=%.2f° | head=[%.2f, %.2f]° | hips_height=%.1f mm"
          % (st["fsm_id"], st["waist_deg"], st["head_deg"][0], st["head_deg"][1],
             st["hips_height_mm"]))
    print("  左臂:", np.round(st["left_arm_deg"], 2).tolist())
    print("  右臂:", np.round(st["right_arm_deg"], 2).tolist())

    info = check_tcp(kin, calib, st)
    print("\n相机位置(waist系, mm):", info["T_base_cam_translation_mm"],
          "| 俯角 %.1f°" % info["camera_pitch_down_deg"])
    print("左TCP:", info["left_arm_tcp_mm_deg"])
    print("右TCP:", info["right_arm_tcp_mm_deg"])

    if args.selfcheck:
        selfcheck(kin, calib)
        return

    if not args.image and not args.cam:
        print("\n（未提供图像，仅完成外参/状态自检。加 --image/--depth 或 --cam 跑完整规划）")
        return

    import cv2
    if args.cam:
        print("\n[相机] 正在从 D455 抓取一帧...")
        img, d, intr = grab_live_frame()
        print("[相机] RGB %s | depth 有效占比 %.1f%%"
              % (str(img.shape), float((d > 0).mean() * 100)))
        if args.save:
            cv2.imwrite(args.save + "_rgb.png", img)
            np.save(args.save + "_depth_m.npy", d)
            print("[相机] 已保存:", args.save + "_rgb.png")
    else:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit("读不到图像: " + args.image)
        H, W = img.shape[:2]
        scale = W / 1280.0
        intr = CameraIntrinsics(fx=K_D455["fx"] * scale, fy=K_D455["fy"] * scale,
                                cx=K_D455["cx"] * scale, cy=K_D455["cy"] * scale,
                                width=W, height=H, depth_scale=0.001, serial="254122304597")
        d = None
        if args.depth:
            if args.depth.endswith(".npy"):
                d = np.load(args.depth).astype(np.float32)
            else:
                d = cv2.imread(args.depth, cv2.IMREAD_UNCHANGED)
                d = None if d is None else d.astype(np.float32)
                if d is not None and d.ndim == 3:
                    d = d[:, :, 0]
                if d is not None and d.max() > 20:       # 单位是 mm
                    d = d / 1000.0
                if d is not None and d.shape[:2] != img.shape[:2]:
                    d = cv2.resize(d, (W, H), interpolation=cv2.INTER_NEAREST)
        if d is None:
            d = np.zeros((img.shape[0], img.shape[1]), np.float32)

    objs, plane = detect_and_locate(img, d, intr, calib, st["waist_deg"], st["head_deg"],
                                    conf=args.conf)
    print("\n" + "=" * 74)
    print("检测结果（%d 个目标）" % len(objs))
    print("=" * 74)
    if plane is not None:
        print("  桌面平面: 内点率 %.1f%% | 拟合残差 %.2f mm | 基座 z=%.1f mm"
              % (plane.inlier_ratio * 100, plane.rmse_mm,
                 plane.z_base_mm if plane.z_base_mm is not None else float('nan')))
    else:
        print("  桌面平面: 拟合失败")

    tz = None if plane is None else plane.z_base_mm
    if tz is None:
        print("  !! 无桌面高度 -> 防撞校验退化（仅用固定 z 下限），建议人工确认桌面")
    else:
        mg = float(cfg["robot"]["safety"].get("table_z_margin_mm", 25.0))
        print("  防撞基线: TCP 不得低于 %.1f mm (桌面 %.1f + 余量 %.0f)" % (tz + mg, tz, mg))

    # 构建局部高程防撞体积（用桌面自身定义水平面，吸收外参俯仰偏差）
    cvol = None
    if not args.no_cvol:
        try:
            T_bc = calib.get_T_base_cam(st["waist_deg"], st["head_deg"][0], st["head_deg"][1])
            cvol = CollisionVolume(cell_mm=args.cell_mm).build(d, intr, T_bc)
            s = cvol.summary()
            print("  防撞体积: %dx%d 格(%.0fmm) | 覆盖 %.0f%% | 障碍 %d 格(%.1f%%) | 最高 %.0f mm"
                  % (s["grid"][1], s["grid"][0], s["cell_mm"], s["coverage"]*100,
                     s["obstacle_cells"], s["obstacle_ratio"]*100,
                     s["max_obstacle_mm"] or 0))
            if args.save:
                cvol.render(args.save + "_cvol.png")
                print("  防撞可视:", args.save + "_cvol.png")
        except Exception as e:
            print("  防撞体积构建失败(退化为平面校验): %s" % e)
            cvol = None

    plans = []
    for o in objs:
        print("\n  %-14s conf=%.3f bbox=%s" % (o["cls"], o["conf"], o["bbox"]))
        print("    相机系 %s m   (来源 %s)" % (o["cam_xyz_m"], o["depth_source"]))
        print("    基座系 %s mm" % (o["base_xyz_mm"],))
        if o.get("in_basket"):
            print("    -> 已在 %s 内，跳过" % o["in_basket"])
            continue
        if "bottle" in o["cls"] and o["base_xyz_mm"] is not None:
            pl = plan_grasp(kin, cfg, st, o, table_z_mm=tz, cvol=cvol)
            plans.append({"cls": o["cls"], "conf": o["conf"],
                          "base_xyz_mm": o["base_xyz_mm"], "plan": pl})
            print("    抓取臂: %s | 整体可解: %s" % (pl.get("arm"), "是" if pl["ok"] else "否"))
            for sname, s in pl.get("stages", {}).items():
                if s["ok"]:
                    print("      %-13s pose=%s  IKerr=%.2fmm/%.2f°  Δq=%s"
                          % (sname, s["pose"], s["pos_err_mm"], s["rot_err_deg"], s["joint_delta_deg"]))
                else:
                    print("      %-13s FAIL: %s" % (sname, s.get("reason")))
            for pname, p in pl.get("path", {}).items():
                if not p["ok"]:
                    print("      路径 %-18s 撞限位: %s" % (pname, p["reason"]))
            for v in pl.get("violations", []):
                print("      !! %s" % v)

    if args.json:
        out = {
            "timestamp": time.time(),
            "allow_motion": ALLOW_MOTION,
            "state": {k: (np.round(v, 3).tolist() if isinstance(v, (list, np.ndarray)) else v)
                      for k, v in st.items()},
            "camera": info,
            "table_z_base_mm": None if plane is None else plane.z_base_mm,
            "targets": plans,
        }
        path = args.json if isinstance(args.json, str) else os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "last_plan.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
        print("\n计划已保存:", path)

    print("\n[ALLOW_MOTION=False] 未下发任何指令，未使能。")


if __name__ == "__main__":
    main()
