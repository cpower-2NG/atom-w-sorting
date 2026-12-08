# -*- coding: utf-8 -*-
"""几何碰撞护栏（规划时全路径检查）

设计目标（今晚版）
    - 用已装的 pinocchio + hppfcl，不新增依赖、不联网
    - 检查对象从"TCP 一个点"变成"整条手臂 + 手 + 桌面"
    - 规划阶段对整条关节插值路径逐点检查，失败即拒绝（fail-closed）

几何来源
    - 机身：atom-w-p2-local.urdf 的网格 -> 每连杆一个凸包（快）
    - 手  ：Linker O6（实机），177mm 长、76.5mm 宽、40mm 厚。
            官方 py_viewer 的 atom.urdf 只有手掌网格，四指/拇指网格缺失，
            这里用"沿腕 +X 的方盒"保守代理：177 x 76.5 x 76.5
            （截面取方，免去手掌滚转方向不确定的问题；比实际 40mm 厚更保守）
    - 桌面：盒体，顶面 = table_z_mm，近边 x=250mm，宽 1000mm，长 800mm
            table_z_mm 未知时直接判失败，不放行

两阶段
    1) 凸包全对粗筛（315 对，约 0.3ms/构型）
    2) 距离 < exact_below_mm 的对，用原网格精查（每对约 1-3ms，通常 0-3 对）

用法
    from atom_skill.guardrail import Guardrail
    gr = Guardrail(table_z_mm=-48.6)
    r = gr.check_arm_path("right_arm", [q_a, q_b, q_c], other_q7=left7,
                          waist_deg=-12.46, head_deg=[-2.7, 39.75])
    r["ok"], r["min_mm"], r["worst"]

不碰相机、不碰 DDS。
"""
from __future__ import annotations

import math
import os
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.expanduser("~/atom-w-p2-local.urdf")

import pinocchio as pin  # noqa: E402
import hppfcl  # noqa: E402

# 实机 Linker O6
HAND_LEN_MM = 177.0
HAND_WIDE_MM = 76.5
HAND_THICK_MM = 40.0
HAND_BASE_X_MM = 52.0        # 腕 yaw 轴心 -> 手底座（官方 atom.urdf 的 L/R_base_link_joint）

TABLE_NEAR_X_MM = 250.0
TABLE_LEN_MM = 800.0
TABLE_WIDE_MM = 1000.0
TABLE_DEPTH_MM = 500.0        # 桌面往下延伸多深（实心箱体，防"桌内上升"）

DEFAULT_MARGIN_MM = 10.0     # 低于此值判失败
START_CONTACT_WINDOW = 0.15  # 第一段前 15% 允许"离开静止姿态"的身体接触
DEFAULT_WARN_MM = 30.0
DEFAULT_EXACT_BELOW_MM = 30.0

# 与项目 kinematics 一致的默认升降（calibration.yaml hips_height_mm=508.7 实测）
DEFAULT_HIPS_DEG = (-22.671, 77.240, -54.396)

ARM_JOINTS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
              "elbow_roll", "wrist_pitch", "wrist_yaw")


def _convex_from_mesh(path):
    import trimesh
    m = trimesh.load(path, force="mesh", process=False)
    hull = m.convex_hull
    Vv = hppfcl.StdVec_Vec3f()
    for v in hull.vertices:
        Vv.append(np.array(v, dtype=float))
    Tt = hppfcl.StdVec_Triangle()
    for a, b, c in hull.faces:
        Tt.append(hppfcl.Triangle(int(a), int(b), int(c)))
    return hppfcl.Convex(Vv, Tt)


def table_box_from_depth(depth_m, intr, T_base_cam, down_mm=500.0, pad_mm=20.0,
                         percentile=(0.5, 99.5), z_band_mm=30.0):
    """从一帧深度图 + 该帧的 T_base_cam 生成桌面实心箱体。

    返回 (x0, x1, y0, y1, z_top, z_bottom)，单位 mm，基座系。
    方法：RANSAC 最大平面 -> 内点转到基座系 -> 取平面附近 z_band 内的点
          -> x/y 的分位数 + pad 外扩；z 从桌面往下 down_mm。
    """
    import numpy as _np
    from atom_skill.perception import fit_table_plane_ransac

    plane = fit_table_plane_ransac(depth_m, intr)
    if plane is None:
        raise RuntimeError("桌面平面拟合失败")
    H, W = depth_m.shape
    step = 2
    ys, xs = _np.mgrid[0:H:step, 0:W:step]
    zs = depth_m[ys, xs]
    m = _np.isfinite(zs) & (zs > 0.15) & (zs < 3.0)
    P = _np.stack([(xs[m] - intr.cx) * zs[m] / intr.fx,
                   (ys[m] - intr.cy) * zs[m] / intr.fy, zs[m]], 1).astype(float)
    inl = _np.abs(P @ _np.asarray(plane.normal_cam) + plane.d_cam) < 0.012
    Pb = (T_base_cam[:3, :3] @ P[inl].T).T * 1000.0 + T_base_cam[:3, 3] * 1000.0
    z_top = float(_np.median(Pb[:, 2]))
    band = Pb[(Pb[:, 2] > z_top - z_band_mm) & (Pb[:, 2] < z_top + z_band_mm)]
    lo, hi = percentile
    x0, x1 = _np.percentile(band[:, 0], [lo, hi])
    y0, y1 = _np.percentile(band[:, 1], [lo, hi])
    return (float(x0 - pad_mm), float(x1 + pad_mm), float(y0 - pad_mm), float(y1 + pad_mm),
            z_top + 3.0, z_top - float(down_mm))


class Guardrail:
    def __init__(self, table_z_mm=None, urdf=URDF, hips_deg=DEFAULT_HIPS_DEG,
                 margin_mm=DEFAULT_MARGIN_MM, warn_mm=DEFAULT_WARN_MM,
                 exact_below_mm=DEFAULT_EXACT_BELOW_MM, verbose=False,
                 policy="warn", hard_table_mm=10.0, hard_other_mm=0.0,
                 table_box=None):
        """policy:
             "warn"  : 只报不拦（默认），但两类别外：
                       与桌面 < hard_table_mm(默认10) 仍拦（手/腕相机会撞坏）
                       与其他连杆 < hard_other_mm(默认0) 才拦（真穿透）
             "block" : 几何上不满足 margin 就拦（严格模式）
        """
        self.table_z = None if table_z_mm is None else float(table_z_mm)
        self.hips = tuple(float(v) for v in hips_deg)
        self.margin = float(margin_mm)
        self.warn = float(warn_mm)
        self.exact_below = float(exact_below_mm)
        self.verbose = verbose
        self.policy = policy
        self.table_box = None if table_box is None else tuple(float(v) for v in table_box)
        self.hard_table = float(hard_table_mm)
        self.hard_other = float(hard_other_mm)

        t0 = time.time()
        self.model = pin.buildModelFromUrdf(urdf)
        self.mesh_geom = pin.buildGeomFromUrdf(self.model, urdf, pin.GeometryType.COLLISION)
        self.data = self.model.createData()

        # 1) 机身凸包（跳过 AG95：实机是 O6，且其网格是 mm 单位）
        self.geom = pin.GeometryModel()
        self.skipped = []
        for go in self.mesh_geom.geometryObjects:
            if "ag95" in go.name:
                self.skipped.append(go.name)
                continue
            if not go.meshPath:
                continue
            self.geom.addGeometryObject(
                pin.GeometryObject(go.name, go.parentJoint, go.parentFrame,
                                   go.placement, _convex_from_mesh(go.meshPath)))

        # 2) O6 手：方盒代理，挂到两侧 wrist_yaw
        self.hand_names = []
        for side in ("left", "right"):
            jid = self.model.getJointId("%s_wrist_yaw_joint" % side)
            center = (HAND_BASE_X_MM + HAND_LEN_MM / 2.0) / 1000.0
            place = pin.SE3(np.eye(3), np.array([center, 0.0, 0.0]))
            box = hppfcl.Box(HAND_LEN_MM / 1000.0, HAND_WIDE_MM / 1000.0, HAND_WIDE_MM / 1000.0)
            nm = "%s_o6_hand" % side
            self.geom.addGeometryObject(pin.GeometryObject(nm, jid, jid, place, box))
            self.hand_names.append(nm)

        # 3) 桌面（表在基座系；基座 = plevis_pitch_link）
        self.table_id = None
        if self.table_z is not None:
            q0 = self._q(0.0, [0.0] * 7, [0.0] * 7, [0.0, 0.0])
            pin.forwardKinematics(self.model, self.data, q0)
            pin.updateFramePlacements(self.model, self.data)
            T_base = self.data.oMf[self.model.getFrameId("plevis_pitch_link")]
            if self.table_box is not None:
                x0, x1, y0, y1, ztop, zbot = self.table_box
            else:
                # 兜底：旧写死值，但厚度改为"实心往下 TABLE_DEPTH_MM"
                x0 = TABLE_NEAR_X_MM
                x1 = TABLE_NEAR_X_MM + TABLE_LEN_MM
                y0, y1 = -TABLE_WIDE_MM / 2.0, TABLE_WIDE_MM / 2.0
                ztop = self.table_z
                zbot = self.table_z - TABLE_DEPTH_MM
            cx, cy, cz = (x0 + x1) / 2.0, (y0 + y1) / 2.0, (ztop + zbot) / 2.0
            place_local = pin.SE3(np.eye(3), np.array([cx / 1000.0, cy / 1000.0, cz / 1000.0]))
            place = T_base * place_local
            shape = hppfcl.Box(abs(x1 - x0) / 1000.0, abs(y1 - y0) / 1000.0, abs(ztop - zbot) / 1000.0)
            self.geom.addGeometryObject(pin.GeometryObject("table", 0, 0, place, shape))
            self.table_id = len(self.geom.geometryObjects) - 1

        # 4) 碰撞对（ACM：同关节/父子/祖孙/同手；再加"装配接触"自动排除）
        self.names = [g.name for g in self.geom.geometryObjects]
        self._jid = {g.name: g.parentJoint for g in self.geom.geometryObjects}
        body = [i for i, n in enumerate(self.names) if n != "table"]
        self.pairs = [(i, j) for i in body for j in body
                      if i < j and not self._excluded(self.names[i], self.names[j])]
        self.tbl_pairs = []
        if self.table_id is not None:
            self.tbl_pairs = [(i, self.table_id) for i in body
                              if "chassis" not in self.names[i] and "whell" not in self.names[i]]

        # 5) 精查用的"单对网格模型"缓存（装配排除要先用到，所以提前建）
        self._exact_cache = {}
        self._mesh_idx = {g.name: k for k, g in enumerate(self.mesh_geom.geometryObjects)}

        # 先装全部拓扑对，跑一次装配接触识别，再按结果过滤
        self.geom.removeAllCollisionPairs()
        for i, j in self.pairs:
            self.geom.addCollisionPair(pin.CollisionPair(i, j))
        for i, j in self.tbl_pairs:
            self.geom.addCollisionPair(pin.CollisionPair(i, j))
        self.gdata = self.geom.createData()
        self.assembly_pairs = self._build_assembly_exclusions()
        if self.assembly_pairs:
            self.pairs = [(i, j) for (i, j) in self.pairs if (i, j) not in self.assembly_pairs]
            self.geom.removeAllCollisionPairs()
            for i, j in self.pairs:
                self.geom.addCollisionPair(pin.CollisionPair(i, j))
            for i, j in self.tbl_pairs:
                self.geom.addCollisionPair(pin.CollisionPair(i, j))
            self.gdata = self.geom.createData()
        self.build_ms = (time.time() - t0) * 1000.0

    # ---------------- 内部 ----------------
    # 肩部装配体：这几节本来就螺栓固定在躯干壳体内，与躯干的距离恒为 0，
    # 不排除的话任何姿态都会误报（用原网格量也是 0.0mm）。
    PROXIMAL = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch")

    def _assembly_structural(self, a, b):
        for x, y in ((a, b), (b, a)):
            if x == "body_yaw_link_0" and any(k in y for k in self.PROXIMAL):
                return True
        return False

    def _excluded(self, a, b):
        if a == b:
            return True
        if self._assembly_structural(a, b):
            return True
        ja, jb = self._jid[a], self._jid[b]
        if ja == jb:
            return True
        if self.model.parents[jb] == ja or self.model.parents[ja] == jb:
            return True
        if self.model.parents[self.model.parents[jb]] == ja or self.model.parents[self.model.parents[ja]] == jb:
            return True
        if a.startswith(("left_o6", "left_ag95")) and b.startswith(("left_o6", "left_ag95")):
            return True
        if a.startswith(("right_o6", "right_ag95")) and b.startswith(("right_o6", "right_ag95")):
            return True
        return False

    def _q(self, waist_deg, left7, right7, head_deg):
        q = pin.neutral(self.model)
        vals = [("crus_pitch_joint", self.hips[0]), ("thigh_pitch_joint", self.hips[1]),
                ("plevis_pitch_joint", self.hips[2]), ("body_yaw_joint", waist_deg),
                ("head_yaw_joint", head_deg[0]), ("head_pitch_joint", head_deg[1])]
        for side, arr in (("left", left7), ("right", right7)):
            for i, nm in enumerate(ARM_JOINTS):
                vals.append(("%s_%s_joint" % (side, nm), arr[i]))
        for nm, deg in vals:
            q[self.model.idx_qs[self.model.getJointId(nm)]] = math.radians(float(deg))
        return q

    def _exact_pair_mm(self, a, b, q):
        key = (a, b)
        gm = self._exact_cache.get(key)
        if gm is None:
            ia, ib = self._mesh_idx.get(a), self._mesh_idx.get(b)
            if ia is None or ib is None:
                return None
            gm = pin.GeometryModel()
            gm.addGeometryObject(self.mesh_geom.geometryObjects[ia])
            gm.addGeometryObject(self.mesh_geom.geometryObjects[ib])
            gm.removeAllCollisionPairs()
            gm.addCollisionPair(pin.CollisionPair(0, 1))
            self._exact_cache[key] = gm
        gd = gm.createData()
        pin.computeDistances(self.model, self.data, gm, gd, q)
        return gd.distanceResults[0].min_distance * 1000.0

    def _build_assembly_exclusions(self):
        """自动识别"装配接触"：在 2 个已知安全姿态下都贴在一起（<1mm）的连杆对。

        肩部/大臂根部本来就连在躯干壳体内，这类对在任意姿态下距离都是 0，
        只有把它们排除，剩下的距离才有意义。用两个姿态取交集可避免误排
        "只是某个姿态碰巧靠近"的真实碰撞对。
        """
        poses = [
            # (waist, left7, right7, head) —— 下垂姿态（live2 实测）
            (-12.46, [4.44, 1.37, -16.13, 98.16, -38.69, -23.69, -22.35],
             [6.33, -5.24, -7.24, 76.63, 9.64, -7.66, 16.49], [-2.7, 39.75]),
        ]
        # 加一个 home 姿态（若配置可读）
        try:
            import yaml
            cfg = yaml.safe_load(open(os.path.expanduser("~/atom_sorting/config/robot_config.yaml"), encoding="utf-8"))
            hp = cfg.get("home_pose_deg") or {}
            if hp.get("left_arm") and hp.get("right_arm"):
                poses.append((0.0, list(hp["left_arm"]), list(hp["right_arm"]), [0.0, 20.0]))
        except Exception:
            pass

        contact = None
        for waist, l7, r7, head in poses:
            q = self._q(waist, l7, r7, head)
            pin.forwardKinematics(self.model, self.data, q)
            pin.computeDistances(self.model, self.data, self.geom, self.gdata, q)
            hit = set()
            for k, d in enumerate(self.gdata.distanceResults):
                if k >= len(self.pairs):
                    break
                i, j = self.pairs[k]
                if d.min_distance < 0.005:
                    e = self._exact_pair_mm(self.names[i], self.names[j], q)
                    if e is not None and e < 1.0:
                        hit.add((i, j))
            contact = hit if contact is None else (contact & hit)
        return contact or set()

    # ---------------- 对外 ----------------
    def check_config(self, left7, right7, waist_deg=0.0, head_deg=(0.0, 34.0), exact=True):
        """检查单个构型。返回 dict（ok / min_mm / worst / exact_checked / ms）"""
        t0 = time.time()
        if self.table_z is None:
            blocked = (self.policy == "block")
            return {"ok": False, "blocked": blocked, "policy": self.policy, "min_mm": None,
                    "reason": "无桌面基准(table_z=None)，桌面未检查", "worst": None,
                    "exact_checked": 0, "ms": 0.0}
        q = self._q(waist_deg, left7, right7, head_deg)
        pin.forwardKinematics(self.model, self.data, q)
        pin.computeDistances(self.model, self.data, self.geom, self.gdata, q)

        res = []
        for k, d in enumerate(self.gdata.distanceResults):
            if k >= len(self.pairs):
                i, j = self.tbl_pairs[k - len(self.pairs)][0], self.table_id
            else:
                i, j = self.pairs[k]
            res.append([d.min_distance * 1000.0, self.names[i], self.names[j]])
        res.sort(key=lambda x: x[0])

        n_exact = 0
        if exact:
            for row in res[:6]:
                if row[0] >= self.exact_below:
                    break
                if row[1] == "table" or row[2] == "table":
                    continue
                e = self._exact_pair_mm(row[1], row[2], q)
                if e is not None:
                    row[0] = e
                    n_exact += 1
            res.sort(key=lambda x: x[0])

        worst = res[0]
        ok = worst[0] >= self.margin
        is_table = "table" in (worst[1], worst[2])
        hard = (worst[0] < self.hard_table) if is_table else (worst[0] < self.hard_other)
        blocked = bool(hard) if self.policy == "warn" else bool(not ok)
        out = {"ok": bool(ok), "blocked": blocked, "policy": self.policy,
               "min_mm": round(float(worst[0]), 1),
               "worst": {"pair": [worst[1], worst[2]], "mm": round(float(worst[0]), 1)},
               "exact_checked": n_exact, "ms": round((time.time() - t0) * 1000.0, 2),
               "table_z_mm": self.table_z}
        if not ok:
            out["reason"] = "最近 %.1fmm < 余量 %.1fmm (%s <-> %s)" % (
                worst[0], self.margin, worst[1], worst[2])
        return out

    def check_arm_path(self, arm, q7_waypoints_deg, other7, waist_deg=0.0,
                       head_deg=(0.0, 34.0), steps_per_seg=12, exact=True,
                       allow_start_contact=True):
        """对一条臂的关节路径逐点检查（smoothstep，与执行器同款插值）

        allow_start_contact: 起点（seg0,t0）若已与身体接触（例如手臂自然下垂
        贴在大腿上），不判失败，只记 start_contact；之后任何采样点再出现
        接触都判失败。护栏的目的是"运动不制造新的碰撞"，而不是要求静止姿态
        必须悬空。
        """
        if self.table_z is None:
            blocked = (self.policy == "block")
            return {"ok": False, "blocked": blocked, "policy": self.policy, "min_mm": None,
                    "reason": "无桌面基准(table_z=None)，桌面未检查", "worst": None,
                    "samples": 0, "ms": 0.0}
        t0 = time.time()
        worst = None
        start_contact = None
        n = 0
        for si in range(len(q7_waypoints_deg) - 1):
            qa = np.array(q7_waypoints_deg[si], dtype=float)
            qb = np.array(q7_waypoints_deg[si + 1], dtype=float)
            for k in range(steps_per_seg + 1):
                t = k / float(steps_per_seg)
                s = t * t * (3.0 - 2.0 * t)
                q7 = (qa + (qb - qa) * s).tolist()
                if arm == "left_arm":
                    r = self.check_config(q7, list(other7), waist_deg, head_deg, exact=exact)
                else:
                    r = self.check_config(list(other7), q7, waist_deg, head_deg, exact=exact)
                n += 1
                r["seg"] = si
                r["t"] = round(t, 2)
                # 起点窗口：从静止姿态离开时，允许与身体保持接触（例如手贴大腿）；
                # 但桌面接触从不放行，窗口也只限第一段前 15%。
                if si == 0 and t <= START_CONTACT_WINDOW:
                    if not r["ok"]:
                        if r.get("worst") and "table" in r["worst"]["pair"]:
                            pass  # 桌面接触照常判失败
                        else:
                            if start_contact is None or r["min_mm"] < start_contact["min_mm"]:
                                start_contact = {"min_mm": r["min_mm"], "worst": r.get("worst")}
                            continue
                if worst is None or (r["min_mm"] is not None and r["min_mm"] < worst["min_mm"]):
                    worst = r
                if not r["ok"]:
                    out = dict(r)
                    out["blocked"] = bool(r.get("blocked"))
                    out["samples"] = n
                    out["ms"] = round((time.time() - t0) * 1000.0, 1)
                    out["failed_at"] = {"seg": si, "t": round(t, 2), "q7": [round(v, 2) for v in q7]}
                    if start_contact:
                        out["start_contact"] = start_contact
                    return out
        out = dict(worst) if worst else {"ok": True, "min_mm": None, "worst": None}
        out["ok"] = True
        out["blocked"] = bool(worst.get("blocked")) if worst else False
        out["samples"] = n
        out["ms"] = round((time.time() - t0) * 1000.0, 1)
        if start_contact:
            out["start_contact"] = start_contact
            out["note"] = "起点已接触 %+.1fmm（%s），运动过程中未再接触" % (
                start_contact["min_mm"], " <-> ".join(start_contact["worst"]["pair"]))
        return out

    def check_stages(self, arm, stages, other7, waist_deg=0.0, head_deg=(0.0, 34.0),
                     start_q7=None, steps_per_seg=12):
        """按 pre_approach -> grasp -> lift -> ... 的顺序串起来检查"""
        order = [k for k in ("pre_approach", "approach_side", "descend", "grasp", "lift",
                             "transit_high", "hover_basket", "drop", "retreat")
                 if k in stages]
        qs = []
        if start_q7 is not None:
            qs.append([float(v) for v in start_q7])
        for k in order:
            s = stages[k]
            if s.get("ok") and s.get("q_deg"):
                qs.append([float(v) for v in s["q_deg"]])
        if len(qs) < 2:
            return {"ok": False, "reason": "有效阶段少于 2 个", "min_mm": None, "samples": 0, "ms": 0.0}
        r = self.check_arm_path(arm, qs, other7, waist_deg, head_deg, steps_per_seg=steps_per_seg)
        r["n_waypoints"] = len(qs)
        return r
