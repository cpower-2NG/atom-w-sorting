# -*- coding: utf-8 -*-
"""把 16:56 现网 plan_task.py 重基成 fast 实现（含左臂/新常量/P4/P5 告警）。

输入：legacy/atom_sorting/scripts/plan_task.py（应为 16:56 版，md5 973b461c...）
输出：fast/plan_task_impl.py
"""
import os

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(BASE, "legacy", "atom_sorting", "scripts", "plan_task.py")
DST = os.path.join(BASE, "fast", "plan_task_impl.py")

src = open(SRC, encoding="utf-8").read()

# ---------------------------------------------------------------- imports
old_imports = '''    sys.path.insert(0, ATOM_ROOT)
    sys.path.insert(0, os.path.join(ATOM_ROOT, "atom_skill"))
    sys.path.insert(0, os.path.join(ATOM_ROOT, "scripts"))
    os.chdir(ATOM_ROOT)

    from atom_skill.kinematics import AtomKinematics, rot_axis, make_se3, rot_z
    from atom_skill.collision_volume import CollisionVolume
    from atom_skill.perception import CameraIntrinsics
    import self_collision_check as SCC
    import pipeline as PL
    from ik_multiseed import default_seeds
'''
new_imports = '''    sys.path.insert(0, ATOM_ROOT)
    sys.path.insert(0, os.path.join(ATOM_ROOT, "atom_skill"))
    sys.path.insert(0, os.path.join(ATOM_ROOT, "scripts"))
    FAST_DIR = os.path.dirname(os.path.abspath(__file__))
    if FAST_DIR not in sys.path:
        sys.path.insert(0, FAST_DIR)
    os.chdir(ATOM_ROOT)

    from atom_skill.kinematics import AtomKinematics
    from kinematics_fast import FastAtomKinematics
    from atom_skill.collision_volume import CollisionVolume
    from atom_skill.perception import CameraIntrinsics
    import collision_fast as FC
    import pipeline_fast as PL
    from ik_multiseed import default_seeds
'''
assert old_imports in src
src = src.replace(old_imports, new_imports)

old_kin = "    kin = AtomKinematics.from_config(cfg)\n"
new_kin = '''    # 默认 IK/FK：C++ 热核（FAST_IK_CPP=1）或快速标量 Python；候选保序时计划与旧版逐位一致。
    # PLAN_IK=orig 可强制原始 AtomKinematics（仅调试用）。
    IK_FAST = os.environ.get("PLAN_IK", "fast").lower() in ("fast", "1", "true")
    LAZY = os.environ.get("PLAN_LAZY", "0").lower() not in ("0", "false", "no")
    if IK_FAST:
        kin = FastAtomKinematics.from_config(cfg)
        kin_batch = kin
    else:
        kin = AtomKinematics.from_config(cfg)
        kin_batch = FastAtomKinematics.from_config(cfg)   # 只用于批量包络/自碰撞
'''
assert old_kin in src
src = src.replace(old_kin, new_kin, 1)

# ---------------------------------------------------------------- ENV_CONST
anchor = "\ndef smooth(t):"
env_const = '''
# ---- 快速包络点云的常量（与旧 envelope 完全一致）----
ENV_CONST = dict(JOINT_R=JOINT_R, LINK_R=LINK_R, LINK_STEP=LINK_STEP,
                 HAND_DROP_MM=HAND_DROP_MM, TCP_OFF_X=TCP_OFF_X, TCP_OFF_Y=TCP_OFF_Y,
                 HOLD_R=HOLD_R, BOTTLE_BELOW=BOTTLE_BELOW, BOTTLE_above=BOTTLE_above,
                 HAND_AXIS_MM=HAND_AXIS_MM)

'''
assert anchor in src
src = src.replace(anchor, env_const + anchor, 1)

# ---------------------------------------------------------------- ik_cands
i0 = src.index("    def ik_cands(")
i1 = src.index("    def axes(", i0)
new_ik = '''    def ik_cands(p6, seed, pos_only=False, limit=14, extra=()):
        """按离上一航点由近到远产出 IK 候选。

        保真模式（PLAN_LAZY=0，默认）：与旧版完全相同的候选集合/排序/去重，不惰性。
        加速模式（turbo）：先解第一个 seed 并直接 yield，被拒后才继续解其余 seed。
        """
        seed_list = [list(seed)] + [list(e) for e in extra] + EXTRA_SEEDS + default_seeds("right_arm", seed)[1:]

        def solve(sd):
            try:
                r = kin.ik_arm("right_arm", p6, q_seed_deg=sd, waist_q_deg=waist, use_tcp=True,
                               position_only=pos_only, max_iters=200)
            except Exception:
                return None
            if not r.success or r.pos_err_mm > 2.0:
                return None
            qq = [float(v) for v in r.q_deg]
            if not (ELBOW["v"][0] <= qq[3] <= ELBOW["v"][1]):
                return None
            return qq

        if not LAZY:
            cands = []
            for sd in seed_list:
                qq = solve(sd)
                if qq is None:
                    continue
                if any(max(abs(a - b) for a, b in zip(qq, c)) < 1.0 for c in cands):
                    continue
                cands.append(qq)
            cands.sort(key=lambda qq: max(abs(a - b) for a, b in zip(qq, seed)))
            for qq in cands[:int(limit)]:
                yield qq
            return

        cands = []
        first = solve(seed_list[0])
        if first is not None:
            cands.append(first)
            yield first
            n_left = int(limit) - 1
        else:
            n_left = int(limit)
        if n_left <= 0:
            return
        rest = []
        for sd in seed_list[1:]:
            qq = solve(sd)
            if qq is None:
                continue
            if any(max(abs(a - b) for a, b in zip(qq, c)) < 1.0 for c in cands):
                continue
            cands.append(qq)
            rest.append(qq)
        rest.sort(key=lambda qq: max(abs(a - b) for a, b in zip(qq, seed)))
        for qq in rest[:n_left]:
            yield qq

'''
src = src[:i0] + new_ik + src[i1:]

# ---------------------------------------------------------------- drop envelope
e0 = src.index("    def envelope(")
e1 = src.index("    WALL = {", e0)
src = src[:e0] + src[e1:]

# ---------------------------------------------------------------- seg_check
s0 = src.index("    def seg_check(")
s1 = src.index("    def choose(", s0)
new_seg = '''    def seg_check(name, q0, q1, n=60, exempt_box=False, holding=False, verbose=True, exclude_bottle=None):
        """逐点：穿桌（球底 < 桌面 + 余量）、障碍（手/瓶最低点 < 高程图障碍顶 + 余量）、自碰、盒内、限位；
        holding 时另查手 Z 轴竖直（≤ UPRIGHT_PATH_DEG）。exclude_bottle=(x,y,r)：抓取目标瓶自身不算障碍。

        本实现把 n+1 个采样构型一次批量 FK，再从同一组关节系派生包络点与自碰撞球心；
        判定公式与旧版逐点循环完全一致（含左臂镜像的 y→−y 高度图查询）。
        """
        q0a = np.asarray(q0, dtype=np.float64)
        q1a = np.asarray(q1, dtype=np.float64)
        tt = np.arange(n + 1, dtype=np.float64) / float(n)
        ss = tt * tt * (3.0 - 2.0 * tt)
        qs_deg = q0a[None, :] + (q1a - q0a)[None, :] * ss[:, None]
        fr = FC.fk_frames_batch(kin_batch, "right_arm", np.radians(qs_deg), np.radians(waist))
        clouds = FC.envelope_clouds(fr, holding, ENV_CONST)
        m = FC.table_obstacle_metrics(
            clouds["xyz"], clouds["r"], clouds["is_hand"], clouds["is_bottle"], clouds["valid"],
            (TX0, TX1), (TY0, TY1), TM, BOTTLE_LIFT_TOL_MM,
            OBST_MIN_H_MM, OBST_MARGIN_MM, OBST_EXCL_MM,
            {"n": n_pl, "d": d_pl}, cvol, exclude_bottle, WALL["v"], n + 1, n,
            mirror_y=MIRROR)
        viol, min_clear, worst = m["table_viol"], m["table_min_clear_mm"], m["worst"]
        obs_viol, obs_min, obs_worst = m["obst_viol"], m["obst_min_clear_mm"], m["obs_worst"]
        if holding:
            up_vals = FC.upright_deg_from_frames(fr, kin_batch.tcp_se3["right_arm"])
            up_max = float(np.max(up_vals)) if len(up_vals) else 0.0
        else:
            up_max = 0.0
        worst_path, vlist = FC.check_path_fast(kin_batch, [q0, q1], waist, head, left, 18)
        lim = lim_box

        def inb(qq):
            p = kin.fk_arm_pose("right_arm", qq, waist_q_deg=waist, use_tcp=True)
            return (lim["x"][0] <= p[0] <= lim["x"][1] and lim["y"][0] <= p[1] <= lim["y"][1]
                    and lim["z"][0] <= p[2] <= lim["z"][1])

        ob = inb(q1) or exempt_box
        lbad = sdk_limits_ok(q1) + (sdk_limits_ok(q0, tol_out=10.0) if exempt_box else [])
        up_ok = (not holding) or up_max <= UPRIGHT["path"]
        ok = (viol == 0) and (obs_viol == 0) and (worst_path["min_mm"] >= SELF_MIN) and (len(vlist) == 0) \\
            and ob and not lbad and up_ok
        ck = {"table_min_clear_mm": (None if min_clear >= 1e8 else round(min_clear, 1)), "table_viol": viol,
              "obst_min_clear_mm": (None if obs_min >= 1e8 else round(obs_min, 1)), "obst_viol": obs_viol,
              "self_min_mm": round(float(worst_path["min_mm"]), 1), "self_danger": len(vlist), "in_box": bool(ob),
              "box_exempt": bool(exempt_box), "limits_bad": lbad, "upright_max_deg": round(up_max, 1),
              "upright_limit_deg": float(UPRIGHT["path"]), "holding": bool(holding), "ok": bool(ok)}
        if verbose:
            print("    %-26s 桌内净空 %5s  穿桌 %-3d 障碍净空 %5s  穿障 %-3d 自碰 %4.0f 危险 %d 盒内 %-5s 限位 %-4s 竖直 %4.1f° %s"
                  % (name, ("%.0f" % min_clear) if min_clear < 1e8 else "桌外", viol,
                     ("%.0f" % obs_min) if obs_min < 1e8 else "无障碍", obs_viol, worst_path["min_mm"], len(vlist),
                     ("豁免" if exempt_box else ob), "OK" if not lbad else lbad, up_max, "OK" if ok else "FAIL"))
            if worst and min_clear < 1e8:
                print("        最差点 t=%.2f (%.0f, %.0f) 球底 %.0f" % worst)
            if obs_worst:
                print("        障碍最差点 t=%.2f (%.0f, %.0f) 障碍高 %.0f 高差 %.0f %s" % obs_worst)
        if DEBUG and not verbose and (obs_worst or worst):
            print("        [DEBUG] %-22s %s %s" % (
                name, ("障碍 t=%.2f (%.0f, %.0f) 障碍高 %.0f 高差 %.0f %s" % obs_worst) if obs_worst else "",
                ("桌 t=%.2f (%.0f, %.0f) 球底 %.0f" % worst) if (worst and min_clear < 1e8) else ""))
        ck["summary"] = "桌内净空 %s mm 穿桌 %d 障碍净空 %s mm 穿障 %d 自碰 %.0f mm 危险 %d 盒内 %s 限位 %s 竖直 %.1f°" % (
            ck["table_min_clear_mm"], viol, ck["obst_min_clear_mm"], obs_viol, ck["self_min_mm"], len(vlist), ob,
            "OK" if not lbad else lbad, up_max)
        return ok, ck

'''
src = src[:s0] + new_seg + src[s1:]

# ---------------------------------------------------------------- P4 hips warning
old_hips = '''    print("    腰=%.2f 头=[%.2f, %.2f]  高度 hips=%.1f mm%s" % (
        waist_t, head_t[0], head_t[1], float(pose.get("hips_height_mm", float("nan"))),
        "   ← 左臂模式：规划帧内 y 已镜像，日志坐标在真实世界取反 y 即可" if MIRROR else ""))'''
new_hips = '''    hips_mm = float(pose.get("hips_height_mm", float("nan")))
    print("    腰=%.2f 头=[%.2f, %.2f]  高度 hips=%.1f mm%s" % (
        waist_t, head_t[0], head_t[1], hips_mm,
        "   ← 左臂模式：规划帧内 y 已镜像，日志坐标在真实世界取反 y 即可" if MIRROR else ""))
    # P4：每次回阻尼 hips 会累计下沉 3~5 mm，基座随躯干下沉会把肘角/桌沿余量顶到边界。
    hips_low_warn = bool(np.isfinite(hips_mm) and hips_mm < 515.0)
    if hips_low_warn:
        print("    [WARN] hips=%.1f mm < 515：累计下沉会把肘角/桌沿余量顶到边界；"
              "请按 SOP 先调高到 ~523 mm 再规划（P4）" % hips_mm)'''
assert old_hips in src
src = src.replace(old_hips, new_hips)

# ---------------------------------------------------------------- P5 plane warning
old_plane = '''    if tilt > 10.0 or not (-200.0 <= tz_at(bx, by) <= 50.0):
        print("    [BLOCK] 桌面平面拟合异常（倾斜 %.1f°、瓶处桌面 z=%.1f mm）——可能拍到了竖直面；请重新取帧或调整头部" % (
            tilt, tz_at(bx, by)))
        return 2
'''
new_plane = old_plane + '''
    # P5：桌面平面拟合不稳（同一场景倾斜 3.7~6.9、瓶处 z -36~+1.4 都出现过）。
    # 这里只告警不改轨迹：倾斜/内点率/两套拟合高度差任一项异常时，提示重新取帧或改用固定桌面模型。
    plane_warn = []
    if tilt > 5.0:
        plane_warn.append("倾斜 %.1f° >5°" % tilt)
    _inl = float(getattr(cvol, "inlier_ratio", 0.0) or 0.0)
    if 0.0 < _inl < 0.35:
        plane_warn.append("cvol 内点率 %.2f <0.35" % _inl)
    # 两套平面拟合的一致性：把 detect 的相机系平面变换到基座系，在瓶轴处比较桌面 z。
    # 不能直接比 plane.z_base_mm 与 cvol.table_z_base_mm：两者参考点不同（质心 vs 原点投影），
    # 会误报 30~40 mm（2026-12-04 17:2x 实测）。
    if plane is not None:
        _Tbc = calib.get_T_base_cam(waist_t, head_t[0], head_t[1])
        _nb = _Tbc[:3, :3] @ np.asarray(plane.normal_cam, dtype=float)
        _cb = _Tbc[:3, :3] @ np.asarray(plane.centroid_cam, dtype=float) + _Tbc[:3, 3]
        _db = -float(_nb @ _cb)
        if abs(float(_nb[2])) > 1e-6:
            _yq = -by if MIRROR else by
            _z_det = (-_db - _nb[0] * (bx / 1000.0) - _nb[1] * (_yq / 1000.0)) / _nb[2] * 1000.0
            _dz = abs(float(_z_det) - tz_at(bx, by))
            if _dz > 15.0:
                plane_warn.append("detect/cvol 在瓶轴处桌面 z 差 %.1f mm >15" % _dz)
    if plane_warn:
        print("    [WARN] 桌面平面一致性（P5）：%s；建议重新取帧/托平头部，或改用固定桌面模型"
              % "；".join(plane_warn))
'''
assert old_plane in src
src = src.replace(old_plane, new_plane)

# ---------------------------------------------------------------- plan JSON warnings
old_state = '''            "state": {"waist_deg": waist, "head_deg": head, "hips_height_mm": pose.get("hips_height_mm"),
                      "right_arm_deg": q_now, "left_arm_deg": left},
            "target": {"cls": tgt["cls"], "conf": float(tgt["conf"]), "axis_xy": [bx, by], "radius_mm": r_bot,
                       "grasp_tcp": [gx, gy, tz_at(gx, gy) + zt_]},
            "table": {"normal": [float(v) for v in n_pl], "d": d_pl, "tilt_deg": tilt, "z_at_bottle": tz_at(bx, by)},'''
new_state = '''            "state": {"waist_deg": waist, "head_deg": head, "hips_height_mm": pose.get("hips_height_mm"),
                      "hips_low_warn": bool(hips_low_warn),
                      "right_arm_deg": q_now, "left_arm_deg": left},
            "target": {"cls": tgt["cls"], "conf": float(tgt["conf"]), "axis_xy": [bx, by], "radius_mm": r_bot,
                       "grasp_tcp": [gx, gy, tz_at(gx, gy) + zt_]},
            "table": {"normal": [float(v) for v in n_pl], "d": d_pl, "tilt_deg": tilt,
                      "z_at_bottle": tz_at(bx, by), "warnings": plane_warn},'''
assert old_state in src
src = src.replace(old_state, new_state)

# source label
src = src.replace('"source": "plan_task.py（基于 plan_trial.py 21:53 版 + 抓取调研 pinch 几何）"',
                  '"source": "plan_task_fast.py v2（重基 16:56 现网版；fast 感知/路径检查/C++ IK）"')

open(DST, "w", encoding="utf-8").write(src)
print("written", DST, len(src))
