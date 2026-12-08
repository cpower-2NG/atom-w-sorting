# -*- coding: utf-8 -*-
"""逐姿态抓取仿真（全手点云都参与推/夹判定）。被 strategy_scan / run_grid 调用。"""
from __future__ import annotations

import math

import numpy as np

from strategy_scan import (GB, H_B, PEN_T, R_B, STALL_DEPTH, Z_MARGIN, FINGERS, contacts, pair_quality)

TRAVEL, STEP = 100.0, 2.0


def simulate(model, mp, st_, Xw, Yw, zt):
    """返回仿真结束状态 dict：pos(瓶心 H 系), th[4], gi, bi, stall, touched。
    st_["bottle"] 可给一个 bottle_shape.Bottle（半径随高度的旋转体/椭圆截面）；不给则是 Ø65×115 等径圆柱。"""
    shape = st_.get("bottle")
    pos = [-float(Yw), -float(Xw) + 52.0]          # H 系瓶心：x_h=-Y_w, y_h=-X_w+52
    ztop, ztab = float(zt) - (shape.height if shape is not None else H_B), float(zt)
    zr_lo, zr_hi = ztop + Z_MARGIN, ztab - Z_MARGIN
    th = [mp.finger_deg(st_["pre_f"])] * 4
    gi, bi = int(round(mp.thumb_rot_deg(st_["pre_q5"]) / GB)), int(round(mp.thumb_flex_deg(st_["pre_q4"]) / GB))
    stall = {"f": [None] * 4, "g": None, "b": None}
    touched = [False]

    def parts():
        P = [model.palm]
        for i in range(4):
            t = int(round(th[i]))
            P += [model.FP[i][0][t], model.FP[i][1][t]]
        P.append(model.TP[gi, bi])
        return np.concatenate(P)

    def pen_depth(P):
        """所有手点的 (穿透深度 >0 数组, 外法线 (n,2))。"""
        if shape is not None:
            return shape.sdf(P, pos, ztab)
        dx = pos[0] - P[:, 0]
        dy = pos[1] - P[:, 1]
        dist = np.hypot(dx, dy)
        inv = 1.0 / np.maximum(dist, 1e-6)
        return R_B - dist, np.stack([-dx * inv, -dy * inv], 1)

    def resolve(P):
        """把瓶心推离所有穿透点。返回 (残余最大穿透, 推之前穿透点数)。"""
        nonlocal pos
        zin = (P[:, 2] > zr_lo) & (P[:, 2] < zr_hi)
        n_pre = 0
        for it in range(4):
            depth, nrm = pen_depth(P)
            pen = (depth > PEN_T) & zin
            n = int(pen.sum())
            if n == 0:
                break
            if it == 0:
                n_pre = n
            dp = depth[pen]
            mx = float((-nrm[pen, 0] * dp).sum()) / n     # 瓶被推离手点：沿外法线反方向
            my = float((-nrm[pen, 1] * dp).sum()) / n
            mag = math.hypot(mx, my)
            if mag < 1e-9:
                break
            cap = min(mag, 6.0) / mag
            pos[0] += mx * cap
            pos[1] += my * cap
        depth, _ = pen_depth(P)
        pen = (depth > PEN_T) & zin
        res = float(depth[pen].max()) if pen.any() else 0.0
        return res, n_pre

    # ---- 进入（手位置控制：只推不停）
    P = parts()
    n = int(round(TRAVEL / STEP))
    if st_.get("entry", "side") == "side":
        pos[0] -= TRAVEL
        for _ in range(n):
            pos[0] += STEP
            touched[0] |= resolve(P)[1] > 0
    else:
        pos[1] += TRAVEL
        for _ in range(n):
            pos[1] -= STEP
            touched[0] |= resolve(P)[1] > 0

    entry_state = dict(pos=tuple(pos), touched=touched[0])
    touched[0] = False

    # ---- 闭合序列
    def blocked(kind, i, old):
        if kind == "f":
            th[i] = float(old)
            stall["f"][i] = float(old)
        elif kind == "g":
            gi_f[0] = old
            stall["g"] = old * GB
        else:
            bi_f[0] = old
            stall["b"] = old * GB

    def move_to(kind, i, cur, tgt):
        """从 cur 逐步走到 tgt（整数步：手指 1°，拇指一格 2°）。夹住即回退到上一步并记录。"""
        while cur != tgt:
            nxt = cur + (1 if tgt > cur else -1)
            if kind == "f":
                th[i] = float(nxt)
            elif kind == "g":
                gi_f[0] = nxt
            else:
                bi_f[0] = nxt
            res, npre = resolve(parts())
            touched[0] |= npre > 0
            if res > STALL_DEPTH:
                blocked(kind, i, cur)
                return
            cur = nxt

    gi_f, bi_f = [gi], [bi]
    for act, q in st_["seq"]:
        if act == "fingers":
            tgt = int(round(mp.finger_deg(q)))
            for i in range(4):
                move_to("f", i, int(round(th[i])), tgt)
        elif act == "rot":
            move_to("g", 0, gi_f[0], int(round(mp.thumb_rot_deg(q) / GB)))
        elif act == "press":
            move_to("b", 0, bi_f[0], int(round(mp.thumb_flex_deg(q) / GB)))
    return dict(pos=tuple(pos), th=[float(v) for v in th], gi=gi_f[0], bi=bi_f[0], stall=stall, touched=touched[0],
                ztop=ztop, ztab=ztab, entry=entry_state)


def analyze(model, mp, st_, Xw, Yw, zt, s):
    shape = st_.get("bottle")
    cx, cy = s["pos"]
    c = np.array([cx, cy])
    ztop, ztab = s["ztop"], s["ztab"]

    def cont(P):
        """侧面接触点 (点, 绕轴角°)：到手点处瓶面 1 mm 以内且 z 在瓶高范围内。"""
        if shape is None:
            return contacts(P, c, ztop, ztab)
        depth, _ = shape.sdf(P, c, ztab)
        m = (depth > -1.0) & (P[:, 2] > ztop + Z_MARGIN) & (P[:, 2] < ztab - Z_MARGIN)
        if not m.any():
            return None
        Q = P[m]
        return Q, np.degrees(np.arctan2(Q[:, 1] - c[1], Q[:, 0] - c[0]))
    fa, fl, zs, fang = [], [], [], []
    zmax = -1e9
    for i in range(4):
        t = int(round(s["th"][i]))
        angs, linkmask, zz = [], 0, []
        for bit, P in ((1, model.FP[i][0][t]), (2, model.FP[i][1][t])):
            zmax = max(zmax, float(P[:, 2].max()))
            r = cont(P)
            if r is not None:
                linkmask |= bit
                angs.append(r[1])
                zz.append(r[0][:, 2])
        if angs:
            fa.append(np.concatenate(angs))
            fl.append(linkmask)
            zs.append(np.concatenate(zz))
    fa_all = np.concatenate(fa) if fa else None
    ct = cont(model.TP[s["gi"], s["bi"]])
    cp = cont(model.palm)
    th_ang = ct[1] if ct is not None else None
    pa = cp[1] if cp is not None else None

    def wang(a):
        return None if a is None else (270.0 - a) % 360.0

    def circ(a):
        if a is None or len(a) == 0:
            return None
        return round(float(np.degrees(np.angle(np.exp(np.radians(wang(a)) * 1j).mean())) % 360.0), 0)

    pairs = {"ft": pair_quality(fa_all, th_ang), "fp": pair_quality(fa_all, pa), "tp": pair_quality(th_ang, pa)}
    mus = {k: v[1] for k, v in pairs.items() if v[1] is not None}
    mu_req = min(mus.values()) if mus else None
    gap = None
    allang = [x for x in (fa_all, th_ang, pa) if x is not None]
    if any(len(x) for x in allang):
        s_ = np.sort(np.unique(np.round(np.concatenate([x for x in allang if len(x)]), 1)))
        if len(s_) > 1:
            gap = float(np.max(np.diff(np.r_[s_, s_[0] + 360.0])))
    zs = np.concatenate(zs) if zs else np.array([])
    Xw_f, Yw_f = float(-cy + 52.0), float(-cx)
    thumb_in = ct is not None
    fs = [v for v in s["stall"]["f"] if v is not None]
    squeeze = bool((s["stall"]["b"] is not None) or (thumb_in and fs))
    return {
        "pose": (float(Xw), float(Yw), float(zt)),
        "bottle_rel": (round(Xw_f, 1), round(Yw_f, 1)),
        "push": (round(Xw_f - Xw, 1), round(Yw_f - Yw, 1)),
        "push_entry": (round(float(-s["entry"]["pos"][1] + 52.0) - Xw, 1), round(float(-s["entry"]["pos"][0]) - Yw, 1)),
        "entry_touch": bool(s["entry"]["touched"]), "close_touch": bool(s["touched"]),
        "n_finger": int(len(fl)), "finger_links": fl,
        "qc": [round(mp.q_from_theta(v), 1) for v in s["th"]],
        "theta_stall": s["stall"]["f"],
        "q4": round(53.6 - s["bi"] * GB / mp.kb, 1), "q5": round(165.0 - s["gi"] * GB / mp.kr, 1),
        "press_stall_q4": (round(53.6 - s["stall"]["b"] / mp.kb, 1) if s["stall"]["b"] is not None else None),
        "rot_stall_q5": (round(165.0 - s["stall"]["g"] / mp.kr, 1) if s["stall"]["g"] is not None else None),
        "thumb_contact": thumb_in, "squeeze": squeeze,
        "psi": {k: v[0] for k, v in pairs.items()}, "mu_req": (round(mu_req, 3) if mu_req is not None else None),
        "best_pair": (min(mus, key=mus.get) if mus else None), "gap": gap,
        "ang_finger": circ(fa_all), "ang_thumb": circ(th_ang), "ang_palm": circ(pa),
        "palm_contact": cp is not None,
        "table_clear": round(float(ztab - zmax), 1),
        "finger_z": ([round(float(ztab - zs.max()), 1), round(float(ztab - zs.min()), 1)] if len(zs) else None),
        "thumb_z": ([round(float(ztab - ct[0][:, 2].max()), 1), round(float(ztab - ct[0][:, 2].min()), 1)] if ct is not None else None),
    }


def classify(r, clear_min=10.0):
    """0 抓不住 / 1 需 μ≤0.8 / 2 需 μ≤0.5。条件：拇指接触、(≥2 指或掌)接触、净空够。"""
    if r["table_clear"] < clear_min or not r["thumb_contact"]:
        return 0
    if r["n_finger"] < 2 and not r["palm_contact"]:
        return 0
    mu = r["mu_req"]
    if mu is None:
        return 0
    return 2 if mu <= 0.5 else (1 if mu <= 0.8 else 0)


def f1(v, n=1):
    return "-" if v is None else ("%." + str(n) + "f") % v


def fmt(r):
    return ("瓶移=(%5s,%5s) 指%d%s q4/q5=%s/%s 压停q4=%s 拇指=%d 夹=%s 角(指%s 拇%s 掌%s) 对向=%s μ=%s(%s) 掌=%d 净空=%s 指z=%s 拇z=%s"
            % (f1(r["push"][0]), f1(r["push"][1]), r["n_finger"], r["finger_links"], f1(r["q4"]), f1(r["q5"]),
               f1(r["press_stall_q4"]), r["thumb_contact"], int(r["squeeze"]), f1(r["ang_finger"], 0), f1(r["ang_thumb"], 0),
               f1(r["ang_palm"], 0), f1(r["psi"].get(r["best_pair"]) if r["best_pair"] else None, 0), f1(r["mu_req"], 2),
               r["best_pair"], r["palm_contact"], f1(r["table_clear"], 0),
               None if r["finger_z"] is None else [round(v) for v in r["finger_z"]],
               None if r["thumb_z"] is None else [round(v) for v in r["thumb_z"]]))


def run_one(model, mp, st_, Xw, Yw, zt):
    s = simulate(model, mp, st_, Xw, Yw, zt)
    r = analyze(model, mp, st_, Xw, Yw, zt, s)
    r["cls"] = classify(r)
    return r
