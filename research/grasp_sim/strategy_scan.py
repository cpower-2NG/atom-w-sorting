# -*- coding: utf-8 -*-
"""抓取策略容差扫描（v2：瓶子可被推走，被两面夹住才停）

手：官方 URDF 关节链 + 官方 STL 点云（Linker Hand O6 右手）。瓶：Ø65×115 竖直圆柱，立在桌面。
所有位姿用腕系 W 表示（右臂 rpy=(0,0,0) 时与基座系同向）：X_w 手指方向，Y_w 掌面法向，Z_w 竖直。
  Xw   瓶轴在腕前多少 mm（手指根 188.5，指尖约 266）
  Yw   瓶轴在掌面一侧多少 mm（TCP 名义 35；掌前缘表面约 +10..+14）
  zt   桌面在腕轴下方多少 mm（= 抓取高度；空间核查推荐 75）

每一步（进入平移 / 四指 1° / 拇指 2°）都做"推/夹"判定：
  所有穿透瓶体的手部点各给出一个"把瓶心推离自己"的位移；同向 -> 瓶滑动（被推走）；
  反向抵消、残余穿透 > 2.5mm -> 瓶被夹住，该关节停在这一步（记 θ_c / γ_c / β_c）。
最后统计侧面接触点绕瓶轴的角度 -> 四指-拇指最大对向角 ψ -> 保持所需摩擦 μ_req = tan(90° - ψ/2)。

不含：力、瓶倾倒、桌面摩擦、手指被动柔顺。纯几何，用来比较策略和找容差窗口。
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from o6grasp import O6Hand, FINGERS  # noqa: E402

R_B, H_B = 32.5, 115.0
Q_OPEN_F, Q_OPEN_ROT, Q_OPEN_FLEX = 176.7, 165.0, 53.6
TH_MAX, G_MAX, B_MAX = 96, 80, 40
GB = 2.0                 # 拇指网格步长（°）
PEN_T = 1.0              # 穿透判定起始深度（点云间距 2.5mm）
STALL_DEPTH = 2.5        # 推不开、判"夹住"的残余穿透
Z_MARGIN = 3.0           # 离瓶顶/瓶底多少 mm 以内不算侧面接触


class Map:
    """DDS 角(deg) -> URDF 关节角(deg)。尺度是假设，见报告。"""

    def __init__(self, kf=0.587, kb=0.5166, kr=1.0):
        self.kf, self.kb, self.kr = kf, kb, kr

    def finger_deg(self, q):
        return float(np.clip(self.kf * (Q_OPEN_F - q), 0.0, TH_MAX))

    def thumb_rot_deg(self, q5):
        return float(np.clip(self.kr * (Q_OPEN_ROT - q5), 0.0, G_MAX))

    def thumb_flex_deg(self, q4):
        return float(np.clip(self.kb * (Q_OPEN_FLEX - q4), 0.0, B_MAX))

    def q_from_theta(self, theta):
        return Q_OPEN_F - theta / self.kf


class Model:
    def __init__(self, data_dir):
        h = self.hand = O6Hand(os.path.join(data_dir, "atom_official.urdf"), data_dir, voxel_mm=2.5)
        self.FP = []
        for f in FINGERS:
            lp, ld = "R_%s_proximal" % f, "R_%s_intermediate" % f
            A = np.empty((TH_MAX + 1, len(h.cloud[lp]), 3))
            D = np.empty((TH_MAX + 1, len(h.cloud[ld]), 3))
            for t in range(TH_MAX + 1):
                T = h.fk({"R_%s_proximal_joint" % f: math.radians(t)})
                A[t] = (T[lp][:3, :3] @ h.cloud[lp].T).T + T[lp][:3, 3]
                D[t] = (T[ld][:3, :3] @ h.cloud[ld].T).T + T[ld][:3, 3]
            self.FP.append((A, D))
        ng, nb = int(G_MAX / GB) + 1, int(B_MAX / GB) + 1
        tl = ["R_thumb_proximal", "R_thumb_intermediate", "R_thumb_distal"]
        self.tl, self.TN = tl, [len(h.cloud[k]) for k in tl]
        self.TP = np.empty((ng, nb, sum(self.TN), 3))
        for g in range(ng):
            for b in range(nb):
                T = h.fk({"R_thumb_proximal_yaw_joint": math.radians(g * GB),
                          "R_thumb_proximal_pitch_joint": math.radians(b * GB)})
                self.TP[g, b] = np.concatenate([(T[k][:3, :3] @ h.cloud[k].T).T + T[k][:3, 3] for k in tl])
        self.palm = h.cloud["R_hand_base_link"].copy()


def _resolve(P, cx, cy, ztop, ztab):
    """把瓶心推离所有穿透点。返回 (cx, cy, 残余最大穿透, 推之前穿透点数)。"""
    Z = P[:, 2]
    zin = (Z[:, None] > ztop[None, :] + Z_MARGIN) & (Z[:, None] < ztab[None, :] - Z_MARGIN)
    n_pre = np.zeros(len(cx), int)
    for it in range(4):
        dx = cx[None, :] - P[:, None, 0]
        dy = cy[None, :] - P[:, None, 1]
        dist = np.hypot(dx, dy)
        d = dist - R_B
        pen = (d < -PEN_T) & zin
        if not pen.any():
            break
        if it == 0:
            n_pre = pen.sum(0)
        depth = np.where(pen, -d, 0.0)
        inv = 1.0 / np.maximum(dist, 1e-6)
        n = np.maximum(pen.sum(0), 1)
        mx = (dx * inv * depth).sum(0) / n
        my = (dy * inv * depth).sum(0) / n
        mag = np.hypot(mx, my)
        cap = np.minimum(mag, 6.0) / np.maximum(mag, 1e-9)
        cx = cx + mx * cap
        cy = cy + my * cap
    dx = cx[None, :] - P[:, None, 0]
    dy = cy[None, :] - P[:, None, 1]
    d = np.hypot(dx, dy) - R_B
    pen = (d < -PEN_T) & zin
    return cx, cy, np.where(pen, -d, 0.0).max(0), n_pre


class GraspSim:
    def __init__(self, model, chunk=160):
        self.m = model
        self.chunk = chunk

    def _step(self, P, st, can_stall, angle):
        """同一份手部点云 P，把 st 里所有未停的位姿推进一步。就地修改 st。"""
        idx = np.where(st["stall"] < 0)[0] if can_stall else np.arange(len(st["cx"]))
        for a in range(0, len(idx), self.chunk):
            c = idx[a:a + self.chunk]
            cx, cy, res, n_pre = _resolve(P, st["cx"][c], st["cy"][c], st["ztop"][c], st["ztab"][c])
            st["cx"][c], st["cy"][c] = cx, cy
            st["touched"][c[n_pre > 0]] = True
            if can_stall:
                st["stall"][c[res > STALL_DEPTH]] = angle

    def run(self, poses, strat, mp):
        K = len(poses["Xw"])
        cx = -poses["Yw"].astype(float).copy()
        cy = (-poses["Xw"] + 52.0).astype(float).copy()
        zt = np.asarray(poses["zt"], float)
        entry = strat.get("entry", "side")
        travel, step = float(strat.get("travel", 100.0)), 2.0

        th_pre, g_pre, b_pre = mp.finger_deg(strat["pre_f"]), mp.thumb_rot_deg(strat["pre_q5"]), mp.thumb_flex_deg(strat["pre_q4"])
        ip, gi, bi = int(round(th_pre)), int(round(g_pre / GB)), int(round(b_pre / GB))
        P_all = np.concatenate([self.m.palm] + [A[ip] for A, D in self.m.FP]
                               + [D[ip] for A, D in self.m.FP] + [self.m.TP[gi, bi]])
        base = dict(cx=cx.copy(), cy=cy.copy(), ztop=zt - H_B, ztab=zt.copy(),
                    stall=np.full(K, -1.0), touched=np.zeros(K, bool))
        # ---- 进入：手位置控制，只会推不会停
        if entry == "side":       # 手沿 +Y_w 走；瓶相对手的 x_h 从 cx-travel 增到 cx
            base["cx"] = cx - travel
            for _ in range(int(round(travel / step))):
                base["cx"] += step
                self._step(P_all, base, False, 0.0)
        else:                     # 手沿 +X_w 走；瓶相对手的 y_h 从 cy+travel 减到 cy
            base["cy"] = cy + travel
            for _ in range(int(round(travel / step))):
                base["cy"] -= step
                self._step(P_all, base, False, 0.0)

        th_cur = np.full((4, K), th_pre)
        g_cur = np.full(K, g_pre)
        b_cur = np.full(K, b_pre)
        rec = dict(f=[np.full(K, -1.0) for _ in range(4)], g=np.full(K, -1.0), b=np.full(K, -1.0))

        def sub_of(st, act):
            return {k: v[act] for k, v in st.items()}

        def writeback(st, act, sub):
            for k in st:
                st[k][act] = sub[k]

        for act_name, q in strat["seq"]:
            if act_name == "fingers":
                tgt = mp.finger_deg(q)
                for i in range(4):
                    st = dict(cx=base["cx"], cy=base["cy"], ztop=base["ztop"], ztab=base["ztab"],
                              stall=np.where(th_cur[i] >= tgt - 1e-6, 1e9, -1.0), touched=base["touched"])
                    for t in range(int(round(th_pre)) + 1, int(round(tgt)) + 1):
                        act = np.where(st["stall"] < 0)[0]
                        if len(act) == 0:
                            break
                        sub = sub_of(st, act)
                        self._step(np.concatenate([self.m.FP[i][0][t], self.m.FP[i][1][t]]), sub, True, float(t))
                        writeback(st, act, sub)
                        th_cur[i][act] = t
                    base["touched"][:] |= st["touched"]
                    base["cx"][:], base["cy"][:] = st["cx"], st["cy"]
                    rec["f"][i] = np.where(st["stall"] == 1e9, -1.0, st["stall"])
            elif act_name == "rot":
                tgt = mp.thumb_rot_deg(q)
                st = dict(cx=base["cx"], cy=base["cy"], ztop=base["ztop"], ztab=base["ztab"],
                          stall=np.where(g_cur >= tgt - 1e-6, 1e9, -1.0), touched=base["touched"])
                for g in range(gi + 1, int(round(tgt / GB)) + 1):
                    act = np.where(st["stall"] < 0)[0]
                    if len(act) == 0:
                        break
                    sub = sub_of(st, act)
                    self._step(self.m.TP[g, bi], sub, True, g * GB)
                    writeback(st, act, sub)
                    g_cur[act] = g * GB
                base["touched"][:] |= st["touched"]
                base["cx"][:], base["cy"][:] = st["cx"], st["cy"]
                rec["g"] = np.where(st["stall"] == 1e9, -1.0, st["stall"])
            elif act_name == "press":
                tgt = mp.thumb_flex_deg(q)
                gidx = np.round(g_cur / GB).astype(int)
                st = dict(cx=base["cx"], cy=base["cy"], ztop=base["ztop"], ztab=base["ztab"],
                          stall=np.where(b_cur >= tgt - 1e-6, 1e9, -1.0), touched=base["touched"])
                for gg in np.unique(gidx):
                    sel = np.where(gidx == gg)[0]
                    for bj in range(bi + 1, int(round(tgt / GB)) + 1):
                        act = sel[st["stall"][sel] < 0]
                        if len(act) == 0:
                            break
                        sub = sub_of(st, act)
                        self._step(self.m.TP[gg, bj], sub, True, bj * GB)
                        writeback(st, act, sub)
                        b_cur[act] = bj * GB
                base["touched"][:] |= st["touched"]
                base["cx"][:], base["cy"][:] = st["cx"], st["cy"]
                rec["b"] = np.where(st["stall"] == 1e9, -1.0, st["stall"])
        return self.analyze(poses, strat, mp, base, th_cur, g_cur, b_cur, rec)

    def analyze(self, poses, strat, mp, st, th_cur, g_cur, b_cur, rec):
        out = []
        for k in range(len(st["cx"])):
            c = np.array([st["cx"][k], st["cy"][k]])
            ztop, ztab = st["ztop"][k], st["ztab"][k]
            fa, fl, zs = [], [], []
            zmax = -1e9
            for i in range(4):
                t = int(round(th_cur[i, k]))
                angs, linkmask, zz = [], 0, []
                for bit, P in ((1, self.m.FP[i][0][t]), (2, self.m.FP[i][1][t])):
                    zmax = max(zmax, float(P[:, 2].max()))
                    r = contacts(P, c, ztop, ztab)
                    if r is not None:
                        linkmask |= bit
                        angs.append(r[1])
                        zz.append(r[0][:, 2])
                if angs:
                    fa.append(np.concatenate(angs))
                    fl.append(linkmask)
                    zs.append(np.concatenate(zz))
            fa_all = np.concatenate(fa) if fa else None
            g, b = int(round(g_cur[k] / GB)), int(round(b_cur[k] / GB))
            ct = contacts(self.m.TP[g, b], c, ztop, ztab)
            cp = contacts(self.m.palm, c, ztop, ztab)
            th_ang = ct[1] if ct is not None else None
            def wang(a):  # H 系角 -> W 系角
                return None if a is None else (270.0 - a) % 360.0   # H(x_h=-Y_w,y_h=-X_w) -> W：0°=+X_w, 90°=+Y_w
            def circ(a):
                if a is None or len(a) == 0:
                    return None
                v = np.exp(np.radians(wang(a)) * 1j).mean()
                return round(float(np.degrees(np.angle(v)) % 360.0), 0)
            fa_w = wang(fa_all)
            psi_ft, mu_ft = pair_quality(fa_all, th_ang)
            psi_ff, mu_ff = pair_quality(fa_all, fa_all)
            gap = None
            if fa_all is not None or th_ang is not None:
                s_ = np.sort(np.unique(np.round(np.concatenate([x for x in (fa_all, th_ang) if x is not None]), 1)))
                if len(s_) > 1:
                    gap = float(np.max(np.diff(np.r_[s_, s_[0] + 360.0])))
            zs = np.concatenate(zs) if zs else np.array([])
            Xw0, Yw0 = float(poses["Xw"][k]), float(poses["Yw"][k])
            Xw, Yw = float(-st["cy"][k] + 52.0), float(-st["cx"][k])
            out.append({
                "pose": (Xw0, Yw0, float(poses["zt"][k])),
                "bottle_rel": (round(Xw, 1), round(Yw, 1)),
                "bottle_moved": (round(Xw - Xw0, 1), round(Yw - Yw0, 1)),
                "entry_touch": bool(st["touched"][k]),
                "n_finger": int(len(fl)), "finger_links": fl,
                "theta": [float(v) for v in th_cur[:, k]],
                "theta_stall": [float(rec["f"][i][k]) for i in range(4)],
                "qc": [round(mp.q_from_theta(v), 1) for v in th_cur[:, k]],
                "g": float(g_cur[k]), "b": float(b_cur[k]),
                "g_stall": float(rec["g"][k]), "b_stall": float(rec["b"][k]),
                "thumb_contact": ct is not None,
                "ang_finger": circ(fa_all), "ang_thumb": circ(th_ang),
                "spread_finger": (round(float(np.ptp(fa_w)), 0) if fa_w is not None else None),
                "psi_ft": psi_ft, "mu_ft": mu_ft, "psi_ff": psi_ff, "mu_ff": mu_ff, "gap": gap,
                "palm_contact": cp is not None,
                "table_clear": round(float(ztab - zmax), 1),
                "finger_z": ([round(float(ztab - zs.max()), 1), round(float(ztab - zs.min()), 1)] if len(zs) else None),
                "thumb_z": ([round(float(ztab - ct[0][:, 2].max()), 1), round(float(ztab - ct[0][:, 2].min()), 1)] if ct is not None else None),
            })
        return out


def contacts(P, c, ztop, ztab, thr=1.0):
    """侧面接触点：到瓶轴距离 < R+thr 且 z 在瓶身范围内。返回 (点, 绕轴角°)。"""
    d = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1])
    m = (d < R_B + thr) & (P[:, 2] > ztop + Z_MARGIN) & (P[:, 2] < ztab - Z_MARGIN)
    if not m.any():
        return None
    Q = P[m]
    return Q, np.degrees(np.arctan2(Q[:, 1] - c[1], Q[:, 0] - c[0]))


def pair_quality(angA, angB):
    """两组接触角之间的最大对向角 ψ(°) 与所需摩擦 μ_req。"""
    if angA is None or angB is None or len(angA) == 0 or len(angB) == 0:
        return None, None
    d = np.abs(((angA[:, None] - angB[None, :]) + 180.0) % 360.0 - 180.0)
    psi = float(d.max())
    return psi, float(math.tan(math.radians(90.0 - psi / 2.0)))


def classify(r, min_fingers=2, clear_min=10.0):
    """0 抓不住 / 1 需 μ≤0.8 / 2 需 μ≤0.5。桌面净空 <10mm 判 0。"""
    if r["table_clear"] < clear_min:
        return 0
    if r["thumb_contact"] and r["n_finger"] >= min_fingers and r["mu_ft"] is not None:
        if r["mu_ft"] <= 0.5:
            return 2
        if r["mu_ft"] <= 0.8:
            return 1
    return 0


def make_poses(Xw, Yw, zt):
    X, Y, Z = np.meshgrid(np.asarray(Xw, float), np.asarray(Yw, float), np.asarray(zt, float), indexing="ij")
    return {"Xw": X.ravel(), "Yw": Y.ravel(), "zt": Z.ravel()}


def strat(pre_f=140, pre_q4=53.6, pre_q5=165, entry="side", seq=()):
    return dict(pre_f=pre_f, pre_q4=pre_q4, pre_q5=pre_q5, entry=entry, seq=list(seq))


FING_102 = ("fingers", 102)
ROT_90 = ("rot", 90)
STRATS = {
    "A_official":      strat(seq=[FING_102, ROT_90, ("press", 38)]),
    "A_press0":        strat(seq=[FING_102, ROT_90, ("press", 0)]),
    "B_rot1st":        strat(seq=[ROT_90, FING_102, ("press", 38)]),
    "B_rot1st_p0":     strat(seq=[ROT_90, FING_102, ("press", 0)]),
    "C_pre125":        strat(pre_q5=125, seq=[FING_102, ROT_90, ("press", 38)]),
    "D_full90":        strat(pre_q5=90, seq=[FING_102, ("press", 38)]),
    "E_thumb_set":     strat(seq=[ROT_90, ("press", 20), FING_102]),
    "F_open160":       strat(pre_f=160, seq=[ROT_90, FING_102, ("press", 20)]),
    "D_full90_front":  strat(pre_q5=90, entry="front", seq=[FING_102, ("press", 38)]),
    "C_pre125_front":  strat(pre_q5=125, entry="front", seq=[FING_102, ROT_90, ("press", 38)]),
}


def hand_parts_w(model, theta4, g, b):
    """某构型下各部件点云，转到腕系 W。返回 [(名称, (n,3))]。"""
    def to_W(P):
        Q = np.empty_like(P)
        Q[:, 0] = -P[:, 1] + 52.0
        Q[:, 1] = -P[:, 0]
        Q[:, 2] = -P[:, 2]
        return Q
    out = [("palm", to_W(model.palm))]
    for i, f in enumerate(FINGERS):
        t = int(round(theta4[i]))
        out.append((f + "_prox", to_W(model.FP[i][0][t])))
        out.append((f + "_dist", to_W(model.FP[i][1][t])))
    TP = model.TP[int(round(g / GB)), int(round(b / GB))]
    o = 0
    for k, name in enumerate(model.tl):
        out.append((name.replace("R_thumb_", "thumb_"), to_W(TP[o:o + model.TN[k]])))
        o += model.TN[k]
    return out


def f1(v, n=1):
    return "-" if v is None else ("%." + str(n) + "f") % v


def fmt(r):
    return ("瓶移=(%5s,%5s) 四指接触=%d links=%s q=%s γ=%s β=%s 停(γ%s β%s) 拇指=%d 角(四指%s 拇%s) ψ=%s μ=%s 掌=%d 净空=%s 四指z=%s 拇z=%s"
            % (f1(r["bottle_moved"][0]), f1(r["bottle_moved"][1]), r["n_finger"], r["finger_links"],
               [round(v) for v in r["qc"]], f1(r["g"]), f1(r["b"]), f1(r["g_stall"]), f1(r["b_stall"]),
               r["thumb_contact"], f1(r["ang_finger"], 0), f1(r["ang_thumb"], 0), f1(r["psi_ft"]), f1(r["mu_ft"]), r["palm_contact"], f1(r["table_clear"]),
               None if r["finger_z"] is None else [round(v) for v in r["finger_z"]],
               None if r["thumb_z"] is None else [round(v) for v in r["thumb_z"]]))


if __name__ == "__main__":
    data, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    model = Model(data)
    sim = GraspSim(model)
    print("模型预计算 %.1fs" % (time.time() - t0))
    mp = Map(kf=0.587, kb=0.5166)
    print("映射: 四指 140->θ%.1f° 102->θ%.1f° 90->θ%.1f°；拇旋 165->γ0 125->γ40 90->γ75；拇弯 38->β%.1f° 20->β%.1f° 0->β%.1f°"
          % (mp.finger_deg(140), mp.finger_deg(102), mp.finger_deg(90), mp.thumb_flex_deg(38), mp.thumb_flex_deg(20), mp.thumb_flex_deg(0)))
    poses = make_poses([195.0], [35.0], [75.0])
    res = {}
    for name, st in STRATS.items():
        t1 = time.time()
        r = sim.run(poses, st, mp)[0]
        res[name] = r
        print("%-16s %s  (%.1fs)" % (name, fmt(r), time.time() - t1))
    json.dump(res, open(os.path.join(out, "selfcheck_nominal.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
