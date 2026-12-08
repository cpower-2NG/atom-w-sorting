# -*- coding: utf-8 -*-
"""抓取动作仿真验证 —— 完整关节轨迹的安全性/合理性检查

对每个可抓目标：
  1. 关节空间逐点插值（模拟 execute.py 的 S-curve 下发）
  2. 每 1° 采样一次，做 FK 得到末端实际路径
  3. 检查：末端路径是否穿桌 / 撞防撞体 / 关节是否越限 / 速度是否超限
  4. 输出关节加速度峰值（判断动作是否"突兀"）

不碰机器人、不使能。纯仿真。
"""
from __future__ import annotations
import sys
import numpy as np
import yaml

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
from atom_skill.kinematics import AtomKinematics

MAX_VEL_DEG_S = 45.0
MAX_ACC_DEG_S2 = 90.0


class TrajectorySim:
    def __init__(self, kin, cvol=None, table_z_mm=None, margin_mm=25.0,
                 exclude_xy=None):
        self.kin = kin
        self.cvol = cvol
        self.table_z_mm = table_z_mm
        self.margin = margin_mm
        # 抓取目标自身要从防撞体积里排除（它本来就是障碍，但必须能到达）
        self.exclude_xy = exclude_xy

    # -------------------------------------------------
    def joint_trajectory(self, q_a, q_b, hz=100.0, vel_scale=0.25, min_dur=0.4):
        """S-curve 关节空间插值，返回 (N,7) 关节角序列和 dt

        smoothstep 峰值速度为平均速度的 1.5 倍，故 dur = 1.5*Δq/vmax 恰好用满限速。
        """
        q_a = np.asarray(q_a, float)
        q_b = np.asarray(q_b, float)
        delta = q_b - q_a
        max_d = float(np.max(np.abs(delta)))
        if max_d < 1e-9:
            return np.array([q_a]), 1.0 / hz
        vmax = MAX_VEL_DEG_S * max(0.05, min(1.0, vel_scale))
        dur = max(min_dur, 1.5 * max_d / max(0.02, vmax))
        steps = max(20, int(dur * hz))
        ts = np.linspace(0, 1, steps + 1)
        s = ts * ts * (3.0 - 2.0 * ts)
        return q_a[None, :] + delta[None, :] * s[:, None], 1.0 / hz

    # -------------------------------------------------
    def check_segment(self, arm, q_a_deg, q_b_deg, waist_deg, name,
                      hz=100.0, vel_scale=0.25, verify_fk_step=5,
                      start_pose_override=None, is_recovery=False):
        """检查一段关节运动。返回 dict。

        is_recovery=True 时（从不合规姿态回收到预备位），
        起点越界是已知前提，只检查终点是否合规、以及过程中是否出现
        比起点更糟的越界（例如闯进桌面）。
        """
        Q, dt = self.joint_trajectory(q_a_deg, q_b_deg, hz=hz, vel_scale=vel_scale)
        n = len(Q)

        dq = np.diff(Q, axis=0) / dt                 # deg/s
        ddq = np.diff(dq, axis=0) / dt               # deg/s^2
        vmax = float(np.max(np.abs(dq))) if len(dq) else 0.0
        amax = float(np.max(np.abs(ddq))) if len(ddq) else 0.0

        # FK 采样检查末端轨迹
        bad_safety = []
        bad_cvol = []
        zs = []
        worst_z = 1e9
        for i in range(0, n, verify_fk_step):
            q7 = Q[i]
            pose = self.kin.fk_arm_pose(arm, q7, waist_q_deg=waist_deg, use_tcp=True)
            zs.append(float(pose[2]))
            worst_z = min(worst_z, float(pose[2]))
            ok, msg = self.kin.check_workspace(
                arm, pose, table_z_mm=self.table_z_mm, table_z_margin_mm=self.margin)
            if not ok:
                bad_safety.append((i, round(float(pose[0]), 1), round(float(pose[1]), 1),
                                   round(float(pose[2]), 1), msg))
            if self.cvol is not None:
                h_above = (float(pose[2]) - float(self.table_z_mm))                     if self.table_z_mm is not None else None
                blk, why = self.cvol.is_blocked(
                    pose[0], pose[1], tcp_radius_mm=35.0, frame="base",
                    exclude_xy=self.exclude_xy,
                    max_height_mm=(h_above + 10.0) if h_above is not None else None)
                if blk:
                    bad_cvol.append((i, round(float(pose[0]), 1), round(float(pose[1]), 1), why))

        # 回收集合：起点可能本来就低于桌面（手臂自然下垂），
        # 只判定"是否比起点更低"——即真正朝桌面里钻的行为
        if is_recovery:
            end_pose = self.kin.fk_arm_pose(arm, q_b_deg, waist_q_deg=waist_deg, use_tcp=True)
            end_ok, end_msg = self.kin.check_workspace(
                arm, end_pose, table_z_mm=self.table_z_mm, table_z_margin_mm=self.margin)
            start_z = float(self.kin.fk_arm_pose(arm, q_a_deg, waist_q_deg=waist_deg,
                                                use_tcp=True)[2])
            # 比起点低超过 10mm 才算"往下钻"
            severe = [v for v in bad_safety if v[3] < start_z - 10.0]
            bad_safety = severe
            recovery = {"end_ok": bool(end_ok), "end_msg": end_msg,
                        "start_z": round(start_z, 1),
                        "end_pose": [round(float(v), 1) for v in end_pose]}
        else:
            recovery = None

        # 末端实际路径长度（判断动作是否绕远路）
        path_len = 0.0
        prev_p = None
        for i in range(0, n, verify_fk_step):
            p = self.kin.fk_arm_pose(arm, Q[i], waist_q_deg=waist_deg, use_tcp=True)[:3]
            if prev_p is not None:
                path_len += float(np.linalg.norm(np.array(p) - prev_p))
            prev_p = np.array(p)
        # 直线距离（起点到终点）
        p_a = self.kin.fk_arm_pose(arm, q_a_deg, waist_q_deg=waist_deg, use_tcp=True)[:3]
        p_b = self.kin.fk_arm_pose(arm, q_b_deg, waist_q_deg=waist_deg, use_tcp=True)[:3]
        straight = float(np.linalg.norm(np.array(p_b) - np.array(p_a)))
        ratio = round(path_len / straight, 2) if straight > 1e-3 else None

        return {
            "segment": name,
            "samples": n,
            "duration_s": round(n * dt, 2),
            "joint_travel_deg": round(float(np.sum(np.abs(np.diff(Q, axis=0)))), 1),
            "max_joint_delta_deg": round(float(np.max(np.abs(np.array(q_b_deg) - np.array(q_a_deg)))), 2),
            "max_vel_deg_s": round(vmax, 1),
            "vel_ok": vmax <= MAX_VEL_DEG_S + 1e-6,
            "max_acc_deg_s2": round(amax, 1),
            "acc_ok": amax <= MAX_ACC_DEG_S2 * 3,
            "z_range_mm": [round(min(zs), 1), round(max(zs), 1)],
            "path_len_mm": round(path_len, 1),
            "straight_mm": round(straight, 1),
            "detour_ratio": ratio,
            "safety_violations": len(bad_safety),
            "safety_detail": bad_safety[:3],
            "cvol_blocks": len(bad_cvol),
            "cvol_detail": bad_cvol[:3],
            "recovery": recovery,
            "worst_z_mm": round(worst_z, 1),
        }


def simulate_target(kin, cfg, cvol, st, plan, vel_scale=0.25, start_from_home=False):
    """对一个目标的完整抓取序列做仿真

    真机流程必定是：当前位置 -> 安全预备位 -> 预接近 -> 抓取 -> 抬起
    当前实测姿态若已在工作空间外（缩在身前），必须先回预备位再规划。
    """
    arm = plan["arm"]
    key = "left_arm_deg" if arm == "left_arm" else "right_arm_deg"
    tgt = plan.get("target_base_mm") or []
    excl = (float(tgt[0]), float(tgt[1]), 45.0) if len(tgt) >= 2 else None
    sim = TrajectorySim(kin, cvol=cvol, table_z_mm=plan.get("table_z_mm"),
                        margin_mm=float(cfg["robot"]["safety"].get("table_z_margin_mm", 25.0)),
                        exclude_xy=excl)

    results = []
    q_cur = list(st[key])

    # 起步检查：当前姿态本身是否在工作空间内
    p_cur = kin.fk_arm_pose(arm, q_cur, waist_q_deg=st["waist_deg"], use_tcp=True)
    ok_cur, msg_cur = kin.check_workspace(arm, p_cur,
                                          table_z_mm=plan.get("table_z_mm"),
                                          table_z_margin_mm=25.0)
    results.append({
        "segment": "当前姿态检查", "is_precheck": True,
        "ok": bool(ok_cur), "pose": [round(float(v), 1) for v in p_cur],
        "reason": "" if ok_cur else msg_cur,
    })

    # 如需从预备位起步，插入 home 段
    if start_from_home and not ok_cur:
        home = cfg.get("home_pose_deg", {}).get(
            "right_arm" if arm == "right_arm" else "left_arm")
        if home:
            r = sim.check_segment(arm, q_cur, home, st["waist_deg"],
                                  "home(回预备位)", vel_scale=vel_scale,
                                  is_recovery=True)
            r["is_home_transition"] = True
            results.append(r)
            q_cur = list(home)

    order = ["pre_approach", "grasp", "lift"]
    for stage_name in order:
        s = plan["stages"].get(stage_name)
        if not s or not s.get("ok") or not s.get("q_deg"):
            results.append({"segment": stage_name, "skipped": True,
                            "reason": (s or {}).get("reason", "无解")})
            break
        r = sim.check_segment(arm, q_cur, s["q_deg"], st["waist_deg"], stage_name,
                              vel_scale=vel_scale)
        results.append(r)
        q_cur = s["q_deg"]
    return results


if __name__ == "__main__":
    print("本模块由 verify_grasp_sim.py 调用")
