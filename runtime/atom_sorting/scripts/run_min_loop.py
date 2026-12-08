# -*- coding: utf-8 -*-
"""ATOM-W 最小抓放闭环（一条路径跑通：抓一个瓶 -> 放一个篮）

只做一件事：找到规则内的一个可达瓶子，抓起来，放进对应篮子。

安全
    ALLOW_MOTION = False（源码硬锁）+ 需同时满足：
      1. 手工把 ALLOW_MOTION 改成 True
      2. 运行时加 --i-have-authorization
      3. 机器人 FSM=2（调试态）且无报警
    三者缺一，只打印计划，绝不创建 DataWriter。

用法
    # 只看计划（默认，不动）
    python run_min_loop.py

    # 真跑（需先改源码 + 加授权参数）
    python run_min_loop.py --go --i-have-authorization
"""
from __future__ import annotations
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
sys.path.insert(0, os.path.join(ROOT, "atom_skill"))

ALLOW_MOTION = False        # ← 硬锁

CFG = os.path.join(ROOT, "config", "robot_config.yaml")
CAL = os.path.join(ROOT, "config", "calibration.yaml")

import pipeline as PL
from atom_skill.kinematics import AtomKinematics
from atom_skill.perception import CameraExtrinsics
from atom_skill.collision_volume import CollisionVolume
from atom_skill.task_planner import (TaskPlanner, SORTING_RULES,
                                     sample_basket_candidates)

# 增益（与 SDK motion_backend / API.md 一致）
KP_ARM = [200.0] + [300.0, 300.0, 300.0, 200.0, 200.0, 200.0, 200.0] * 2 + [100.0, 100.0]
KD_ARM = [8.0] + [15.0, 15.0, 15.0, 8.0, 8.0, 8.0, 8.0] * 2 + [5.0, 5.0]
KP_HAND = 50.0
KD_HAND = 2.0

MAX_VEL_DEG_S = 30.0        # 保守限速（比赛用可到 45）
HZ = 100.0


# ---------------------------------------------------------------------------
# DDS
# ---------------------------------------------------------------------------
def connect_io(with_writers=False):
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

    dp = DomainParticipant(0)
    rd = {
        "upper": DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_)),
        "lower": DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_)),
        "nodes": DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_)),
        "hands": DataReader(dp, Topic(dp, "rt/hands/state", dds_.HandsState_)),
    }
    wr = {}
    if with_writers:
        from cyclonedds.pub import DataWriter
        wr["upper"] = DataWriter(dp, Topic(dp, "rt/upper/cmd", dds_.UpperCmd_))
        wr["hands"] = DataWriter(dp, Topic(dp, "rt/hands/cmd", dds_.HandsCmd_))
    time.sleep(0.8)
    return dp, rd, wr, dds_


def read_q17(rd):
    ups = [s for s in rd["upper"].take(64) if s]
    if not ups:
        raise RuntimeError("没有 rt/upper/state")
    u = ups[-1]
    q = np.array([float(m.q) for m in u.motor_state[:17]])
    hands = [s for s in rd["hands"].take(16) if s]
    hq = None
    if hands:
        try:
            # HandsState_.hands 是 12 个 MotorState_（[0..5] 右，[6..11] 左）
            hq = [float(m.q) for m in hands[-1].hands[:12]]
        except Exception:
            hq = None
    return q, int(u.fsm_id), hq


def preflight(rd):
    """下发前检查：FSM=2、上肢全使能、无报警。"""
    q, fsm, hq = read_q17(rd)
    problems = []
    if fsm != 2:
        problems.append("FSM=%d，需先切到 2(调试态)" % fsm)
    nds = [s for s in rd["nodes"].take(16) if s]
    if nds:
        n = nds[-1]

        def chk(arr, name, only=None):
            if arr is None:
                return
            lst = [arr] if hasattr(arr, "servo_state") else list(arr)
            if only:
                lst = lst[:only]
            en = sum(1 for a in lst if int(getattr(a, "servo_state", 0)) == 3)
            if en != len(lst):
                problems.append("%s 使能 %d/%d" % (name, en, len(lst)))
            for i, a in enumerate(lst):
                if int(getattr(a, "pos_err_code", 0)) != 0:
                    problems.append("%s[%d] pos 报警" % (name, i))
                if int(getattr(a, "error_code", 0)) != 0:
                    problems.append("%s[%d] 错误码" % (name, i))

        chk(getattr(n, "waist", None), "waist")
        chk(getattr(n, "left_arm", None), "left_arm")
        chk(getattr(n, "right_arm", None), "right_arm")
        chk(getattr(n, "head", None), "head")
    return q, fsm, hq, problems


# ---------------------------------------------------------------------------
# 运动下发
# ---------------------------------------------------------------------------
def stream_arm(wr, dds_, q_from, q_to, speed=0.3, hold_s=0.6,
               lock_mask=None):
    """S-curve 关节插值下发 17 维上肢，结束后保持目标角 hold_s 秒。

    ★ 关键修复：原实现推完就停，手臂会在停推间隙下沉。
      如果下一段的目标是根据"实测"算的，就形成正反馈，越沉越低
      （实测曾出现 j3 目标 -36.2° 实际滑到 +27.9°，差 65°）。
      现在：插值结束后额外推 hold_s 秒【锁定 q_to】，确保伺服抓住目标。

    lock_mask: 长度为 17 的布尔数组，True 表示该轴锁定为 q_to（默认全 True）
    """
    q_from = np.asarray(q_from, float)
    q_to = np.asarray(q_to, float)
    d = q_to - q_from
    mx = float(np.max(np.abs(d))) if d.size else 0.0
    vmax = math.radians(MAX_VEL_DEG_S) * max(0.05, min(1.0, speed))
    dur = max(0.5, 1.5 * mx / max(0.02, vmax)) if mx > 1e-9 else 0.0
    steps = max(20, int(dur * HZ)) if dur > 0 else 20
    dt = 1.0 / HZ
    MC, UC = dds_.MotorCmd_, dds_.UpperCmd_
    t0 = time.time()

    def _emit(qc):
        wr["upper"].write(UC(motor_cmd=[
            MC(mode=0, q=float(qc[i]), dq=0.0, tau=0.0, kp=KP_ARM[i], kd=KD_ARM[i])
            for i in range(17)]))

    # 阶段1：插值
    if mx > 1e-9:
        for k in range(1, steps + 1):
            t = k / float(steps)
            s = t * t * (3.0 - 2.0 * t)
            _emit(q_from + d * s)
            time.sleep(dt)

    # 阶段2：锁定目标（防止停推后下沉）
    n_hold = max(1, int(hold_s * HZ))
    for _ in range(n_hold):
        _emit(q_to)
        time.sleep(dt)

    return time.time() - t0


# ===========================================================================
# 手部控制 —— 完全采用 atom_calib_clean/atom_skill/tools/hand_ctl.py 的实现
#
# 为什么换掉自己写的版本（2026-12-03 实测确认）：
#   1. 官方限位/角色语义：手指 19~176.7°，拇指弯曲 -13~53.6°，拇指旋转 90~165°
#      自己写的那版没有任何限位，越界会被伺服 clamp 掉，且不清楚哪个通道是什么
#   2. mode=1（官方 motor_command.h 里 mode 默认 0x01），kp=50 kd=2 tau=0
#      自己写的那版用的 mode=0、kp/kd 与官方不符
#   3. 拇指时序：抓握必须"四指合拢 → 拇指旋转对掌 → 拇指下压"三步
#      自己写的那版 6 个通道一起插值，拇指会和四指抢位
#   4. 接触判定：比较"指令角 vs 实测角"，提前停住说明碰到物体
#      自己写的那版完全没有抓稳判据
#
# 通道映射（本次 wiggle 实测确认）：
#   hands[0..5] = 右手   [6..11] = 左手
#   hands[0]=小指  hands[1]=无名指  hands[2]=中指  hands[3]=食指
#   hands[4]=拇指弯曲（数值减小 = 往掌心弯）  hands[5]=拇指旋转
# ===========================================================================

CALIB_ROOT = "/home/dobotpc2/atom_calib_clean"
_hand_commander = None


def _ensure_hand_env():
    """把 atom_calib_clean 加入 sys.path，setup DDS 环境

    坑：atom_sorting 里也有个 atom_skill 包，会遮蔽 atom_calib_clean 的。
        必须先清掉已导入的 atom_skill*，再把 atom_calib_clean 放到 sys.path 最前。
    """
    import os as _os
    _os.environ["CYCLONEDDS_URI"] = "file://%s/config/cyclonedds.xml" % CALIB_ROOT
    # 清掉可能已导入的 atom_skill（来自 atom_sorting）
    for m in [k for k in list(sys.modules) if k == "atom_skill" or k.startswith("atom_skill.")]:
        del sys.modules[m]
    # atom_calib_clean 必须排在最前
    for p_ in (CALIB_ROOT + "/idl_pkg", CALIB_ROOT):
        while p_ in sys.path:
            sys.path.remove(p_)
        sys.path.insert(0, p_)


def open_hand_control():
    """创建 HandCommander（只写 rt/hands/cmd）。返回 commander 或 None"""
    global _hand_commander
    if _hand_commander is not None:
        return _hand_commander
    try:
        _ensure_hand_env()
        from atom_skill.tools.calibrate_a2 import ReadOnlyAtomDDS
        from atom_skill.tools import hand_ctl as HC

        dds = ReadOnlyAtomDDS()
        # 每一步的指令和实测都落盘，事后能复盘"到底夹到没有"
        log_dir = os.path.expanduser("~/calib_runs/hand_ctl_logs")
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, time.strftime("hand_%Y%m%d_%H%M%S.jsonl"))
        cmder = HC.HandCommander(dds, HC.GAINS["sdk"], log_path, allow_fsm1=False, layout="right-first")
        # 抓握 profile：pinch=拇指先全对掌+侧向叉入（离线 3D 验证的方案，默认）；official=官方时序（对照）。
        # 用环境变量切换，不改代码：ATOM_GRASP_PROFILE=official python scripts/run_min_loop.py ...
        prof_name = os.environ.get("ATOM_GRASP_PROFILE", "pinch")
        if prof_name not in HC.GRASP_PROFILES:
            raise RuntimeError("ATOM_GRASP_PROFILE=%r 不存在（可选 %s）" % (prof_name, tuple(HC.GRASP_PROFILES)))
        # 进入前的手型必须跟 profile 一致（pinch 的拇指预对掌在手臂移动前就摆好）
        HAND_PRE[:] = [float(v) for v in HC.GRASP_PROFILES[prof_name]["preshape"]]
        _hand_commander = {"cmder": cmder, "dds": dds, "HC": HC, "profile": prof_name, "last_grasp": None}
        print("[手] hand_ctl.HandCommander 已就绪 (kp=50 kd=2 tau=0, mode=1)  profile=%s  日志 %s"
              % (prof_name, log_path))
        if prof_name == "pinch":
            # 臂侧前提（离线容差窗口，W 系：X_w 沿手指、Y_w 掌法线向前、均从腕轴量起）：
            #   手掌正对瓶子、沿掌法线方向侧向推进（手指水平、与推进方向垂直），瓶轴停在
            #   X_w 185~235 / Y_w 25~55 mm，腕轴离桌面 65~105 mm（真瓶总高 ~165 mm，上瓶身最粗处在 60~115 mm）；名义 (205, 35, 85)。
            print("[手] pinch 需要侧向叉入：腕轴离桌 65~105 mm（建议 85），瓶轴在掌前方 25~55 mm、沿手指方向 185~235 mm（名义 205/35/85）")
        return _hand_commander
    except Exception as e:
        print("[手] 初始化失败（将退回简易实现）:", e)
        _hand_commander = None
        return None


def hand_measure_deg():
    """读当前 12 通道角度（deg）。索引 [0..5] 右手 [6..11] 左手"""
    hc = _hand_commander
    if hc is None:
        return None
    try:
        q, _ts = hc["HC"].fresh_hands_q_deg(hc["dds"])
        return None if q is None else [float(v) for v in q]
    except Exception as e:
        print("[手] 读状态失败:", e)
        return None


def hand_move6(hand, q6_deg, speed=40.0, hold=0.5, what="hand"):
    """移动单侧手到 q6（deg）。q6 顺序 = [小指, 无名, 中, 食, 拇指弯, 拇指旋转]

    对应 hand_ctl 的通道语义（wiggle 实测确认）。
    另一只手保持实测角度不动。
    """
    hc = _hand_commander
    if hc is None:
        raise RuntimeError("hand_ctl 未初始化")
    HC = hc["HC"]
    q_now, _ts = HC.fresh_hands_q_deg(hc["dds"])
    if q_now is None:
        raise RuntimeError("读不到 rt/hands/state，拒绝运动")
    sel, _other = HC.hand_slices("right-first", hand)
    # 按角色 clamp（官方限位）
    q6 = [HC.clamp_role(i, float(v)) for i, v in enumerate(q6_deg)]
    target = q_now.copy()
    target[sel] = q6
    ok = hc["cmder"].move(target, speed, hold, what)
    return ok


def hand_grasp(hand="right"):
    """抓握序列，按 hand_ctl 的 GRASP_PROFILES（默认 pinch：拇指已预对掌 -> 四指合拢 -> 拇指下压）。

    逻辑在 hand_ctl.HandCommander.grasp_sequence 里：运动中/每步结束比较指令角与实测角，
    实测落后指令超过阈值（四指 8°、拇指 4°）或实测停住不走的通道记为"碰到"
    （旧版 HC.contact_report 判断符号是反的，永远报无接触）。
    返回 True=序列走完。有没有夹到东西看 hc["last_grasp"]["trapped"]。
    """
    hc = _hand_commander
    if hc is None:
        raise RuntimeError("hand_ctl 未初始化")
    HC = hc["HC"]
    res = hc["cmder"].grasp_sequence(hand, hc.get("profile", HC.DEFAULT_GRASP_PROFILE),
                                     speed_deg_s=40.0, hold_s=0.5)
    hc["last_grasp"] = res
    if res["ok"] and not res["trapped"]:
        print("  [手] ⚠ 所有通道都到位、没有通道提前停住：没有检测到夹持，瓶子可能不在手里")
    return bool(res["ok"])


def hand_release(hand="right"):
    """释放两步：拇指先松 → 四指张开（官方时序：释放时拇指领先）。

    走 hand_ctl.release_sequence：张开过程中如果有通道张不开（瓶还钩在手指上、手蹭到篮沿），
    会打印警告并记在 hc["last_release"]["stuck"]。返回 True 只表示两步都发完了，撤退前请看 stuck。
    """
    hc = _hand_commander
    if hc is None:
        raise RuntimeError("hand_ctl 未初始化")
    ok = hc["cmder"].release_sequence(hand, speed_deg_s=40.0, hold_s=0.4)
    hc["last_release"] = hc["cmder"].last_release
    return bool(ok)


# 兼容旧接口的包装（内部转为 hand_ctl 的 deg 语义）
def stream_hand(wr, dds_, right_q6, left_q6, steps=25, dt_s=0.03):
    """【已废弃】保留签名，内部改走 hand_ctl。q6 现在是 deg 而非 rad。"""
    raise RuntimeError("stream_hand 已废弃，请用 hand_move6 / hand_grasp / hand_release")


_HAND_CUR = {"right": [168.9, 172.8, 169.7, 169.1, 53.6, 164.2],
             "left": [168.9, 172.8, 169.7, 169.1, 53.6, 164.2]}

# 手势预设（deg，顺序 = [小指, 无名, 中, 食, 拇指弯, 拇指旋转]）
HAND_OPEN = [176.7, 176.7, 176.7, 176.7, 53.6, 165.0]      # 官方 open
HAND_PRE = [140.0, 140.0, 140.0, 140.0, 53.6, 165.0]       # 官方 preshape（微屈）
# 注意：open_hand_control() 成功后会把 HAND_PRE 原地替换成所选 profile 的 preshape
#       （pinch profile = 四指 140 + 拇指旋转 110，手臂移动前拇指就先转进来）。


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--go", action="store_true", help="真正执行（还需 --i-have-authorization）")
    ap.add_argument("--i-have-authorization", action="store_true")
    ap.add_argument("--speed", type=float, default=0.30)
    ap.add_argument("--image", default=None, help="用固定帧（rgb）")
    ap.add_argument("--depth", default=None)
    args = ap.parse_args()

    will_move = (ALLOW_MOTION and args.go and args.i_have_authorization)
    print("=" * 72)
    print("最小抓放闭环  模式:", ">>> 会动作 <<<" if will_move else "只读（不动）")
    if not will_move:
        if not ALLOW_MOTION:
            print("  原因: 源码 ALLOW_MOTION=False（硬锁）")
        elif not args.go:
            print("  原因: 未加 --go")
        else:
            print("  原因: 未加 --i-have-authorization")
    print("=" * 72)

    cfg = yaml.safe_load(open(CFG, encoding="utf-8"))
    calib = CameraExtrinsics(yaml.safe_load(open(CAL, encoding="utf-8")))
    kin = AtomKinematics.from_config(cfg)

    dp, rd, wr, dds_ = connect_io(with_writers=will_move)

    # ---- 1. 采图 + 位姿（原子化） ----
    if args.image:
        import cv2
        from atom_skill.perception import CameraIntrinsics
        img = cv2.imread(args.image)
        d = np.load(args.depth).astype(np.float32)
        H, W = img.shape[:2]
        s = W / 1280.0
        intr = CameraIntrinsics(fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s,
                                cx=PL.K_D455["cx"] * s, cy=PL.K_D455["cy"] * s,
                                width=W, height=H)
        pf = args.image.replace("_rgb.png", "_pose.json")
        st = json.load(open(pf)) if os.path.exists(pf) else PL.read_live_pose()
        print("[采图] 固定帧", args.image)
    else:
        img, d, intr, st, meta = PL.grab_frame_with_pose()
        print("[采图] 实时  漂移 %.3f°  时窗 %.2fs  %s"
              % (meta["drift_deg"], meta["ts_span_s"], "稳定" if meta["stable"] else "不稳定!"))

    waist, head = st["waist_deg"], st["head_deg"]
    print("[位姿] waist=%.2f° head=[%.2f, %.2f]°" % (waist, head[0], head[1]))

    # ---- 2. 检测 + 建防撞体积 ----
    objs, plane = PL.detect_and_locate(img, d, intr, calib, waist, head)
    tz, tz_src = PL.robust_table_z(calib, waist, head, d, intr, plane=plane, cvol=None)
    print("[检测] %d 个目标  桌面 z=%s" % (len(objs), "?" if tz is None else "%.1f" % tz))

    cands = {}
    for o in objs:
        if "basket" in o["cls"]:
            cands[o["cls"]] = sample_basket_candidates(o["bbox"], d, intr, calib, waist, head, tz)
    cvol = None
    try:
        T_bc = calib.get_T_base_cam(waist, head[0], head[1])
        cvol = CollisionVolume(cell_mm=10.0).build(d, intr, T_bc)
        # 高程体建成后用它的桌面定义（原点投影）覆盖初算值：更稳
        tz, tz_src = PL.robust_table_z(calib, waist, head, d, intr, plane=plane, cvol=cvol)
        print("[桌面] z=%.1f mm  [%s]" % (tz, tz_src))
    except Exception as e:
        print("[防撞] 构建失败（仅用平面校验，余量偏保守）:", e)

    # ---- 3. 规划：只取第一个可达任务 ----
    tp = TaskPlanner(kin, cfg, cvol=cvol, table_z_mm=tz)
    plan = tp.build(objs, cands, st)
    task = next((t for t in plan["tasks"] if t["ok"]), None)

    if task is None:
        print("\n[结果] 没有可执行任务：")
        for t in plan["tasks"]:
            print("  %-14s %s" % (t["cls"], t.get("reason") or "不可行"))
        return 1

    print("\n[任务] #%d %s -> %s  臂=%s  策略=%s"
          % (task["idx"], task["cls"], task["dest"], task["arm"], task.get("strategy")))
    print("       抓取 %s mm  投放 %s mm" % (task["pick_xyz"], task["drop_xyz"]))
    print("       掌心 rpy %s" % (task["pick"].get("grasp_rpy_deg"),))
    if task.get("ready_transition", {}).get("total_split_segments"):
        rt = task["ready_transition"]
        print("       预备位过渡 %d 段（起点 TCP z=%.0f）"
              % (rt["total_split_segments"], rt["start_tcp_z_mm"]))

    # ---- 4. 安全门 ----
    q17, fsm, hq, problems = preflight(rd)
    print("\n[预检] FSM=%d  当前右臂=%s"
          % (fsm, np.round(np.degrees(q17[8:15]), 1).tolist()))
    if hq is not None and len(hq) == 12:
        _HAND_CUR["right"] = [float(v) for v in hq[0:6]]
        _HAND_CUR["left"] = [float(v) for v in hq[6:12]]
        print("[预检] 右手实测 %s" % [round(v, 2) for v in _HAND_CUR["right"]])

    # 手部控制器（hand_ctl 官方实现）
    hm = open_hand_control()
    if hm is None:
        print("[预检] 未通过：hand_ctl 初始化失败")
        if will_move:
            return 2
    else:
        hq2 = hand_measure_deg()
        if hq2:
            print("[预检] hand_ctl 读到右手 %s"
                  % [round(v, 1) for v in hq2[0:6]])
    if problems:
        print("[预检] 未通过：")
        for p in problems:
            print("   -", p)
        if will_move:
            print("\n拒绝执行。")
            return 2
    else:
        print("[预检] 通过")

    # ---- 5. 执行 ----
    arm_key = "left_arm_deg" if task["arm"] == "left_arm" else "right_arm_deg"
    off = 1 if task["arm"] == "left_arm" else 8

    if not will_move:
        print("\n[计划] 将要执行的动作序列：")
        for i, a in enumerate(task["sequence"], 1):
            if a["type"] == "hand":
                # task_planner 17:25 起写的是 q6_deg；更早的版本写 q6_rad（这里只打印，两种都认）
                q6 = a.get("q6_deg", a.get("q6_rad", []))
                print("  %2d. [手] %-9s %s (%.2fs)"
                      % (i, a["action"], [round(v, 2) for v in q6], a["duration_s"]))
            else:
                print("  %2d. [臂] %-13s %s" % (i, a["stage"], a["pose"]))
        print("\n[只读] 未创建 DataWriter，未下发任何指令。")
        return 0

    # ===== 真正执行 =====
    print("\n[执行] 开始")
    q17 = np.array(q17, float)

    def go_arm(q7_deg, tag):
        """执行一段臂运动。

        起点【必须用当前实测】，不能用上一段的目标值。
        原因：如果上一段没完全到位（或中途下沉），用旧目标当起点会掩盖偏差，
              并且后续插值的物理起点是错的，容易放大误差甚至撞限位。
        """
        nonlocal q17
        q_now, fsm_now, _h = read_q17(rd)
        if q_now is None:
            raise RuntimeError("go_arm: 读不到当前状态")
        q_new = q_now.copy()
        q_new[off:off + 7] = np.radians(q7_deg)
        # 非本臂轴锁定为当前实测（不要被别的轴带跑）
        dur = stream_arm(wr, dds_, q_now, q_new, speed=args.speed)
        q17 = q_new
        # 事后复核
        q_chk, _f, _hh = read_q17(rd)
        if q_chk is not None:
            err = float(np.max(np.abs(q_chk[off:off + 7] - np.radians(q7_deg)))) * 180 / math.pi
            print("  [臂] %-13s 完成 %.2fs  到位误差 %.2f°" % (tag, dur, err))
        else:
            print("  [臂] %-13s 完成 %.2fs" % (tag, dur))

    is_right = (task["arm"] == "right_arm")
    hand_side = "right" if is_right else "left"

    def go_hand(q6_deg, tag):
        """手到指定 6 通道角度（deg，[小指,无名,中,食,拇指弯,拇指旋]）"""
        ok = hand_move6(hand_side, q6_deg, speed=40.0, hold=0.5, what=tag)
        qm = hand_measure_deg()
        if qm:
            cur = qm[0:6] if is_right else qm[6:12]
            print("  [手] %-13s %s  实测 %s"
                  % (tag, "完成" if ok else "失败", [round(v, 1) for v in cur]))
        else:
            print("  [手] %-13s %s" % (tag, "完成" if ok else "失败"))
        return ok

    # 手先张开、预备
    go_hand(HAND_OPEN, "open")
    go_hand(HAND_PRE, "pregrasp")

    # 抓取三段
    for st_name in ("pre_approach", "grasp"):
        s = task["pick"]["stages"].get(st_name)
        if s and s.get("ok") and s.get("q_deg"):
            go_arm(s["q_deg"], st_name)

    time.sleep(0.3)
    # 抓握序列（hand_ctl GRASP_PROFILES：默认 pinch = 四指合拢 → 拇指下压；official = 四指 → 拇指旋转 → 下压）
    print("  [手] grasp ★ 序列（profile=%s）" % (_hand_commander or {}).get("profile", "?"))
    ok_g = hand_grasp(hand_side)
    print("  [手] grasp %s" % ("完成" if ok_g else "失败"))
    time.sleep(0.25)

    s = task["pick"]["stages"].get("lift")
    if s and s.get("ok") and s.get("q_deg"):
        go_arm(s["q_deg"], "lift")

    # 投放四段
    for st_name in ("transit_high", "hover_basket", "drop"):
        s = task["place"]["stages"].get(st_name)
        if s and s.get("ok") and s.get("q_deg"):
            go_arm(s["q_deg"], st_name)

    time.sleep(0.3)
    # 释放两步（拇指先松 → 四指张开）
    print("  [手] release ★ 两步序列")
    ok_r = hand_release(hand_side)
    print("  [手] release %s" % ("完成" if ok_r else "失败"))
    time.sleep(0.25)

    s = task["place"]["stages"].get("retreat")
    if s and s.get("ok") and s.get("q_deg"):
        go_arm(s["q_deg"], "retreat")

    print("\n[完成] 一手抓放闭环结束")
    return 0


if __name__ == "__main__":
    sys.exit(main())
