# -*- coding: utf-8 -*-
"""ATOM-W 分拣任务策略层

规则（赛题）
    橙色瓶 -> 红篮
    绿色瓶 -> 蓝篮
    其它目标（可乐瓶 / 篮子）一律忽略

核心设计
    1. 篮子中心往往超出工作空间（实测 x≈662 > 620），
       但篮子**近边** x≈516~534 在可达范围内。
       所以投放点取「篮子近边向内 40mm」，而不是几何中心。
    2. 投放点选定后，若两侧手臂都够得到，就用抓取侧手臂完成全程，
       避免跨身换手（换手需要额外的过手动作，风险高）。
    3. 每步都过：工作空间盒 -> 桌面防撞 -> 高程防撞体积 -> 关节跳变。

全程只读：不使能、不下发指令。只产出可执行计划。
"""
from __future__ import annotations
import math
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, "/home/dobotpc2/atom_sorting")
sys.path.insert(0, "/home/dobotpc2/atom_sorting/atom_skill")
from ik_multiseed import solve_best, default_seeds
import self_collision_check as SCC

# ---------------------------------------------------------------- 任务规则
SORTING_RULES: Dict[str, str] = {
    "orange_bottle": "red_basket",
    "green_bottle": "blue_basket",
}

ARM_BY_SIDE = {"left_arm": "left_arm", "right_arm": "right_arm"}

# 放置参数
HOVER_ABOVE_BASKET_MM = 220.0   # 悬停高度（桌面上方）
DROP_ABOVE_BASKET_MM = 150.0    # 释放高度（桌面上方）—— 实测篮沿最高约100mm，留50mm余量
TRANSIT_ABOVE_TABLE_MM = 300.0  # 空中转场高度（桌面之上），转腰扫掠用
BASKET_EXCLUDE_R_MM = 220.0     # 投放时把篮子自身从防撞体积排除的半径
WAIST_SWEEP_STEP_DEG = 5.0      # 转腰扫掠的检查步长
WAIST_LIMIT_DEG = 45.0          # 转腰软限位
DROP_X_CLEAR_MM = 55.0          # 投放点距 x 上限余量（实测可达极限约 570，620-55=565）
DROP_POS_TOL_MM = 5.0           # 投放点位置容差（投放只约束位置，不约束姿态）
# 手部竖直包络：TCP(掌心) 到手指最低点的距离。
# Linker Hand O6 垂直方向实际宽度 76.5mm（官方网格），掌心在中间 -> 38.25mm。
# 三个独立来源交叉验证都在 36~38：
#   O6 官方网格 76.5/2 = 38.25
#   gz=18.9 且箱体顶 -31.3、护栏净空 12.1 -> 38.1
#   真机压桌事件 TCP=4.3、箱顶 -31.3 -> 35.6
# 旧值 20（"掌厚 40 的一半"）是错的：掌心朝左时手指上下张开 95mm，不是掌厚 40。
HAND_DROP_MM = 38.0
PALM_HALF_MM = HAND_DROP_MM     # 兼容旧名，语义已纠正为"到最低点"
# 侧向进入参数（2026-12-03 修正抓取策略）
FINGER_LEN_MM = 70.0        # TCP(掌心) 到指尖
TCP_BACK_MM = 25.0          # 抓取时 TCP 停在瓶轴后方多少（虎口中心对准瓶轴）
                            # 指尖 x = 瓶轴 - TCP_BACK + FINGER_LEN
                            #   35 → 指尖正好落在远侧切点，余量 0（半径误差就切进去）
                            #   25 → 越过远边缘 10mm，横移最小距离 45mm，余量 10mm
# 抓取高度：相对桌面箱体顶的抬升量。
#   空间核查结论：桌面 75mm 处 → 掌心距箱顶 75.1mm，手↔桌净空 36.8mm（O6 手代理实算）
#   50mm 处净空只有 12.1mm，太贴；旧公式 gz=bz+20 会到瓶顶以上，握空。
GRASP_ABOVE_TABLE_MM = 75.0
GRASP_Z_OFFSET_MM = 0.0         # 已并入上面的绝对抬升，保留占位以免旧调用报错
SIDE_OFFSET_MM = 100.0      # 预接近点距瓶轴的 y 偏移，保证手指完全在瓶外
SIDE_LIFT_MM = 30.0         # 预接近点比抓取点高多少
OPEN_WIDTH_MM = 95.0        # 全开指间距（O6 实测约 95mm，> 瓶径 65mm）
# 自碰撞阈值（球链近似；参数由"已知安全姿态"标定得出）
SELF_COLLIDE_MIN_MM = 20.0     # 小于此值拒绝
SELF_COLLIDE_WARN_MM = 40.0    # 小于此值警告

# ---------------------------------------------------------------- 手部动作
# 指序（PC1 统一映射）：[小指, 无名指, 中指, 食指, 拇指弯, 拇指翻]，单位 rad
# 取值来自 robot_config.yaml 的 end_effector.oy_rohand（适配 Ø65mm 饮料瓶）
# 手部手势统一改为 hand_ctl 的 deg 语义
# 顺序 = [小指, 无名指, 中指, 食指, 拇指弯曲, 拇指旋转]
HAND_OPEN_DEG = [176.7, 176.7, 176.7, 176.7, 53.6, 165.0]      # 官方 open 全开
HAND_PREGRASP_DEG = [140.0, 140.0, 140.0, 140.0, 53.6, 165.0]  # 官方 preshape 微屈
HAND_GRASP_DEG = [102.0, 102.0, 102.0, 102.0, 38.0, 90.0]      # 官方 GRASP 三步终值
HAND_SMOOTH_STEPS = 25          # 平滑插值步数
HAND_STEP_DT_S = 0.03           # 每步间隔
HAND_THUMB_DELAY_STEPS = 8      # 拇指延后步数（先四指合拢，再压拇指）
HAND_SETTLE_S = 0.25            # 手指到位后的稳定等待

# 抓取宽度合理性：瓶子直径 65mm，抓取时两指间距需落在 [55, 80] mm
BOTTLE_DIAMETER_MM = 65.0
GRASP_WIDTH_MIN_MM = 55.0
GRASP_WIDTH_MAX_MM = 80.0


def grasp_rpy_deg(arm):
    """抓取姿态：掌心水平朝向瓶身（侧抓）。

    ★ 重要：掌心法向是 tool 坐标系的 **Y 轴**，不是 Z 轴。
      这一点是 2026-12-03 在实机上实测确认的：
        右臂自然垂姿（q=[29.6,-12.1,21.5,-19.1,-84,27.3,-10.8]）
        的 tool Y = [-0.06, 0.00, -1.00] → 掌心朝下，与实际观察一致。

    各 rpy 对应的物理朝向（右臂，tool Y = 掌心法向）：
        rpy = ( 0,   0,   0)   → Y=[0, 1, 0]   掌心朝左(+Y)  ★ 抓取用
        rpy = (-90,  0,   0)   → Y=[0, 0,-1]   掌心朝下      （垂手/顶抓）
        rpy = (90,   0,   0)   → Y=[0, 0, 1]   掌心朝上
        rpy = ( 0,   0, 180)   → Y=[0,-1, 0]   掌心朝右(-Y)

    侧抓竖直圆柱瓶（如 Ø65 饮料瓶）应让掌心水平指向瓶轴：
        右臂：掌心朝 +Y（向左，指向中线）  <=>  rpy = (0, 0, 0)
        左臂：掌心朝 -Y（向右，指向中线）  <=>  rpy = (0, 0, 180)
    这样手指伸出方向保持水平（tool X 指向瓶轴），
    掌心法向水平正对瓶身，手指在水平面内张开/闭合，围住圆柱。
    """
    return (0.0, 0.0, 0.0) if "right" in arm else (0.0, 0.0, 180.0)


def place_rpy_deg(arm):
    """投放姿态：与抓取同向，避免拿着瓶子在篮上方翻腕。"""
    return grasp_rpy_deg(arm)


def plan_hand_actions(kind):
    """生成手部动作序列（关节值 + 时长），供执行器与仿真共用。

    kind: "pick"  |  "place"
    返回 list of dict: [{action, q6_rad, duration_s, note}, ...]

    pick : open -> pregrasp -> (手臂到位) -> grasp -> settle
    place: (手臂到位) -> release -> open -> settle
    """
    if kind == "pick":
        return [
            {"action": "open", "q6_deg": list(HAND_OPEN_DEG),
             "duration_s": round(HAND_SMOOTH_STEPS * HAND_STEP_DT_S, 2),
             "note": "张开五指，准备接近"},
            {"action": "pregrasp", "q6_deg": list(HAND_PREGRASP_DEG),
             "duration_s": round(HAND_SMOOTH_STEPS * HAND_STEP_DT_S, 2),
             "note": "四指张开+拇指预对指，形成开口"},
            {"action": "grasp", "q6_deg": list(HAND_GRASP_DEG),
             "duration_s": round((HAND_SMOOTH_STEPS + HAND_THUMB_DELAY_STEPS) * HAND_STEP_DT_S, 2),
             "note": "四指先合拢包络瓶身，拇指延后 %d 步压紧" % HAND_THUMB_DELAY_STEPS},
            {"action": "settle", "q6_deg": list(HAND_GRASP_DEG),
             "duration_s": HAND_SETTLE_S,
             "note": "力矩稳定，确认夹持"},
        ]
    if kind == "place":
        return [
            {"action": "release", "q6_deg": list(HAND_PREGRASP_DEG),
             "duration_s": round(HAND_SMOOTH_STEPS * HAND_STEP_DT_S, 2),
             "note": "拇指先松、四指缓开，瓶子垂直落下"},
            {"action": "open", "q6_deg": list(HAND_OPEN_DEG),
             "duration_s": round(HAND_SMOOTH_STEPS * HAND_STEP_DT_S, 2),
             "note": "完全张开，避免撤离时带倒瓶子"},
            {"action": "settle", "q6_deg": list(HAND_OPEN_DEG),
             "duration_s": HAND_SETTLE_S,
             "note": "确认已脱手"},
        ]
    raise ValueError("kind must be 'pick' or 'place', got %r" % kind)


def check_grasp_width(bottle_diameter_mm=BOTTLE_DIAMETER_MM):
    """量纲校验：hand_ctl 的 grasp 预设相对瓶径是否合理（deg 语义）

    O6 四指：176.7° 全开（开口约 95mm）、19° 完全闭合（约 10mm）。
      角度→开口的换算：每度约 (95-10)/(176.7-19) ≈ 0.54 mm/deg
    抓 Ø65 瓶时，从 preshape(140°) 合到 grasp(102°) 行程 38°，
      对应收拢约 20mm —— 明显小于瓶径 65mm，
      说明手指会先碰到瓶壁然后停住（欠驱动自适应包络），这是对的。
    """
    mm_per_deg = (95.0 - 10.0) / (176.7 - 19.0)
    travel_deg = HAND_PREGRASP_DEG[0] - HAND_GRASP_DEG[0]
    travel_mm = travel_deg * mm_per_deg
    # 期望：收拢行程 < 瓶径（触壁即停，靠欠驱动包络）
    ratio = travel_mm / float(bottle_diameter_mm)
    ok = 0.15 <= ratio <= 1.0
    return {"ok": ok,
            "travel_deg": round(travel_deg, 1),
            "travel_mm": round(travel_mm, 1),
            "bottle_diameter_mm": bottle_diameter_mm,
            "ratio": round(ratio, 2),
            "note": "" if ok else
                    "收拢行程 %.0fmm 相对瓶径 %.0fmm 比例 %.2f，需实机试夹验证"
                    % (travel_mm, bottle_diameter_mm, ratio)}


def blend_sequence(pick_plan, place_plan):
    """把手臂航点与手部动作交织成一条带时间戳的动作序列。

    真机顺序（时序很关键）：
      open -> pregrasp            [手臂出发前就把手准备好]
      pre_approach                [靠近]
      grasp                       [手臂就位]
      -> grasp 合指 -> settle     [★ 夹住]
      lift                        [提起，验证夹持成功]
      transit_high -> hover_basket
      drop                        [降到释放高度]
      -> release -> open -> settle[★ 松手]
      retreat                     [撤离]
    """
    seq = []

    def add_arm(stage, pose, note=""):
        seq.append({"type": "arm", "stage": stage, "pose": pose, "note": note})

    def add_hand(action, q6, dur, note=""):
        seq.append({"type": "hand", "action": action, "q6_deg": q6,
                    "duration_s": dur, "note": note})

    hands_pick = {h["action"]: h for h in plan_hand_actions("pick")}
    hands_place = {h["action"]: h for h in plan_hand_actions("place")}
    for h in ("open", "pregrasp"):
        add_hand(h, hands_pick[h]["q6_deg"], hands_pick[h]["duration_s"], hands_pick[h]["note"])

    # 手臂航点：侧向进入是 pre_approach → approach_side → grasp，位置不变只横移
    for st in ("pre_approach", "approach_side", "grasp"):
        s = pick_plan["stages"].get(st)
        if s and s.get("ok"):
            add_arm(st, s["pose"], "横移进入，让瓶身滑进虎口" if st == "approach_side" else "")

    for h in ("grasp", "settle"):
        add_hand(h, hands_pick[h]["q6_deg"], hands_pick[h]["duration_s"], hands_pick[h]["note"])

    s = pick_plan["stages"].get("lift")
    if s and s.get("ok"):
        add_arm("lift", s["pose"], "提起；若提不起说明没夹住")

    for st in ("transit_high", "hover_basket", "drop"):
        s = place_plan["stages"].get(st)
        if s and s.get("ok"):
            add_arm(st, s["pose"])

    for h in ("release", "open", "settle"):
        add_hand(h, hands_place[h]["q6_deg"], hands_place[h]["duration_s"], hands_place[h]["note"])

    s = place_plan["stages"].get("retreat")
    if s and s.get("ok"):
        add_arm("retreat", s["pose"], "撤离，回到可观测位")

    return seq


@dataclass
class TaskItem:
    """一个"抓-放"任务"""
    idx: int
    cls_name: str
    dest_basket: str
    arm: str
    pick_xyz: List[float]
    drop_xyz: List[float]
    pick_plan: Dict = field(default_factory=dict)
    place_plan: Dict = field(default_factory=dict)
    strategy: str = ""
    place_waist_deg: float = 0.0
    drop_info: Dict = field(default_factory=dict)
    hand_pick: List[Dict] = field(default_factory=list)
    hand_place: List[Dict] = field(default_factory=list)
    sequence: List[Dict] = field(default_factory=list)
    ready_transition: Dict = field(default_factory=dict)
    ok: bool = False
    reason: str = ""

    def to_dict(self):
        return {
            "idx": self.idx, "cls": self.cls_name, "dest": self.dest_basket,
            "arm": self.arm, "strategy": self.strategy,
            "pick_xyz": self.pick_xyz, "drop_xyz": self.drop_xyz,
            "place_waist_deg": self.place_waist_deg,
            "drop_info": self.drop_info,
            "hand_pick": self.hand_pick, "hand_place": self.hand_place,
            "sequence": self.sequence, "ready_transition": self.ready_transition,
            "pick": self.pick_plan, "place": self.place_plan,
            "ok": self.ok, "reason": self.reason,
        }


# ---------------------------------------------------------------- 工具
def sample_basket_candidates(bbox, depth, intr, calib, waist, head,
                             table_z_mm, inset_frac=0.15, grid=7,
                             table_tol_mm=80.0):
    """在篮子 2D 框内采样网格，反投影到基座系，只保留落在桌面上的点。

    为什么不用框角：
        篮子框远端角的像素往往越过桌子打到地面/背景，z 会比桌面低 100~200mm，
        直接拿角点算会得到穿到地下的投放点。
        所以改为在框内密采样，用"是否贴近桌面高度"筛掉这些假点。
    """
    x1, y1, x2, y2 = bbox
    w = x2 - x1
    h = y2 - y1
    # 内缩，避开篮子边沿
    x1i, x2i = int(x1 + w * inset_frac), int(x2 - w * inset_frac)
    y1i, y2i = int(y1 + h * inset_frac), int(y2 - h * inset_frac)
    H, W = depth.shape
    pts = []
    for v in np.linspace(y1i, y2i, grid):
        for u in np.linspace(x1i, x2i, grid):
            uu = int(np.clip(u, 0, W - 1)); vv = int(np.clip(v, 0, H - 1))
            z = float(depth[vv, uu])
            if z <= 0.2 or z > 1.8:
                zs = depth[max(0, vv-2):vv+3, max(0, uu-2):uu+3]
                zs = zs[(zs > 0.2) & (zs < 1.8)]
                if len(zs) == 0:
                    continue
                z = float(np.median(zs))
            p_cam = np.array([(uu - intr.cx) * z / intr.fx,
                              (vv - intr.cy) * z / intr.fy, z])
            p_base = calib.cam_point_to_base_mm(
                p_cam, waist_q_deg=waist, head_yaw_deg=head[0], head_pitch_deg=head[1])
            if table_z_mm is not None and abs(p_base[2] - table_z_mm) > table_tol_mm:
                continue      # 打到地面/远处墙，不是篮子内部
            pts.append(p_base)
    return np.array(pts) if pts else np.zeros((0, 3))


def choose_drop_point(candidates, arm, ws_lim, table_z_mm,
                      x_max_margin=5.0, z_lift=0.0):
    """从候选点中选一个该手臂够得到、且尽量靠篮子内部的投放点。"""
    if len(candidates) == 0:
        return None, "篮内无有效落点（深度/桌面筛选后为空）"
    lim = ws_lim[arm]
    ok = []
    for p in candidates:
        if not (lim["x"][0] <= p[0] <= lim["x"][1]): continue
        if not (lim["y"][0] <= p[1] <= lim["y"][1]): continue
        if p[0] > lim["x"][1] - x_max_margin: continue
        ok.append(p)
    if not ok:
        return None, ("篮内没有 %s 够得到的落点：候选 x[%.0f,%.0f] y[%.0f,%.0f]，该臂 x%s y%s"
                      % (arm, candidates[:,0].min(), candidates[:,0].max(),
                         candidates[:,1].min(), candidates[:,1].max(),
                         lim["x"], lim["y"]))
    ok = np.array(ok)
    centroid = ok.mean(axis=0)
    d = np.linalg.norm(ok[:, :2] - centroid[:2], axis=1)
    best = ok[int(np.argmin(d))].copy()
    if table_z_mm is not None:
        best[2] = float(table_z_mm) + z_lift
    return best, "ok"


def pick_drop_point(kin, arm, cands, ws_lim, table_z_mm, q_seed_deg,
                    current_waist_deg, x_clear=DROP_X_CLEAR_MM,
                    z_above_table=DROP_ABOVE_BASKET_MM, pos_tol=DROP_POS_TOL_MM,
                    waist_limit=WAIST_LIMIT_DEG, waist_step=WAIST_SWEEP_STEP_DEG):
    """选投放点：**优先篮子几何中心**，其次才考虑可达性。

    背景：YOLO 的框边可能已经越出篮子实体，用框边算出的"近边"不可靠，
          所以要尽量往篮内中心投，而不是贴着边放。

    做法：
      1. 以篮内候选点的质心作为"理想中心"；
      2. 把中心 x 夹到工作空间 x 上限之内（夹紧而不是丢弃，保住 y 不偏）；
      3. 按"离理想中心距离"从近到远试，第一个能解出来的就用；
      4. 都不行再扫腰角。

    投放只需要把手掌放到篮子上方松手，不需要精确姿态，
    所以用 position_only 求解（实测可达性提升极大）。

    返回 (drop_xyz, waist_deg, ik, info)
    """
    if len(cands) == 0:
        return None, None, None, {"reason": "篮内无候选落点"}
    lim = ws_lim[arm]
    x_lo = lim["x"][0] + 20.0
    x_hi = lim["x"][1] - x_clear
    if table_z_mm is None:
        return None, None, None, {"reason": "无桌面高度"}

    center = cands.mean(axis=0)
    z_rel = float(table_z_mm) + z_above_table

    # 生成候选：理想中心 + 由近到远的篮内点，x 夹进可达范围
    trials = []
    seen = set()
    cand_sorted = [center] + [cands[i] for i in np.argsort(
        np.linalg.norm(cands[:, :2] - center[:2], axis=1))]
    for p in cand_sorted:
        x = float(np.clip(p[0], x_lo, x_hi))
        y = float(p[1])
        if not (lim["y"][0] + 15 <= y <= lim["y"][1] - 15):
            continue
        key = (round(x, 1), round(y, 1))
        if key in seen:
            continue
        seen.add(key)
        trials.append((x, y))
        if len(trials) >= 25:
            break
    # 额外把 x 依次往回收（更靠近机器人），提高远端可解性
    shrink_trials = []
    for (x, y) in trials:
        for back in (0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 80.0):
            xx = max(x_lo, x - back)
            if xx != x and (round(xx,1), round(y,1)) not in seen:
                seen.add((round(xx,1), round(y,1)))
                shrink_trials.append((xx, y))
    trials = trials + shrink_trials

    if not trials:
        return None, None, None, {"reason": "篮内候选点全部超出 %s 的 y 范围%s"
                                  % (arm, lim["y"])}

    # --- 第一轮：当前腰角 ---
    for (x, y) in trials:
        pose = [x, y, z_rel, 0.0, 0.0, 0.0]
        ik, _i = solve_best(kin, arm, pose, default_seeds(arm, q_seed_deg),
                            current_waist_deg, position_only=True)
        if ik is not None and ik.pos_err_mm <= pos_tol:
            d_center = float(np.linalg.norm(np.array([x, y]) - center[:2]))
            return np.array([x, y, table_z_mm]), current_waist_deg, ik, {
                "strategy": "居中直投" if d_center < 40 else "偏向可达侧",
                "offset_from_center_mm": round(d_center, 1),
                "center_xyz": [round(float(v), 1) for v in center],
                "waist_delta_deg": 0.0,
            }

    # --- 第二轮：扫腰角，仍按"离中心近"优先，同等时取腰转动量小 ---
    best = None
    steps = int(round(waist_limit / waist_step))
    for (x, y) in trials[:12]:
        d_center = float(np.linalg.norm(np.array([x, y]) - center[:2]))
        for k in range(-steps, steps + 1):
            w = k * waist_step
            ik, _i = solve_best(kin, arm, [x, y, z_rel, 0, 0, 0],
                                default_seeds(arm, q_seed_deg), w, position_only=True)
            if ik is not None and ik.pos_err_mm <= pos_tol:
                # 综合代价：优先靠中心，其次少转腰
                cost = d_center + 0.6 * abs(w - current_waist_deg)
                if best is None or cost < best[0]:
                    best = (cost, x, y, w, ik, d_center)
        if best is not None and best[5] < 30:
            break
    if best is None:
        return None, None, None, {"reason": "当前腰角及 ±%.0f° 扫描均无法到达篮内任何点"
                                            % waist_limit}
    _, x, y, w, ik, d_center = best
    return np.array([x, y, table_z_mm]), w, ik, {
        "strategy": "转腰投(腰%+.0f°)" % w,
        "offset_from_center_mm": round(d_center, 1),
        "center_xyz": [round(float(v), 1) for v in center],
        "waist_delta_deg": round(w - current_waist_deg, 1),
    }


# ---------------------------------------------------------------- 规划器
class TaskPlanner:
    def __init__(self, kin, cfg, cvol=None, table_z_mm=None, table_box=None):
        self.kin = kin
        self.cfg = cfg
        self.cvol = cvol
        self.tz = table_z_mm
        # 桌面实心箱体 (x0, x1, y0, y1, z_top, z_bottom)，由 guardrail.table_box_from_depth
        # 从同帧深度生成。z_top 才是可信的桌面高度基准。
        self.table_box = None if table_box is None else tuple(float(v) for v in table_box)
        saf = cfg["robot"]["safety"]
        self.margin = float(saf.get("table_z_margin_mm", 25.0))
        self.ws = saf["workspace_limits_mm"]
        self.max_joint_delta = 90.0

    def table_z_at(self, x_mm, y_mm):
        """桌面在 (x,y) 处的高度（基座系 mm）。

        基准选择顺序（2026-12-03 空间核查结论）：
          1. 有 table_box → 用 z_top。这是同帧深度内点的 z 中位数 +3mm，
             实测与 80cm 实际桌面一致，瓶处偏高 3.7mm（偏保守，安全）。
          2. 否则有 cvol 平面 → 按平面方程求。但注意 cvol.table_z_base_mm
             比箱体顶低 24.9mm，不能直接拿来当桌面高度。
          3. 都没有 → 退回 self.tz。

        历史教训：
          - 用 cvol 原点投影(-56.2) 而非箱体顶(-31.3)，抓取高度系统性低 24.9mm
          - 实测桌面"倾斜 2~2.7°"是外参俯仰残差(2.791°)的镜像，不是桌子真的斜，
            按平面外推会引入 12~18mm 假抬升
        """
        if self.table_box is not None:
            return float(self.table_box[4])
        cv = self.cvol
        if cv is not None and getattr(cv, "plane_normal", None) is not None \
                and abs(float(cv.plane_normal[2])) > 1e-6:
            n = np.asarray(cv.plane_normal, dtype=float)
            d = float(cv.plane_height_mm)
            return float((-d - n[0] * float(x_mm) - n[1] * float(y_mm)) / n[2])
        return None if self.tz is None else float(self.tz)

    # ---------------- 基础校验 ----------------
    def _check_point(self, arm, pose, exclude_xy=None, tcp_radius_mm=45.0):
        """工作空间 + 防撞体积双重校验。

        两项关键约定：
        1. 桌面防撞必须扣除掌厚。TCP 是掌心附近的一点，掌下沿固定比它低
           PALM_HALF_MM（Linker O6 掌厚 40mm 的一半）。只校验 TCP 会低估
           最低点，抓矮物体时余量被吃掉一半。
        2. 防撞体积只把「高于当前 TCP 高度」的障碍当作阻挡。
           因为高程图记录的是每格最高点，瓶子本身也会占格子；
           若 TCP 已高于瓶子，从它上方掠过是安全的。
        """
        if self.tz is not None:
            # 用该点正下方的桌面高度，不是基座原点的高度。
            # 平面倾斜 2.71° 时，原点与 x=450 处差 18mm，直接用原点会误判净空。
            tz_here = self.table_z_at(pose[0], pose[1])
            if tz_here is None:
                tz_here = float(self.tz)
            # 掌下沿看齐：把余量加上掌厚半高，等价于校验 "TCP_z - PALM_HALF >= 桌面 + margin"
            ok, msg = self.kin.check_workspace(arm, pose, table_z_mm=tz_here,
                                               table_z_margin_mm=self.margin + PALM_HALF_MM)
            if not ok:
                return False, msg + " | 余量已含掌厚 %.0f mm" % PALM_HALF_MM
        else:
            # fail-closed：无桌面基准时不能"跳过桌面检查就放行"，
            # 否则感知一退化护栏就静默消失。宁可拒绝。
            return False, "无桌面高度基准(tz=None)，拒绝规划；请检查深度图/桌面拟合"
        if self.cvol is not None:
            h_above_table = (float(pose[2]) - float(tz_here)) if self.tz is not None else None
            blk, why = self.cvol.is_blocked(
                pose[0], pose[1], tcp_radius_mm=tcp_radius_mm, frame="base",
                exclude_xy=exclude_xy,
                max_height_mm=(h_above_table + 10.0) if h_above_table is not None else None)
            if blk:
                return False, "防撞体积: " + why
        return True, "ok"

    def _check_self_collision(self, arm, q7_deg, waist_deg, head_deg, other_arm_q7):
        """球链自碰撞检查。返回 (ok, msg, min_mm)"""
        try:
            if arm == "left_arm":
                r = SCC.check_pose(self.kin, waist_deg, q7_deg, other_arm_q7, head_deg)
            else:
                r = SCC.check_pose(self.kin, waist_deg, other_arm_q7, q7_deg, head_deg)
        except Exception as e:
            return True, "自碰撞检查异常(跳过): %s" % e, None
        if r["min_mm"] < SELF_COLLIDE_MIN_MM:
            return False, ("自碰撞风险: 最近 %.0fmm (%s <-> %s)"
                           % (r["min_mm"], r["min_pair"][0], r["min_pair"][1])), r["min_mm"]
        return True, "ok", r["min_mm"]

    def _arm_can_reach(self, arm, pose):
        lim = self.ws[arm]
        x, y, z = pose[0], pose[1], pose[2]
        if not (lim["x"][0] <= x <= lim["x"][1]): return False
        if not (lim["y"][0] <= y <= lim["y"][1]): return False
        if not (lim["z"][0] <= z <= lim["z"][1]): return False
        return True

    # ---------------- 抓取规划（复用 pipeline 的逻辑） ----------------
    def plan_pick(self, obj, arm, q_seed_deg, waist_deg,
                  other_arm_q7=None, head_deg=None):
        bx, by, bz = [float(v) for v in obj["base_xyz_mm"]]
        fit = obj.get("axis_fit")
        # 该处桌面高度（优先桌面箱体顶 z_top，见 table_z_at 注释）
        tz_here = self.table_z_at(bx, by)
        if tz_here is not None:
            # 抓取高度 = 桌面上方固定高度。
            # 空间核查实算：桌面上 75mm → 掌心距箱顶 75.1mm、手↔桌净空 36.8mm。
            # 不要用"瓶高中点"或"瓶高比例"：瓶底被遮挡时 z_low 偏高 24mm，
            # 按比例算会把掌心推到瓶口附近（旧公式 gz=bz+20 就是这样握空的）。
            gz = float(tz_here) + GRASP_ABOVE_TABLE_MM
        elif fit is not None:
            # 无桌面基准时退回瓶身比例，但必须 fail-closed 提示调用方
            gz = float(fit["z_low"]) + 0.55 * max(float(fit["z_high"]) - float(fit["z_low"]), 1.0)
        else:
            gz = bz + 20.0
        gz += GRASP_Z_OFFSET_MM
        rx, ry, rz = grasp_rpy_deg(arm)      # 掌心朝内，手指上下张开

        # ★ 侧向进入（2026-12-03 修正）
        # 原策略"TCP 直推到瓶轴"是错的：TCP 在瓶轴时，指尖已越过瓶轴
        # 70mm（FINGER_LEN），手是【穿过】瓶子前进，必然把瓶子推走。
        #
        # 现在改为三段：
        #   1. pre_approach  移到瓶子【侧面】（y 方向偏移 SIDE_OFFSET），
        #                    此时手指全开、远离瓶子
        #   2. approach_side 沿 y 方向【横移】进入，让瓶身从侧面滑进虎口
        #   3. grasp         合指（位置不进不退）
        #
        # TCP 停在瓶轴【后方】TCP_BACK mm，使虎口中心 (TCP + TCP_BACK)
        # 正好落在瓶轴上。
        side_sign = -1.0 if arm == "right_arm" else 1.0   # 右臂从 -y 侧进入
        grasp_x = bx - TCP_BACK_MM                        # TCP 在瓶轴后方
        side_y = by + side_sign * SIDE_OFFSET_MM          # 侧面起点
        stages = {
            "pre_approach":  [grasp_x, side_y, gz + SIDE_LIFT_MM, rx, ry, rz],
            "approach_side": [grasp_x, by, gz, rx, ry, rz],
            "grasp":         [grasp_x, by, gz, rx, ry, rz],
            "lift":          [grasp_x, by, gz + 120.0, rx, ry, rz],
        }
        out = {"ok": True, "stages": {}, "violations": [],
               "grasp_rpy_deg": [round(v, 1) for v in (rx, ry, rz)],
               "target_base_mm": [round(bx, 1), round(by, 1), round(bz, 1)],
               "strategy_detail": {
                   "mode": "侧向进入",
                   "bottle_axis_xy": [round(bx, 1), round(by, 1)],
                   "grasp_tcp_xy": [round(grasp_x, 1), round(by, 1)],
                   "squeeze_center_xy": [round(grasp_x + TCP_BACK_MM, 1), round(by, 1)],
                   "side_entry_y": [round(side_y, 1)],
                   "finger_len_mm": FINGER_LEN_MM,
                   "tcp_back_mm": TCP_BACK_MM,
                   "open_width_mm": OPEN_WIDTH_MM,
               }}
        q = list(q_seed_deg)
        for name, pose in stages.items():
            # approach_side 与 grasp 是同一个 XY，目标瓶自身也不算障碍。
            # 漏掉它会把瓶子当成 156mm 高的障碍，从而误判"防撞体积阻挡"。
            excl = (bx, by, 45.0) if name in ("approach_side", "grasp", "lift") else None
            ok, msg = self._check_point(arm, pose, exclude_xy=excl, tcp_radius_mm=35.0)
            if not ok:
                out["stages"][name] = {"ok": False, "pose": pose, "reason": msg}
                out["violations"].append("%s: %s" % (name, msg))
                out["ok"] = False
                continue
            # 抓取必须约束姿态（掌心要正对瓶身），绝不能用 position_only，
            # 否则手掌朝向可能翻到任意方向。
            # 用多 seed 择优：从下垂姿态直接解水平握姿容易卡在坏解上。
            ik, _i = solve_best(self.kin, arm, pose, default_seeds(arm, q),
                                waist_deg, position_only=False, pos_tol=1.0)
            if ik is None:
                from atom_skill.kinematics import IKResult
                ik = IKResult(success=False, q_deg=list(q), pos_err_mm=999.0,
                              rot_err_deg=0.0, iterations=0, message="multiseed all failed")
            jump_ok = True
            if ik.success and other_arm_q7 is not None and head_deg is not None:
                sc_ok, sc_msg, sc_mm = self._check_self_collision(
                    arm, list(ik.q_deg), waist_deg, head_deg, other_arm_q7)
                if not sc_ok:
                    jump_ok = False
                    out["violations"].append("%s: %s" % (name, sc_msg))
            if ik.success:
                d = float(np.max(np.abs(np.array(ik.q_deg) - np.array(q))))
                if d > self.max_joint_delta:
                    # 真实流程里这段跳变由"先回预备位"承担，不直接判死。
                    jump_ok = False
                    out.setdefault("needs_ready_transition", []).append(
                        {"stage": name, "max_delta_deg": round(d, 1)})
                    out["violations"].append(
                        "%s: 跳变 %.0f° 需经预备位过渡（拆 %d 段）"
                        % (name, d, int(np.ceil(d / self.max_joint_delta))))
                q = list(ik.q_deg)
            out["stages"][name] = {
                "ok": bool(ik.success) and jump_ok,
                "pose": [round(v, 1) for v in pose],
                "q_deg": np.round(ik.q_deg, 2).tolist() if ik.success else None,
                "pos_err_mm": round(float(ik.pos_err_mm), 3),
                "rot_err_deg": round(float(ik.rot_err_deg), 3),
                "position_only": False,       # 抓取必约束姿态
                "reason": ik.message if not ik.success else ("" if jump_ok else "需预备位过渡"),
            }
            if not (ik.success and jump_ok):
                out["ok"] = False
        return out

    # ---------------- 预备位过渡 ----------------
    def plan_approach_ready(self, arm, q_cur_deg, q_target_deg, waist_deg):
        """从当前姿态过渡到"抓取前预备姿态"。

        为什么需要独立一段：
            当前 FSM=1 阻尼态手臂自然下垂（TCP 甚至低于桌面），
            而抓取要求掌心水平握持。从下垂直接跳到水平握姿，
            腕部需翻转近 90~100°，一步到底会触发跳变保护。

        关键：不能直接在关节空间插值到目标。
            实测起点 TCP z=-270mm（桌面 -48.6），关节插值会让末端
            沿弧线向前下方扫过 —— 前段仍在桌面以下，等于贴着桌底走。
            正确做法是**两阶段**：
              阶段1（抬起）：先把 TCP 竖直抬到桌面以上安全高度
                             （x/y 尽量不动，纯 z 上移）
              阶段2（就位）：在安全高度上再摆到预备姿态

        返回 dict（ok / stage1 / stage2 / violations）
        """
        qa = np.array(q_cur_deg, dtype=float)
        qb = np.array(q_target_deg, dtype=float)
        safe_z = (self.tz + TRANSIT_ABOVE_TABLE_MM) if self.tz is not None else None
        z_floor = (self.tz + self.margin + PALM_HALF_MM) if self.tz is not None else None

        p_cur = self.kin.fk_arm_pose(arm, qa, waist_q_deg=waist_deg, use_tcp=True)
        p_tgt = self.kin.fk_arm_pose(arm, qb, waist_q_deg=waist_deg, use_tcp=True)

        violations = []
        stage1 = None

        # ---- 阶段1：竖直抬起（仅当起点低于安全高度时） ----
        if safe_z is not None and p_cur[2] < safe_z:
            # 抬起目标：保持 x/y，z 升到安全高度；姿态用目标姿态（边抬边转腕）
            lift_pose = [p_cur[0], p_cur[1], safe_z, *grasp_rpy_deg(arm)]
            ik_lift, _ = solve_best(self.kin, arm, lift_pose, default_seeds(arm, qa),
                                    waist_deg, position_only=False, pos_tol=2.0)
            if ik_lift is None or not ik_lift.success:
                # 抬不起就退一步：只保证抬高，不约束姿态
                ik_lift, _ = solve_best(self.kin, arm, lift_pose, default_seeds(arm, qa),
                                        waist_deg, position_only=True, pos_tol=5.0)
            if ik_lift is None or not ik_lift.success:
                violations.append("阶段1(竖直抬起)无解：起点 z=%.0f 无法抬到 %.0f"
                                  % (p_cur[2], safe_z))
            else:
                q_lift = np.array(ik_lift.q_deg, dtype=float)
                d1 = float(np.max(np.abs(q_lift - qa)))
                n1 = max(1, int(np.ceil(d1 / self.max_joint_delta)))
                stage1 = {"q_to": np.round(q_lift, 2).tolist(),
                          "max_delta_deg": round(d1, 1), "split_segments": n1}
        q_mid = np.array(stage1["q_to"]) if stage1 else qa

        # ---- 阶段2：在安全高度摆到预备姿态 ----
        d2 = float(np.max(np.abs(qb - q_mid)))
        n2 = max(1, int(np.ceil(d2 / self.max_joint_delta)))
        pts = []
        for k in range(1, n2 + 1):
            t = k / float(n2)
            s = t * t * (3.0 - 2.0 * t)
            pts.append((q_mid + (qb - q_mid) * s).round(2).tolist())

        chain = self.kin._chain(arm)
        for k, q in enumerate(pts):
            for i, (xyz, axis, lo, hi) in enumerate(chain):
                qr = np.radians(q[i])
                if not (lo - 1e-6 <= qr <= hi + 1e-6):
                    violations.append("阶段2第%d段 j%d=%.1f° 超限" % (k + 1, i, q[i]))
            pose = self.kin.fk_arm_pose(arm, q, waist_q_deg=waist_deg, use_tcp=True)
            if z_floor is not None and pose[2] < z_floor - 5.0:
                violations.append("阶段2第%d段 穿到桌下: TCP z=%.0f < %.0f"
                                  % (k + 1, pose[2], z_floor))

        p_end = self.kin.fk_arm_pose(arm, qb, waist_q_deg=waist_deg, use_tcp=True)
        end_ok, end_msg = self.kin.check_workspace(
            arm, p_end, table_z_mm=self.tz,
            table_z_margin_mm=self.margin + PALM_HALF_MM)
        if not end_ok:
            violations.append("过渡终点仍越界: %s" % end_msg)

        return {
            "ok": len(violations) == 0,
            "q_from": [round(v, 2) for v in qa],
            "q_to": [round(v, 2) for v in qb],
            "start_tcp_z_mm": round(float(p_cur[2]), 1),
            "target_tcp_z_mm": round(float(p_tgt[2]), 1),
            "safe_z_mm": round(safe_z, 1) if safe_z is not None else None,
            "stage1_lift": stage1,
            "stage2_waypoints": pts,
            "stage2_split_segments": n2,
            "total_split_segments": (stage1["split_segments"] if stage1 else 0) + n2,
            "violations": violations[:4],
        }

    # ---------------- 转腰扫掠检查 ----------------
    def check_waist_sweep(self, arm, q_hold_deg, waist_from, waist_to, step=5.0):
        """持瓶转腰时的扫掠安全检查。

        保持臂关节不变，只改变腰角，逐点算 TCP 位置：
          - 高度必须始终高于桌面 + 转场余量（防止扫到桌面/篮子）
          - 不能进入防撞体积的障碍格
        """
        res = {"ok": True, "samples": [], "min_z": None, "violations": []}
        w = waist_from
        zs = []
        while (step > 0 and w <= waist_to + 1e-9) or (step < 0 and w >= waist_to - 1e-9):
            p = self.kin.fk_arm_pose(arm, q_hold_deg, waist_q_deg=w, use_tcp=True)
            zs.append(float(p[2]))
            if self.tz is not None:
                need = self.tz + TRANSIT_ABOVE_TABLE_MM - 40.0   # 留 40mm 容差
                if p[2] < need:
                    res["ok"] = False
                    res["violations"].append(
                        "腰%.0f° 时 TCP z=%.0fmm < 要求 %.0fmm" % (w, p[2], need))
            if self.cvol is not None:
                blk, why = self.cvol.is_blocked(p[0], p[1], tcp_radius_mm=40.0, frame="base")
                if blk:
                    res["ok"] = False
                    res["violations"].append("腰%.0f° 防撞: %s" % (w, why))
            res["samples"].append([round(w, 1), round(float(p[0]), 1),
                                   round(float(p[1]), 1), round(float(p[2]), 1)])
            w += step
        res["min_z"] = round(min(zs), 1) if zs else None
        return res
    def plan_place(self, arm, drop_xyz, waist_deg, q_seed_deg,
                   basket_exclude_xy=None, release_heights=None,
                   other_arm_q7=None, head_deg=None):
        """投放规划。waist_deg 为投放时使用的腰角（可能已转过腰）。

        释放高度自动下探：从低往高试，取能解出的最低高度。
          太高 -> 手臂伸不到；太低 -> 可能撞篮沿。实测篮沿最高约 100mm。
        """
        dx, dy, dz = [float(v) for v in drop_xyz]
        excl = None
        if basket_exclude_xy is not None:
            excl = (float(basket_exclude_xy[0]), float(basket_exclude_xy[1]),
                    BASKET_EXCLUDE_R_MM)
        if self.tz is None:
            return {"ok": False, "stages": {}, "violations": ["无桌面高度参考"],
                    "waist_deg": waist_deg}
        # 投放点正下方的桌面高度（篮子处比基座原点高，实测差约 18mm）
        tz_here = self.table_z_at(dx, dy)
        if tz_here is None:
            tz_here = float(self.tz)
        if release_heights is None:
            # 高处更容易解（低处手臂伸不到位），所以从高往低扫，取能解的最低者
            release_heights = list(range(240, 89, -10))   # 桌面上方 mm

        chosen_zh = None
        for zh in release_heights:
            z_abs = tz_here + zh
            pose = [dx, dy, z_abs, 0.0, 0.0, 0.0]
            ok, _ = self._check_point(arm, pose, exclude_xy=excl)
            if not ok:
                continue
            ik, _i = solve_best(self.kin, arm, pose, default_seeds(arm, q_seed_deg),
                                waist_deg, position_only=True)
            if ik is not None and ik.pos_err_mm <= DROP_POS_TOL_MM:
                chosen_zh = zh          # 继续往下试，直到解不出来为止
            elif chosen_zh is not None:
                break                   # 已经找到最低可解高度
        if chosen_zh is None:
            return {"ok": False, "stages": {}, "waist_deg": waist_deg,
                    "violations": ["释放高度 90~240mm 全部不可解"]}

        drop_z = tz_here + chosen_zh
        hover_z = drop_z + 90.0
        transit_z = max(tz_here + TRANSIT_ABOVE_TABLE_MM, hover_z)
        # 投放沿用抓取时的掌心朝向，全程不翻腕（拿着瓶子翻腕容易脱手/洒）
        prx, pry, prz = place_rpy_deg(arm)
        stages = {
            "transit_high": [dx, dy, transit_z, prx, pry, prz],
            "hover_basket": [dx, dy, hover_z, prx, pry, prz],
            "drop":         [dx, dy, drop_z, prx, pry, prz],
            "retreat":      [dx, dy, hover_z, prx, pry, prz],
        }
        out = {"ok": True, "stages": {}, "violations": [],
               "place_rpy_deg": [round(v, 1) for v in (prx, pry, prz)],
               "waist_deg": waist_deg, "release_at": "drop"}
        q = list(q_seed_deg)
        for name, pose in stages.items():
            ok, msg = self._check_point(arm, pose, exclude_xy=excl)
            if not ok:
                out["stages"][name] = {"ok": False, "pose": pose, "reason": msg}
                out["violations"].append("%s: %s" % (name, msg))
                out["ok"] = False
                continue
            # 投放阶段只约束位置，用多 seed 择优（单 seed 从抬升位解不到篮内）
            ik, _i = solve_best(self.kin, arm, pose, default_seeds(arm, q),
                                waist_deg, position_only=True)
            if ik is None:
                from atom_skill.kinematics import IKResult
                ik = IKResult(success=False, q_deg=list(q), pos_err_mm=999.0,
                              rot_err_deg=0.0, iterations=0, message="multiseed all failed")
            jump_ok = True
            if ik.success and other_arm_q7 is not None and head_deg is not None:
                sc_ok, sc_msg, sc_mm = self._check_self_collision(
                    arm, list(ik.q_deg), waist_deg, head_deg, other_arm_q7)
                if not sc_ok:
                    jump_ok = False
                    out["violations"].append("%s: %s" % (name, sc_msg))
            if ik.success:
                d = float(np.max(np.abs(np.array(ik.q_deg) - np.array(q))))
                if d > self.max_joint_delta:
                    jump_ok = False
                    out["violations"].append("%s: 跳变 %.0f° 超限" % (name, d))
                q = list(ik.q_deg)
            out["stages"][name] = {
                "ok": bool(ik.success) and jump_ok,
                "pose": [round(v, 1) for v in pose],
                "q_deg": np.round(ik.q_deg, 2).tolist() if ik.success else None,
                "pos_err_mm": round(float(ik.pos_err_mm), 3),
                "rot_err_deg": round(float(ik.rot_err_deg), 3),
                "reason": ik.message if not ik.success else ("" if jump_ok else "跳变/自碰撞"),
            }
            if not (ik.success and jump_ok):
                out["ok"] = False
        return out

    # ---------------- 投放点余量检查 ----------------
    def check_drop_margin(self, drop_xy, candidates, min_margin_mm=45.0):
        """检查投放点离篮内可见落点簇边界的余量。

        余量太小意味着投放点贴着篮沿，瓶子容易落在框边上滑出去。
        """
        if len(candidates) == 0:
            return {"ok": False, "margin_mm": None, "reason": "无候选点"}
        c = np.asarray(candidates)[:, :2]
        d = np.linalg.norm(c - np.array(drop_xy[:2]), axis=1)
        # 用最近若干点的分布估计到边界的距离
        inside = c[d < 120.0]
        if len(inside) < 4:
            margin = 0.0
        else:
            # 半径 = 以投放点为中心、能覆盖 90% 邻近点的距离
            margin = float(np.percentile(d[d < 120.0], 90))
        ok = margin >= min_margin_mm
        return {"ok": ok, "margin_mm": round(margin, 1),
                "reason": "" if ok else
                "投放点距篮内边界仅 %.0fmm（<%.0f），瓶子可能落在篮沿上"
                % (margin, min_margin_mm)}

    # ---------------- 主入口 ----------------
    def build(self, snapshot_objects, basket_candidates, st):
        """snapshot_objects: pipeline 的 objects 列表
           basket_candidates: {basket_name: Nx3 候选落点(基座mm, 已筛桌面)}
        """
        cur_waist = float(st["waist_deg"])

        # 1) 按规则筛选目标
        targets = []
        for o in snapshot_objects:
            cls = o["cls"]
            if cls not in SORTING_RULES:
                continue
            if o.get("in_basket"):
                continue
            if o.get("base_xyz_mm") is None:
                continue
            targets.append(o)

        # 2) 逐个生成任务
        tasks: List[TaskItem] = []
        for i, o in enumerate(targets, 1):
            dest = SORTING_RULES[o["cls"]]
            bx, by, bz = [float(v) for v in o["base_xyz_mm"]]
            natural = "left_arm" if by >= 0 else "right_arm"
            # 用抓取侧作为主臂；抓取点必须在该臂可达域内
            if not self._arm_can_reach(natural, [bx, by, bz + 20.0]):
                ti = TaskItem(idx=i, cls_name=o["cls"], dest_basket=dest, arm=natural,
                              pick_xyz=[round(bx, 1), round(by, 1), round(bz, 1)],
                              drop_xyz=[])
                ti.ok = False
                ti.reason = ("抓取点超出 %s 工作空间 (x%s y%s)，该瓶在机器人不可达区域"
                             % (natural, self.ws[natural]["x"], self.ws[natural]["y"]))
                tasks.append(ti)
                continue

            ti = TaskItem(idx=i, cls_name=o["cls"], dest_basket=dest, arm=natural,
                          pick_xyz=[round(bx, 1), round(by, 1), round(bz, 1)],
                          drop_xyz=[])

            cands = basket_candidates.get(dest)
            if cands is None or len(cands) == 0:
                ti.ok = False
                ti.reason = "未检测到目标篮子 %s 的有效落点" % dest
                tasks.append(ti)
                continue

            key = "left_arm_deg" if natural == "left_arm" else "right_arm_deg"
            q0 = list(st[key])

            # 选投放点：优先篮内几何中心，其次按可达性退让
            drop, place_waist, ik_drop, dinfo = pick_drop_point(
                self.kin, natural, cands, self.ws, self.tz, q0, cur_waist)
            if drop is None:
                ti.ok = False
                ti.reason = "投放点不可解：%s" % dinfo.get("reason", "未知")
                tasks.append(ti)
                continue
            strategy = dinfo.get("strategy", "")

            ti.arm = natural
            ti.strategy = strategy
            ti.place_waist_deg = round(float(place_waist), 2)
            ti.drop_xyz = [round(float(v), 1) for v in drop]
            ti.drop_info = dinfo

            # 另一条臂的当前姿态（自碰撞检查用）
            other_key = "right_arm_deg" if natural == "left_arm" else "left_arm_deg"
            other_q7 = [float(v) for v in st.get(other_key, [0.0] * 7)]
            head_now = [float(v) for v in st.get("head_deg", [0.0, 0.0])]

            ti.pick_plan = self.plan_pick(o, natural, q0, cur_waist,
                                          other_arm_q7=other_q7, head_deg=head_now)
            last = ti.pick_plan["stages"].get("lift", {}).get("q_deg")
            q_seed_place = last if last else q0
            ti.place_plan = self.plan_place(natural, drop, place_waist, q_seed_place,
                                            basket_exclude_xy=drop[:2],
                                            other_arm_q7=other_q7, head_deg=head_now)
            # 转腰扫掠检查：持瓶、保持抬升位关节，只转腰
            lift_q = ti.pick_plan["stages"].get("lift", {}).get("q_deg")
            if abs(place_waist - cur_waist) > 1.0 and lift_q:
                sweep = self.check_waist_sweep(natural, lift_q, cur_waist, place_waist)
                ti.place_plan["waist_sweep"] = sweep
                if not sweep["ok"]:
                    ti.place_plan["ok"] = False
                    ti.place_plan.setdefault("violations", []).extend(sweep["violations"][:2])
            ti.ok = ti.pick_plan["ok"] and ti.place_plan["ok"]

            # ---- 预备位过渡：把"当前姿态 -> 抓取预备姿态"这段显式补上 ----
            # 当前 FSM=1 阻尼态手臂自然下垂，直接抓取要翻近百度的腕；
            # 真实流程必先回预备位。这里生成过渡段并把它算进可行性。
            need_tr = ti.pick_plan.get("needs_ready_transition") or []
            if need_tr:
                first = ti.pick_plan["stages"].get("pre_approach", {})
                q_first = first.get("q_deg")
                if q_first:
                    trans = self.plan_approach_ready(natural, q0, q_first, cur_waist)
                    ti.ready_transition = trans
                    if trans["ok"]:
                        # 过渡可行 -> 该阶段不再是"失败"，而是"经过渡后可达"
                        first["ok"] = True
                        first["via_ready_transition"] = True
                        first["reason"] = ("经 %d 段预备位过渡可达"
                                           % trans["total_split_segments"])
                        ti.pick_plan["ok"] = all(
                            s.get("ok") for s in ti.pick_plan["stages"].values())
                        # 过渡段起点改用过渡末端，保证后续关节序列连续
                        ti.pick_plan["entry_q_deg"] = trans["q_to"]
                        ti.pick_plan["entry_stage1_lift"] = trans.get("stage1_lift")
                        ti.ok = ti.pick_plan["ok"] and ti.place_plan["ok"]
                    else:
                        ti.ok = False
                        ti.pick_plan["violations"].append(
                            "预备位过渡不可行: %s" % (trans["violations"] or ["未知"])[0])

            # ---- 手部动作 + 交织序列 ----
            if ti.ok:
                ti.hand_pick = plan_hand_actions("pick")
                ti.hand_place = plan_hand_actions("place")
                ti.sequence = blend_sequence(ti.pick_plan, ti.place_plan)
            # 投放余量检查：贴篮沿时给警告（不直接判失败，但必须让人看见）
            marg = self.check_drop_margin(drop, cands)
            ti.place_plan["drop_margin"] = marg
            if not marg["ok"]:
                ti.place_plan["warnings"] = [marg["reason"]]
            if not ti.ok:
                vs = (ti.pick_plan.get("violations") or []) + (ti.place_plan.get("violations") or [])
                ti.reason = vs[0] if vs else "规划失败"
            tasks.append(ti)

        # 3) 排序：同臂连续，组内先近后远
        tasks.sort(key=lambda t: (t.arm, abs(t.pick_xyz[1]) if t.pick_xyz else 999))

        plan = {
            "rules": SORTING_RULES,
            "targets_found": len(targets),
            "basket_candidate_counts": {k: int(len(v)) for k, v in basket_candidates.items()},
            "tasks": [t.to_dict() for t in tasks],
            "summary": {
                "total": len(tasks),
                "ok": sum(1 for t in tasks if t.ok),
                "failed": sum(1 for t in tasks if not t.ok),
            },
        }
        return plan
