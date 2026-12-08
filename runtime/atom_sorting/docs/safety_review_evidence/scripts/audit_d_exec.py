# -*- coding: utf-8 -*-
"""审查脚本 D（纯计算，只读）：执行链路一致性核查。

  D1 execute.py 预检里读取的字段在 DDS 消息定义中是否存在
  D2 execute.py 能否读取 run_sorting_plan.py 的输出格式
  D3 转腰投放时（place_waist != 当前腰角）的几何影响
  D4 三处运动时长/峰值速度公式对比 + 100Hz Python 推流的周期抖动
  D5 IK 解的关节限位余量
  D6 末端执行器配置的内部一致性
  D7 限位参数在各文件间是否一致
不碰相机、不碰 DDS（只 import 消息类，不创建 Participant）、不写项目目录。
"""
import json
import math
import sys
import time

import numpy as np
import yaml

ROOT = "/home/dobotpc2/atom_sorting"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/atom_skill")
sys.path.insert(0, ROOT + "/atom_skill/dds")
sys.path.insert(0, ROOT + "/scripts")
from atom_skill.kinematics import AtomKinematics, RIGHT_ARM_CHAIN, LEFT_ARM_CHAIN, HEAD_LIMITS_RAD  # noqa: E402

PT = "/home/dobotpc2/pipeline_test/"
cfg = yaml.safe_load(open(ROOT + "/config/robot_config.yaml", encoding="utf-8"))
kin = AtomKinematics.from_config(cfg)
sorting_plan = json.load(open(PT + "sorting_plan.json"))
pipeline_plan = json.load(open(PT + "plan.json"))

print("=" * 88)
print("D1  execute.py preflight() 读取的字段 vs DDS 消息定义")
print("=" * 88)
from dobot_atom.msg import dds_  # noqa: E402

fields = [f for f in dds_.AxisStateInfo_.__dataclass_fields__]
print("  AxisStateInfo_ 实际字段:", fields)
for name in ("enabled_num", "enabled", "total_num", "total", "limit_err"):
    print("    AxisStateInfo_.%-12s 存在? %s" % (name, name in fields))

# 构造一个"右臂未使能 + 腕关节位置超限"的节点状态，跑 execute.preflight 的同款逻辑
def mkax():
    return dds_.AxisStateInfo_(servo_state=3, error_code=0, warn_code=0, pos_err_code=0, vel_err_code=0,
                               torque_err_code=0, node_state=5, display_op_mode=0, is_virtual=False, mcu_temp=0,
                               mos_temp=0, motor_temp=0, bus_voltage=0, software_version=0)


nodes = dds_.MainNodesState_(left_leg=[mkax() for _ in range(6)], right_leg=[mkax() for _ in range(6)], waist=mkax(),
                             left_arm=[mkax() for _ in range(7)], right_arm=[mkax() for _ in range(7)], head=[mkax() for _ in range(2)],
                             ecat2can=[dds_.EcatSlaveInfo_(is_virtual=False, slave_state=1, error_code=0, software_version=0)
                                       for _ in range(2)])
nodes.right_arm[5].servo_state = 0          # 右腕 pitch 未使能
nodes.right_arm[5].pos_err_code = 1         # 位置超限标志（今天实机出现过的报警）
nodes.waist.node_state, nodes.waist.servo_state, nodes.waist.error_code = 5, 3, 0
for ax in nodes.head:
    ax.node_state, ax.servo_state, ax.error_code = 5, 3, 0
problems = []
for part in ("waist", "left_arm", "right_arm", "head"):
    n = getattr(nodes, part, None)
    if n is None:
        continue
    en = int(getattr(n, "enabled_num", getattr(n, "enabled", -1)))
    tot = int(getattr(n, "total_num", getattr(n, "total", -1)))
    if tot > 0 and en != tot:
        problems.append("%s 使能不全 (%d/%d)" % (part, en, tot))
    le = getattr(n, "limit_err", None) or []
    if le:
        problems.append("%s limit_err=%s" % (part, list(le)))
print("  注入故障: 右臂腕pitch未使能(servo_state=0) 且 pos_err_code=1")
print("  execute.preflight 同款逻辑输出 problems =", problems, " ->", "!! 两项故障均未被发现" if not problems else "已发现")
# 对照：motion_backend.read_state 的 healthy 判据
grp = list(nodes.waist for _ in range(1)) + list(nodes.left_arm) + list(nodes.right_arm) + list(nodes.head)
bad = [i for i, ax in enumerate(grp) if not (ax.node_state == 5 and ax.servo_state == 3 and ax.error_code == 0)]
print("  motion_backend.read_state 的 healthy 判据 -> bad 关节 %d 个 => healthy=%s (该判据不检查 pos/vel/torque_err_code)"
      % (len(bad), len(bad) == 0))

print()
print("=" * 88)
print("D2  execute.py 对两种计划文件的实际解析结果")
print("=" * 88)
for tag, p in (("run_sorting_plan.py -> sorting_plan.json", sorting_plan), ("pipeline.py --json -> plan.json", pipeline_plan)):
    targets = p.get("targets", []) if isinstance(p, dict) else p
    n_stages = 0
    hand = 0
    for t in targets:
        stages = t.get("plan", {}).get("stages", t.get("stages", {}))
        n_stages += sum(1 for s in stages.values() if s.get("ok") and s.get("q_deg"))
    print("  %-44s targets=%d, 可执行阶段=%d, 含手部动作阶段=0, 含转腰阶段=%s, 含放置阶段=%s"
          % (tag, len(targets), n_stages, "否", "否" if tag.startswith("pipeline") else "否(execute.py 不解析 tasks[].place)"))

print()
print("=" * 88)
print("D3  转腰投放的几何影响（当前计划未触发；仅在投放腰角≠抓取腰角时出现）")
print("=" * 88)
cur_w = sorting_plan["state"]["waist_deg"]
t0 = sorting_plan["tasks"][0]
print("  当前计划: 抓取腰角 %.2f -> 投放腰角 %.2f (waist_delta=%.1f) => 本次无需转腰" % (cur_w, t0["place_waist_deg"], t0["drop_info"]["waist_delta_deg"]))
lift_q = t0["pick"]["stages"]["lift"]["q_deg"]
other_q = sorting_plan["state"].get("left_arm_deg") or [4.44, 1.37, -16.13, 98.16, -38.69, -23.69, -22.35]
for w_to in (-20.0, -30.0):
    p0 = kin.fk_arm_pose("right_arm", lift_q, waist_q_deg=cur_w, use_tcp=True)
    p1 = kin.fk_arm_pose("right_arm", lift_q, waist_q_deg=w_to, use_tcp=True)
    l0 = kin.fk_arm_pose("left_arm", other_q, waist_q_deg=cur_w, use_tcp=True)
    l1 = kin.fk_arm_pose("left_arm", other_q, waist_q_deg=w_to, use_tcp=True)
    print("  若转腰到 %.1f: 持瓶臂TCP [%6.1f %6.1f %6.1f] -> [%6.1f %6.1f %6.1f] (水平位移 %.0f mm) | 非工作臂(左)TCP [%6.1f %6.1f %6.1f] -> [%6.1f %6.1f %6.1f] (位移 %.0f mm, 不在任何护栏检查内)"
          % (w_to, *p0[:3], *p1[:3], np.hypot(p1[0] - p0[0], p1[1] - p0[1]), *l0[:3], *l1[:3], np.hypot(l1[0] - l0[0], l1[1] - l0[1])))

print()
print("=" * 88)
print("D4  三处运动时长/峰值速度公式 + Python 100Hz 推流周期抖动")
print("=" * 88)
MAXV = 45.0


def smoothstep_peak(dq, dur):
    return 1.5 * dq / dur, 6.0 * dq / dur ** 2


segs = [("plan.json home->pre", 20.08), ("plan.json pre->grasp", 41.65), ("plan.json grasp->lift", 46.34),
        ("sorting_plan place.drop", 50.53)]
print("  %-28s %6s | %-26s | %-26s | %-22s" % ("段", "Δq°", "motion_backend(ratio=20)", "execute.py(speed=0.20)", "trajectory_sim(0.25)"))
for name, dq in segs:
    v1 = MAXV * 0.20
    dur1 = max(0.3, dq / v1)
    v2 = MAXV * 0.20
    dur2 = max(0.4, dq / (v2 * 0.5))
    v3 = MAXV * 0.25
    dur3 = max(0.4, 1.5 * dq / v3)
    a = smoothstep_peak(dq, dur1)
    b = smoothstep_peak(dq, dur2)
    c = smoothstep_peak(dq, dur3)
    print("  %-28s %6.1f | %5.2fs 峰速%5.1f°/s 峰_acc%6.0f | %5.2fs 峰速%5.1f°/s 峰_acc%6.0f | %5.2fs 峰速%5.1f°/s 峰_acc%6.0f"
          % (name, dq, dur1, a[0], a[1], dur2, b[0], b[1], dur3, c[0], c[1]))
print("  (trajectory_sim 的 acc_ok 判据 = 峰值加速度 <= 90*3 = 270 °/s²；配置 max_step_deg=5.0 没有任何代码读取)")
per = []
for _ in range(200):
    t = time.perf_counter()
    time.sleep(0.01)
    per.append((time.perf_counter() - t) * 1000.0)
per = np.array(per)
print("  PC2 上 Python 'sleep(0.01)' 实测周期: 均值 %.2f ms, p99 %.2f ms, 最大 %.2f ms  (Python 非实时循环; 实际推流还要叠加 DDS 序列化)"
      % (per.mean(), np.percentile(per, 99), per.max()))

print()
print("=" * 88)
print("D5  IK 解的关节限位余量 (deg)")
print("=" * 88)
chains = {"right_arm": RIGHT_ARM_CHAIN}


def margins(q):
    out = []
    for i, c in enumerate(RIGHT_ARM_CHAIN):
        qr = math.radians(q[i])
        out.append(min(math.degrees(qr - c[2]), math.degrees(c[3] - qr)))
    return out


nm = ["肩pitch", "肩roll", "肩yaw", "肘pitch", "肘roll", "腕pitch", "腕yaw"]
print("  URDF/代码限位: " + "  ".join("%s[%.0f,%.0f]" % (nm[i], math.degrees(c[2]), math.degrees(c[3])) for i, c in enumerate(RIGHT_ARM_CHAIN)))
print("  IK 内部收窄余量 joint_margin_deg = 2.0")
rows = []
for tag, q in (("plan.json pre_approach", pipeline_plan["targets"][0]["plan"]["stages"]["pre_approach"]["q_deg"]),
               ("plan.json grasp", pipeline_plan["targets"][0]["plan"]["stages"]["grasp"]["q_deg"]),
               ("plan.json lift", pipeline_plan["targets"][0]["plan"]["stages"]["lift"]["q_deg"])):
    rows.append((tag, q))
for ph in ("pick", "place"):
    for sname, s in t0[ph]["stages"].items():
        if s.get("q_deg"):
            rows.append(("sorting_plan %s.%s" % (ph, sname), s["q_deg"]))
print("  %-30s %8s  %s" % ("阶段", "最小余量", "各关节余量"))
for tag, q in rows:
    m = margins(q)
    print("  %-30s %8.1f  %s   <- %s" % (tag, min(m), " ".join("%6.1f" % v for v in m), nm[int(np.argmin(m))]))
print("  实机今天出现过的报警: right_arm[5](腕pitch) pos 超限标志在 -24.6° 时置位 —— 与 URDF 限位 ±90° 不符, 实机软限位待核实")

print()
print("=" * 88)
print("D6  末端执行器配置一致性")
print("=" * 88)
ee = cfg["end_effector"]
print("  end_effector.type = %s | 配置注释: '法兰 50.75 + 转接 14.0 + ROH-A001 掌心 ~105 = 170mm'" % ee["type"])
print("  文档 docs/kinematics_and_calibration.md: 实机为 Linker O6 (全长 177 / 掌宽 76.5 / 掌厚 40 / 指根距腕 ~93-103)")
print("  tcp_offset 右臂 = %s m  -> TCP 距腕 170 mm, 距 O6 指尖(伸直 177) 仅 7 mm: TCP 更接近'指尖'而非'掌心'" % (ee["tcp_offset"]["right_arm"]["xyz_m"],))
print("  task_planner 的掌厚补偿假设: 'TCP 是掌心附近一点, 掌下沿比它低 20mm' -> 与上一行几何不一致, 实机需量取确认")
print("  oy_rohand 预设: open=%s pregrasp=%s grasp=%s" % (ee["oy_rohand"]["open_q_rad"], ee["oy_rohand"]["pregrasp_q_rad"], ee["oy_rohand"]["grasp_q_rad"]))
print("  calibration.yaml 里 tcp_nominal.calibrated = %s ; 全项目读取该标志的代码数 = 0 (grep tcp_nominal 仅命中 yaml 自身)"
      % yaml.safe_load(open(ROOT + "/config/calibration.yaml", encoding="utf-8"))["tcp_nominal"]["calibrated"])

print()
print("=" * 88)
print("D7  同一限位在各文件中的取值")
print("=" * 88)
print("  腰 yaw : robot_config.yaml ±%s | task_planner.WAIST_LIMIT_DEG=%s | 运动学模型 ±%.0f | workspace_limits.yaml(另一套) ±45"
      % (cfg["robot"]["safety"]["waist_yaw_max_deg"], __import__("atom_skill.task_planner", fromlist=["WAIST_LIMIT_DEG"]).WAIST_LIMIT_DEG, math.degrees(2.966)))
print("  头 pitch 上限: 官方软限位 +%.2f | skill.move_head 允许到 +38.0 | observation_pose %.1f | 模型 +%.1f"
      % (math.degrees(0.61), cfg["robot"]["observation_pose"]["head_pitch_deg"], math.degrees(HEAD_LIMITS_RAD[1][1])))
print("  桌面余量  : robot_config.yaml table_z_margin_mm=%s | task_planner 再加掌厚 20 = 45 | trajectory_sim 用 %s (不加掌厚) | skill.move_tcp 用 %s (不加掌厚)"
      % (cfg["robot"]["safety"]["table_z_margin_mm"], cfg["robot"]["safety"]["table_z_margin_mm"], cfg["robot"]["safety"]["table_z_margin_mm"]))
print("  单段关节跳变上限: task_planner 90.0 | pipeline.py 90.0 | 配置 max_step_deg 5.0(未使用)")
print("\n[审查脚本 D 结束 · 纯计算，未创建 DDS Participant]")
