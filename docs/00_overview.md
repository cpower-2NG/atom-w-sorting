# 00 · 系统总览

## 1. 硬件与网络

| 节点 | 地址 | 作用 |
|---|---|---|
| PC2 | `192.168.8.13`（Ubuntu 20.04，RTX 5000 Ada） | 机器人大脑：相机、YOLO、规划、保持器、手控；本仓库部署在这里 |
| PC1 | `192.168.8.234`（RPC 51234/51235） | 实时运控：DDS 话题、FSM、下肢/上肢伺服；本仓库不直接改 PC1 |
| 头部相机 | RealSense D455，序列号 `254122304597` | 分拣主视角，RGB 1280×720 + 深度 |
| 双腕相机 | D405 ×2 | 本仓库主流程未使用（保留在 `atom_sorting/scripts/calibrate_handeye.py`） |
| 机械臂 | 7 DOF ×2 + 腰 1 + 头 2 | 17 轴上肢（`rt/upper/cmd` × 17） |
| 手 | 傲意 ROH-A001 | 6 通道 ×2（四指 + 拇指弯 + 拇指旋），`rt/hands/cmd` |
| 升降 | 3 轴（J0/J1/J2） | 带机械抱闸，承托上半身；**软件绝不写 `rt/lower/cmd`** |

## 2. 坐标系

| 系 | 定义 | 用途 |
|---|---|---|
| 基座系 `waist_pitch_Link` | 原点随升降/腰走；x 向前、y 向左、z 向上（mm） | 规划、日志、工作空间盒 |
| 手系 W（`wrist_yaw_link`） | 腕轴原点；`X_w` 沿手指向前，`Y_w` 沿掌法线 | 抓取几何窗口 |
| TCP | 腕 + `(170, 35, 0)` mm（右）/ `(170, -35, 0)`（左） | 路径/净空/投放点 |
| 相机系 | D455 optical；经 `T_head_pitch_cam` 动态换算到基座 | 检测 3D 反投影 |

> 左臂 = 右臂的严格镜像：`q_right = [1,-1,-1,1,-1,1,-1]·q_left`，`waist_right = -waist_left`，位姿 `y→-y`、`rpy→(-rx,ry,-rz)`。2026-12-04 数值验证误差 0。

## 3. 软件进程（真机时同时存在）

```
┌──────────────────────── PC2 ────────────────────────┐
│  plan_task*.py / plan_dual.py  (Atom py3.8)         │
│    ├─ D455 取帧 + YOLO v3 + 深度反投影               │
│    ├─ 桌面平面/瓶轴拟合 + 工作空间/高度图              │
│    └─ DLS-IK + 路径检查 → task_plan.json             │
│                                                     │
│  ctrl_hold.py  (Atom py3.8, 100 Hz)                 │
│    └─ 唯一 writer: rt/upper/cmd（17 轴，q/dq/tau/kp/kd）│
│                                                     │
│  task_run.py / task_run_dual.py  (calib py3.10)     │
│    ├─ 读 task_plan.json，按相位发 /tmp/atom_ctrl_hold.cmd │
│    ├─ 收/发手: rt/hands/cmd（HandCommander）          │
│    └─ 关卡：到位/保持/夹持/松手/高度                   │
│                                                     │
│  PC1（运控）: FSM、伺服、抱闸、手 RS485               │
└─────────────────────────────────────────────────────┘
```

- **规划器只读**：读 DDS 状态/相机，不发运动指令。
- **保持器是唯一臂指令 writer**：执行器只写“指令文件”，保持器校验后在同一条 100 Hz 流里插值执行。
- **执行器不写臂话题**：只写保持器指令文件 + `rt/hands/cmd`。
- **FSM 只由手柄切**：软件不 `SetFsmId`、不跑 `robot_ctl.py fsm`。

## 4. 一次任务的相位

```
preshape → approach(lift_vert→transit→pre_hover?→pre_approach)
→ insert(侧入+重力校正) → grasp(闭指+闸门) → lift_short(短抬+回带)
→ place(short→rise→over→hover) → release(先四指后拇指) → retreat(原路回位)
```

每个相位结束都有关卡；可 `--stop-after` 停在 `preshape/approach/insert/lift_short/place` 由人确认。持瓶失败不自动退、不卸夹持。

## 5. 文件职责（runtime/atom_ctrl）

| 文件 | 职责 |
|---|---|
| `ctrl_hold.py` | 100 Hz 17 轴保持器；速度档 8/16、硬上限 20、settle 8；动作段校验/中止；FSM 离开 2 自动退出 |
| `hold_cmd.py` | 保持器客户端（move/stop/status），执行器用 |
| `plan_task.py` | 单臂自然侧规划器：抓取 + VR 式投放 + 回位；`--arm left` 镜像 |
| `plan_task_cross_shift.py` | 跨放规划器：跨侧近沿落点、`--hover-shift-x/y`、`--hover-offset 100` |
| `plan_task_fast.py` + `fast/` | 快路径（C++ IK 可选），计划与 `plan_task.py` 逐位一致 |
| `plan_dual.py` | 同一帧规划两臂，自动 `simultaneous/sequential/single_*` |
| `task_run_dual.py` | 双臂 lockstep 或顺序执行；原型，无重力闭环 |
| `task_run.py` | 单臂执行器：相位/关卡/重力下垂校正/检查点 |
| `sort_loop.py` | 多瓶循环：逐瓶规划→执行，失败排除/重试 |
| `sort_loop_fast.py` | 多瓶循环 + 常驻规划进程（未上机验证） |
| `plan_daemon.py` / `plan_client.py` | 常驻规划进程/客户端（未上机验证） |
| `start_task.py` | 规划→预检→全程执行（未上机验证） |
| `sim_exec.py` | 模拟保持器上彩排计划（离线） |
| `plan_review.py` | 计划一页速览（只读 JSON） |
| `measure_grasp_offset.py` | 现场测抓取偏置 |
| `ro_*.py` | 只读状态/高度监视 |
| `test_*.py` | 纯离线自检 |

## 6. 基础库（runtime/atom_sorting）

- `atom_skill/kinematics.py`：FK/DLS-IK/雅可比/工作空间（numpy）。
- `atom_skill/perception.py`：深度反投影、RANSAC 平面、相机外参。
- `atom_skill/collision_volume.py`：10 mm 高程防撞体积。
- `atom_skill/guardrail.py`：hppfcl 网格碰撞（主流程未用，`run_sorting_plan.py` 用）。
- `scripts/pipeline.py`：YOLO v3 + 手眼 + 3D 定位；规划器通过它取帧/检测。
- `scripts/robot_ctl.py`：只读 status；enable/clear-errors 需 `--confirm`；`fsm 2` 默认拦截。
- `config/robot_config.yaml`：工作空间盒、TCP 偏置、观察姿态、分拣规则。
- `config/calibration.yaml`：手眼外参（rmse 7.30 mm / rot 2.79°）。

## 7. 相关文档

- 运行步骤：[01_quickstart.md](01_quickstart.md)
- 安全红线：[02_safety.md](02_safety.md)
- 规划细节：[04_planning.md](04_planning.md)
- 保持器/刚度：[06_holder_speed_stiffness.md](06_holder_speed_stiffness.md)
- 实测/未实测全表：[10_test_matrix.md](10_test_matrix.md)
