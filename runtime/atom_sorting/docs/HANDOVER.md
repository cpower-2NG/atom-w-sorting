# ATOM-W 桌面分拣项目 · 交接文档

| 项目 | 内容 |
|---|---|
| 交接日期 | 2026-12-03 |
| 机器 | PC2（ubuntu，192.168.8.13），Dobot Atom-W，1120 RC 固件 |
| 代码 | `~/atom_sorting`（非 git 仓库，改动前请自行备份） |
| 主任务 | **Linker O6 灵巧手抓饮料瓶 → 放入对应篮子** |
| 当前完成度 | 感知/规划/执行链路已打通，可生成计划；真机执行仍需按 §6 逐项确认。碰撞护栏已交付（规划时全路径，默认只报不拦） |
| 相关文档 | `docs/safety_review.md`（整体安全审查，400 行）<br>`docs/collision_guardrail_handover.md`（护栏专题，252 行）<br>`docs/safety_review_evidence/`（脚本、输出、截图、代码快照） |

---

## 0. 30 秒速览

- **能做什么**：D455 采图 → YOLO 检测 → RANSAC 桌面 → 手眼外参转基座系 → IK 规划抓取/投放 → 100 Hz DDS 关节流下发（需 FSM=2、上肢使能）。
- **不能做什么**：不能无人值守跑；不能保证"桌面高度一定对"（取决于位姿与图像是否同秒）；不能保证执行中有人进入工作区会停。
- **今天新增**：几何碰撞护栏（`atom_skill/guardrail.py` + `scripts/guardrail_check.py`），默认 `warn`，只拦"手要压进桌面"和"真穿透"。
- **最大的坑**：`pipeline.py --image <旧图>` 会配实时位姿，桌面会整块错位约 100 mm（已实测复现）。
- **MoveIt 不可用**：PC2 无外网、无 deb 缓存、无 rospy、SRDF 不可用（详见护栏文档 §3）。

---

## 1. 系统与主任务

### 1.1 硬件与接口

| 项 | 说明 |
|---|---|
| 本体 | Dobot Atom-W 轮式双臂人形，腰 + 双臂 7×2 + 头 2 + 升降 3 + 轮 2 |
| 控制 | MIT 直推：`rt/upper/cmd`、`rt/lower/cmd`、`rt/hands/cmd`；状态 `rt/upper|lower|hands/state` |
| FSM | 0 零力矩 / 1 阻尼 / 2 调试 / 100 就绪 / 301 运动。**PC2 驱动上肢只在 FSM=2** |
| 升降 | 三轴带机械抱闸。**禁止 `--include-lift`**；使能前必须确认有人托住或已处于安全高度 |
| 末端 | 双侧 **Linker Hand O6**（6 主动 + 5 被动，177 × 76.5 × 40 mm），双腕各挂 1 颗 D405 |
| 相机 | 头部 D455（848×480 对齐流），腕部 D405 |
| 网络 | **PC2 无外网**（packages.ros.org / archive.ubuntu.com / 清华镜像均超时）；与开发机同网段可 SSH |

### 1.2 软件链路

```
capture_once.py / pipeline.py --cam
        │  图 + 深度 + 同一时刻位姿
        ▼
perception.py   YOLO(best_atomw_v3.pt) + RANSAC 桌面 + robust_bbox_3d_cam
        │  基座系目标点
        ▼
task_planner.py  build() → 选目标/篮、plan_pick、plan_place、过渡段、手部序列
        │  关节角序列
        ▼
run_min_loop.py  预检(FSM/使能/报警) → 100 Hz smoothstep 推流 → 手部动作
```

> `scripts/execute.py`、`scripts/run_sorting_plan.py` 是较早的实现，仍可用但问题更多（见 `safety_review.md` §4 M1/M9）。新流程以 `run_min_loop.py` 为准。

---

## 2. 代码地图

| 文件 | 作用 | 状态 |
|---|---|---|
| `atom_skill/kinematics.py` | 解析 FK/IK（7-DOF 阻尼最小二乘）、升降/头、工作空间检查 | 核心，FK 与 URDF 一致（残差 0.01 mm） |
| `atom_skill/perception.py` | 相机内参/外参、RANSAC 桌面、3D 定位、篮内过滤 | 核心 |
| `atom_skill/calibration.py` | `T_head_pitch_cam` 解耦、`T_base_cam(waist, head)` | 核心；外参自报旋转 2.79° / 平移 7.3 mm |
| `atom_skill/collision_volume.py` | 10 mm 高程图，TCP 周边障碍查询 | 保留，但只作辅助（fail-open 未改） |
| `atom_skill/task_planner.py` | 任务构建、抓/放/过渡、手部序列、自碰撞调用 | 组员在改，14:25 / 15:57 均有改动 |
| `atom_skill/self_collision_check.py` | 球链自碰撞（23 球） | **几何偏小，仅作粗判**（见 §3.2） |
| `atom_skill/guardrail.py` | **新增**：几何护栏（凸包 + 网格精查 + 桌面） | 今天交付 |
| `scripts/run_min_loop.py` | 最小抓放闭环执行 | 当前执行入口 |
| `scripts/guardrail_check.py` | **新增**：对计划做全路径几何检查 | 今天交付 |
| `scripts/pipeline.py` | 采图/检测/规划 CLI | 可用；注意 `--image` 的位姿错配 |
| `scripts/capture_once.py` | 图 + 位姿同秒保存 | **推荐的所有采集入口** |
| `scripts/execute.py` | 旧执行器 | 预检字段不存在（M1），不建议用 |

---

## 3. 今天确认的事实（安全相关）

### 3.1 位姿与图像必须同秒（T1/T7）

- `plan.json`（11:53:05）可**逐位复现**：用 `n_030`（11:49:40 存盘）配 11:53:05 的位姿，绿瓶 conf 0.9403248429、基座系 [550.5, −22.1, 75.3]、桌面 +41.0，与文件完全一致。
- 那张图实际是头 ≈40° 时拍的，28.306° 是另一时刻的读数 → 桌面解成 **+41 mm 且倾斜 12°**，真实约 **−48 mm**。
- 同秒证据：`live3`（12:33:33 图 / 12:33:34 位姿，头 39.85°）地面俯角实测 60.4°，模型 61.6°，差 1.2°；基座系倾角 1.55°。
- **结论**：外参模型没问题；错的是"旧图配新位姿"。采集一律用 `capture_once.py`，没有同帧位姿的图不要拿来规划。

### 3.2 现有碰撞检测的盲区

| 部位 | 球链半径 | 真实半宽/半径 | 盲区 |
|---|---|---|---|
| 躯干 | 90 | 138 / 141 | **48 mm** |
| 前臂 | 24 | 52 | 28 mm |
| 上臂 | 28 | 47–52 | 20 mm |
| 手 | 22 | 38（半宽） | 16 mm |

- 拒绝阈值 20 mm，但躯干附近 48 mm 内的碰撞查不到。
- `_check_self_collision` 在异常时 `return True`（放行）。
- 外部碰撞只有 TCP 点；手 177 mm、前臂、肘都不在检查内。

### 3.3 起点/过渡是高风险段

从阻尼态下垂姿态直接插值去 `pre_approach`，几何护栏查出：

- 右臂：摆动 33% 处，**腕上 D405 相机支架离桌面 5.2 mm**（旧计划完全没有这项检查）
- 左臂：手腕蹭大腿 8.8 mm（静止姿态的自然接触，不阻断）

**处理**：先竖直抬到桌面以上再摆姿态（`plan_approach_ready` 的两段式思路是对的），并把护栏接上。

### 3.4 其他

- `robot_config.yaml` 的 `end_effector.type` 仍是 `"oy_rohand"`，`tcp_offset` 按傲意 ROH-A001 推的；实机是 **O6**。170 mm 更接近指尖而不是掌心。
- URDF 里的 AG95 夹爪网格是**毫米单位**，机身是米；混用会得到 1000 倍几何（护栏已整体跳过 AG95）。
- `n_0xx` 三帧是从录像抽的（文件时间只差 70 ms，画面却完全不同），真实拍摄时刻未知，不要当实时帧用。

---

## 4. 碰撞护栏（今天交付）

### 4.1 是什么

`atom_skill/guardrail.py`：用已装的 `pinocchio 3.2.0 + hppfcl 2.4.5` 做真正几何碰撞检查。

- 机身：`atom-w-p2-local.urdf` 网格 → 每连杆凸包
- 手：O6 方盒代理 177 × 76.5 × 76.5（比实际 40 mm 厚保守）
- 桌面：**实心箱体**（从同秒深度图生成，z 从桌面往下 500 mm；不再只做 30 mm 薄板），把"桌内下方"整块封死
- 两阶段：凸包粗筛（0.3 ms/构型）→ 距离 < 30 mm 的对用原网格精查（1–3 ms）
- 规划时对整条 smoothstep 插值路径逐点检查

### 4.2 默认策略：不影响主任务

| policy | 几何上不满足 10 mm 时 | 实际拦截 |
|---|---|---|
| `warn`（默认） | 打印 WARN | 只有 **桌面 < 10 mm** 或 **连杆 < 0 mm** 才 BLOCK |
| `block` | 打印 | 不满足 10 mm 就 BLOCK |

紧急开关：`--hard-table -999` 可完全关掉桌面硬拦（退回纯告警）。

### 4.3 实测

| 用例 | 结果 |
|---|---|
| 11:53 计划各阶段 | PASS，最近 10.6 mm |
| 从下垂出发的过渡段（右臂） | BLOCK：相机支架 ↔ 桌面 5.2 mm |
| 手压到桌面上方 3.6 mm | BLOCK：手 ↔ 桌 0.8 mm |
| 手在桌面上方 28.6 mm | PASS：25.4 mm |

### 4.4 怎么用

```bash
cd ~/atom_sorting
# 检查计划（默认 warn：只报不拦）。桌面箱体从同秒深度图生成
~/miniforge3/envs/Atom/bin/python scripts/guardrail_check.py \
    --plan ~/pipeline_test/plan.json \
    --depth ~/pipeline_test/live2_depth_m.npy \
    --pose ~/pipeline_test/live2_pose.json

# 加过渡段诊断（从当前下垂姿态出发）
... --start-q "6.33,-5.24,-7.24,76.63,9.64,-7.66,16.49"

# 严格模式（验收/比赛前）
... --policy block

# 退出码：0 无硬失败 / 1 BLOCK / 2 无法检查
```

接入建议（渐进，任一步可停）：
1. 先命令行旁路，只贴日志；
2. 稳定后在 `run_min_loop.py` 执行前加 `if r["blocked"]: return 2`；
3. 最后才进 `task_planner.build()`。

细节见 `docs/collision_guardrail_handover.md`。

---

## 5. 运行手册

### 5.1 环境

```bash
# 唯一可用的 Python 环境
~/miniforge3/envs/Atom/bin/python
# 别用系统 python3（缺 pinocchio/YOLO）
```

### 5.2 只读检查（任何时候都可跑）

```bash
cd ~/atom_sorting
~/miniforge3/envs/Atom/bin/python ~/fk_now.py          # 当前关节角 + FK
~/miniforge3/envs/Atom/bin/python scripts/robot_ctl.py status
```

### 5.3 采集（必须同秒位姿）

```bash
~/miniforge3/envs/Atom/bin/python ~/capture_once.py live5
# 产出：~/pipeline_test/live5_rgb.png / live5_depth_m.npy / live5_pose.json
```

### 5.4 规划

```bash
# 纯离线（用已存图）
~/miniforge3/envs/Atom/bin/python scripts/pipeline.py \
    --image ~/pipeline_test/live5_rgb.png \
    --depth ~/pipeline_test/live5_depth_m.npy --json /tmp/p.json

# 实时采图 + 规划（会占相机）
... scripts/pipeline.py --cam --save ~/pipeline_test/live6 --json /tmp/p.json
```

### 5.5 执行（危险，逐项确认后再动）

前置条件：FSM=2、上肢 17 轴使能、无报警、升降未使能、人离开工作区、`ALLOW_MOTION=True` 且加 `--i-have-authorization`。

```bash
~/miniforge3/envs/Atom/bin/python scripts/run_min_loop.py            # 默认只打印计划
~/miniforge3/envs/Atom/bin/python scripts/run_min_loop.py --go --i-have-authorization
```

---

## 6. 上机检查清单（按顺序，做不完不要跑完整流程）

| # | 事项 | 判据 |
|---|---|---|
| 1 | 左右手索引 | 对右手食指发 +0.1 rad，看哪只手动 |
| 2 | 手部驱动参数 | 官方 `kp=50, kd=2`；手指平稳到位、无抖动发热 |
| 3 | 停推是否保持 | 单关节 +5° 推流结束观察 10 s，漂移 < 0.5° |
| 4 | 实机软限位 | 逐关节低速靠近，记录 `pos_err_code` 置位角度（腕 pitch 曾在 −24.6° 报警） |
| 5 | 外参/桌面基准 | 头 28°、34°、40° 各用 `capture_once.py` 采一帧；桌面高度一致 ±5 mm、倾角 < 2° |
| 6 | 头读数是否实时 | 手托头到 28° 扶住，看 `robot_ctl status` 是否跟着变 |
| 7 | TCP 标定 | 卷尺量腕到指尖/掌心；点击法重做，位姿同秒 |
| 8 | 掌心法向 | 握拳看拳心朝向，确定 `grasp_rpy_deg` 与 `tcp_offset` 分量 |
| 9 | 护栏桌面箱体 | 用**当前站位**同秒图跑 `--depth/--pose` 重新生成；默认值只对 12:27 站位有效 |
| 10 | 开机流程 | 人工托双臂到桌面上方再使能，起点包络高于桌面 60 mm |

---

## 7. 未完成与优先级

**P0（下一次上机前）**
1. 在**当前站位**用 `capture_once.py` 采一帧，生成桌面平面 + 多边形，替换护栏写死的盒体。
2. 确认位姿与图像同秒（`capture_once.py`），停用任何"旧图 + 实时位姿"的用法。
3. 手部索引与 kp/kd 实测（清单 1、2）。

**P1（首次带瓶测试前）**
4. 把护栏接进 `run_min_loop`（只拦 `blocked`），过渡段先抬后摆。
5. 修 `execute.py` 预检字段（M1），或直接弃用。
6. TCP 标定（清单 7、8）。
7. 篮子做成几何体（目前被 220 mm 半径排除，等于不查）。

**P2**
8. O6 手指用胶囊补全（官方 URDF 有 12 个手 link 的 origin，网格缺）。
9. 运行时 20–50 Hz 监控 + 跟踪误差/力矩阈值停流。
10. 统一两套规划实现、三处余量参数。

---

## 8. 已知坑（踩过的）

| 坑 | 现象 | 处理 |
|---|---|---|
| `pipeline.py --image` 配实时位姿 | 桌面整块偏 ~100 mm、倾斜 12° | 只用 `capture_once.py` 的同秒数据 |
| `n_0xx` 是录像抽帧 | 文件时间相邻、画面完全不同 | 不当实时帧用 |
| URDF 的 AG95 网格是 mm | 几何放大 1000 倍、距离 −66 m | 跳过 AG95（实机也不是它） |
| `end_effector.type` 仍是 `oy_rohand` | TCP 按 ROH-A001 推的 170 mm | 改成 O6 并重新标定 |
| 球链半径被调小 | 躯干盲区 48 mm | 用几何护栏，不要只信球链 |
| `self_collision_check` 异常即放行 | 检查失效时静默通过 | 护栏用 fail-closed |
| MoveIt 装不上 | 无外网、无 deb、无 rospy | 用 pinocchio+hppfcl |
| 升降带抱闸 | 使能后停推会塌 | 禁 `--include-lift` |
| 机器人被挪动过 | 桌面包围盒/近边失效 | 每次换位置重新采桌面 |

---

## 9. 文档与证据索引

| 文件 | 内容 |
|---|---|
| `docs/safety_review.md` | 整体安全审查：护栏链路、T1–T8、G1–G8、M1–M12、上机清单 |
| `docs/collision_guardrail_handover.md` | 碰撞护栏专题：设计、ACM、策略、限制、验收 |
| `docs/safety_review_evidence/scripts/` | 14 个离线审查脚本（A–L） |
| `docs/safety_review_evidence/outputs/` | 对应原始输出（`a_table.txt` … `l_guardrail.txt`） |
| `docs/safety_review_evidence/imgs/` | 标定帧与各现场帧缩略图 |
| `docs/safety_review_evidence/deliverable/` | `guardrail.py` / `guardrail_check.py` 归档 |
| `docs/safety_review_evidence/snapshot_1312_1355.tar.gz` | 被审代码快照（13:12 + 13:55） |

---

## 10. 交接时的一句话

**主任务是让 O6 稳稳抓住瓶子；护栏和审查都是为了让这件事能持续做下去，而不是把它停下来。** 默认只拦"手要压进桌子"，其余只告警；任何会卡住主任务的改动，都应该先以旁路方式跑一段再启用。
