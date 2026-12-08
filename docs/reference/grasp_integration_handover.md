# ATOM-W 抓取接入与完整流畅任务方案（交接给真机控制原会话）

| 项目 | 内容 |
|---|---|
| 交接日期 | 2026-12-03 |
| 来源 | 分支会话（**全程未干扰原会话、未修改 `work/ctrl_1920/`、未向 PC2 推送或执行任何程序、未碰真机**） |
| 承接对象 | 正在跑真机控制的原会话（`ctrl_hold.py` + `hold_cmd.py` + `plan_trial.py`） |
| 对接输入 | 抓取调研交接 [docs/grasp_action_handover.md](grasp_action_handover.md)（22:26 版）；安全手册 [docs/operation_and_safety_sop.md](operation_and_safety_sop.md)（22:20 版）；PC2 只读参考 `task_planner.py` / `collision_volume.py` |
| 目标 | 把新版 `pinch` 抓法与 `hand_ctl.py` 接入现有保持器体系，跑通**一次完整、流畅、内部自动过关卡**的单瓶分拣任务（预置 → 进场 → 抓 → 短抬 → 转运 → 篮上松手 → 回位），不再每段停下等人工确认 |
| 交付物 | 本文档 + 两份**本地草稿脚本**（`work/grasp_integration/plan_task.py`、`task_run.py`；仅本机做过 `py_compile` 与纯函数自检，**未部署、未实跑**，§5 列出 6 处上机前必改项） |

---

## 0. 一句话结论

1. **坐标系和侧向几何本来就吻合，不需要推翻现有臂控**：臂侧 `robot_config.yaml` 的 TCP 在 `right_wrist_yaw_link` 前方 `(170, +35, 0) mm`，在姿态 `[0, 0, 0]` 下正好对应抓取调研的 `Y_w = 35 mm`（名义）、`X_w = 170 + TCP_BACK`（原 25 → 195 mm 已在 `[185, 235]` 窗口内，改为 35 → 205 mm 正中名义），侧向横移方向 `+Y` 即掌法线 `−x_h`。
2. **`ctrl_hold.py`（100 Hz 推流保持器）、`hold_cmd.py`、PC2 上的 `hand_ctl.py`（md5 `f5def6ce`）三者都可以原样复用、零改动**；`rt/upper/cmd` 继续只由 `ctrl_hold.py` 单源推流，`rt/hands/cmd` 由执行器经 `HandCommander` 独立发送，互不干扰。
3. **真正要改的是 6 件事**：
   - 抓取高度从原公式（约桌面 +61…70 mm，落在窗口边缘偏低）改为**腕轴离桌 85 mm**（窗口 65–105 mm）；
   - **在目标高度 85 mm 直接侧向叉入 100 mm**（取消原来的"先高 30 mm 横移到瓶旁再竖直下降"）；
   - **手臂开始运动之前**先把右手预置到 `pinch_ready = [140, 140, 140, 140, 53.6, 90]`（拇指先全对掌 90°）；
   - 抓握后必须过关卡（`res["ok"]` 且 `res["trapped"]` 且 ≥2 根手指提前停住），**没夹到绝不抬**；夹住后开启 **20 Hz 手指令 keepalive**，短抬和转运每段结束核对"接触手指仍被瓶挡着"；
   - 投放高度守住下限 **TCP 离桌 ≥ 150 mm（建议 170–185 mm，严禁 < 138 mm）**，全程不翻腕；松手前**先停 keepalive**，撤退前必须核对 `cmder.last_release["stuck"]` 为空；
   - **不要走旧版 `run_min_loop.py`**（它绕过保持器直写臂指令，且缺 `table_box` / 侧入 / `trapped` / 投放高度下限 / `stuck` 检查），改用"规划（Atom 环境产出 `task_plan.json`）→ 一次性编排执行（`calib_clean/.venv` 自动过关卡）"双进程方案。

---

## 1. 铁律与红线（继续有效，任何接入不得突破）

| 铁律 | 含义与落地要求 |
|---|---|
| **软件绝不切状态机** | 不调用 `SetFsmId` / `robot_ctl.py fsm`；进出调试态一律由现场 F710 手柄完成（`LB+A` 阻尼、`LT+RT` 调试） |
| **只控上肢与灵巧手，严禁碰下肢** | 绝不加 `--include-lift`，绝不写 `rt/lower/cmd`。本机 1120 RC 固件进入 `FSM=2` 后 PC1 会自动给升降上使能（`3/3`、抱闸松开由 PC1 伺服托举），这是固件既定行为；保持器允许 `alarms=["lift"]`，其它任何告警立即中止 |
| **单源推流** | `rt/upper/cmd` 全程只能由唯一的 `ctrl_hold.py` 100 Hz 推流；臂段只能经 `/tmp/atom_ctrl_hold.cmd` 提交，绝不允许第二个进程同时写 `rt/upper/cmd` |
| **单位一致** | `rt/upper/cmd` 与状态为弧度；`/tmp/atom_ctrl_hold.cmd` 与 `task_plan.json` 臂关节为**度**（保持器内部 `×π/180`）；`hand_ctl.py` 外部接口为**度**（数值越小越闭合，内部转弧度写 `rt/hands/cmd`） |
| **持瓶失败不自动退、不断力** | 空手失败时保持器原地 HOLD（可选自动回撤）；**一旦判定手里有瓶，任何环节失败都不得自动退回、也不得在人工托住瓶前撤掉夹持指令** |

---

## 2. 坐标系映射与几何核对

### 2.1 抓取调研系（W / H）↔ 臂侧 TCP / 基座系

依据 `work/o6_model_data/atom_official.urdf`（`R_base_link_joint`）、`work/grasp_sim/o6grasp.py`、`atom_sorting/atom_skill/kinematics.py`、`atom_sorting/config/robot_config.yaml`：

- URDF 中 `R_hand_base_link`（H 系）相对 `right_wrist_yaw_link`（W 系）：
  - 原点偏移：`(+52, 0, 0) mm`
  - 姿态 `rpy = (π, 0, −π/2)` → 坐标轴关系：`X_h = −Y_W`、`Y_h = −X_W`、`Z_h = −Z_W`
- 臂侧配置文件 `robot_config.yaml` 的右臂 TCP 偏置：
  - `end_effector.tcp_offset.right_arm`: `xyz = (+170, +35, 0) mm`，`rpy = (0, 0, 0)`
  - 注：配置文件 `end_effector.type` 写的是 `oy_rohand`（不是 Linker O6），因此 `170 / 35` 不是专门为 O6 标的，但恰好满足下述对齐关系。
- 当右臂姿态为 `[rx, ry, rz] = [0, 0, 0]`（基座系中腕 X 朝前 `+X`、腕 Y 朝左 `+Y`、腕 Z 朝上 `+Z`，即食指在上、小指在下、掌心朝左）：

| 抓取调研量（W 系定义） | 与臂侧基座系 / TCP 的精确关系 | 调研窗口（实测真瓶 §3.5） | 现行 `plan_trial.py` | 接入目标（`plan_task.py`） |
|---|---|---|---|---|
| `X_w`（瓶轴沿手指方向距腕轴） | `bx − wrist_x = 170 + (bx − TCP_x) = 170 + TCP_BACK` | **185–235 mm**，名义 **205** | `TCP_BACK=25 → 195`（在窗内） | **`TCP_BACK=35 → 205`**（正中名义） |
| `Y_w`（瓶轴在掌平面前距离） | `by − wrist_y = 35 + (by − TCP_y)` | **25–55 mm**（最宽 65），名义 **35** | `TCP_y = by → 35`（吻合） | **`TCP_y = by → 35`**（不变） |
| `zt`（腕轴离桌面高度） | `wrist_z − table_z = TCP_z − table_z` | **65–105 mm**，名义 **85** | `0.45*(z_high−tz)+20 ≈ 61~70`（**偏低/不稳定**） | **`tz_at(gx, gy) + 85`**（固定以桌面为基准） |
| 进入方向 | 沿 `−x_h = +Y_W = +Y_base`（掌法线）侧向平移 100 mm | 必须侧向，前向 0/392 | `by−100 → by`，但抬高了 `+30` 再降 | **`pre [bx−35, by−100, tz+85]` → `grasp [bx−35, by, tz+85]`**，取消 descend |
| 手姿态 | `Z_h` 竖直向下（腕 Z 竖直向上），手指水平 `⊥` 进入方向 | 必须水平侧入 | `[0,0,0]`（吻合） | 抓前两段强制 `[0,0,0]`（不退回 pos_only） |

**抓取位复核公式**（`plan_task.py:496-504` 已内置硬拦）：直接用 `kin.fk_arm_se3(..., use_tcp=False)` 取腕轴位置 `wpos`，校验 `Xw = bx − wpos[0] ∈ [185, 235]`、`Yw = by − wpos[1] ∈ [25, 55]`、`zt = wpos[2] − tz_at(wpos[0], wpos[1]) ∈ [65, 105]`，超出直接阻断规划。

> **关于原 `plan_trial.py` 里"descend 被手部净空拦住"的说明**：上次 `plan_trial.py` 里 `gz ≈ tz + 65`，减 `HAND_DROP_MM = 50` 后手底仅剩 15 mm < `TABLE_MARGIN = 25` 所以被拦。改到 `zt = 85 mm` 后，即使按最保守的 `HAND_DROP_MM = 50 mm` 算，净空也有 `85 − 50 = 35 mm ≥ 25 mm`（实际 O6 小指侧下探仅 `36–38 mm`，真实净空约 `47–49 mm`），**在 `zt = 85` 直接侧入同时满足抓取窗口与桌面安全余量**。

### 2.2 放置几何与释放高度（对接 `grasp_action_handover.md` 22:26 新增 §3.6）

抓取在 `zt = 85 mm`、真瓶高约 `165 mm`（直径上瓶身 60–66 mm、下瓶身 50–54 mm）时，持瓶各部位相对 TCP 的高度：

- 瓶底：`TCP_z − 85 mm`；瓶顶：`TCP_z + 80 mm`
- 手最低点（小指侧）：实测/模型约 `TCP_z − 38 mm`（规划器包络保守用 `−50 mm`）
- 手基座后端：在 TCP 后方 `118 mm`（沿 x 方向整只手长约 `240 mm`）
- 篮沿：规划器投影估算桌面上方约 `100 mm`（`plan_task.py` 同时从 `CollisionVolume` 高程图采样篮周 60–200 mm 中位数 `rim_h`，默认兜底 110 mm）

| TCP 离桌高度 | 瓶底相对篮沿（按篮沿 100 mm） | 手最低点相对篮沿 | 评价（`grasp_action_handover.md` §3.6） |
|---|---|---|---|
| `< 138 mm` | 深入篮内 | 低于篮沿 | **严禁**：手基座后端会撞近侧篮沿 |
| `150 mm` | `−35 mm`（落距 ~60 mm） | `+12 mm` | **硬下限**（实测篮沿若高于 100 mm，下限按 `rim_h + 50 mm` 同步上移） |
| **`170–185 mm`** | **`−15 ~ 0 mm`（落距 80–95 mm）** | **`+32 ~ +47 mm`** | **推荐区间**：余量舒服、瓶落差可控、IK 易达 |
| `225 mm`（草稿初值） | `+40 mm`（落距 ~140 mm） | `+87 mm` | 偏保守，落差偏大且在远端可能挤占 IK 空间 |

- **姿态约束**：夹住后从 `lift_short` → `transit_high` → `hover` 全程不翻腕（航点手 Z 轴偏离竖直 ≤ 10°，路径中段 ≤ 15°），防止瓶身倾倒或甩偏。
- **XY 对准**：瓶轴在手里相对 TCP 靠前约 `7–35 mm`（抓取推进时会被朝腕推近一点），篮子前后余量约 `±90 mm`，TCP 对准 `(cx − 25, cy)` 或 `(cx − 35, cy)` 均在安全余量内。

---

## 3. 与当前方案的兼容性及改动清单

### 3.1 零改动复用件（直接兼容）

| 组件 | 位置与版本 | 兼容性结论 |
|---|---|---|
| 保持器 `ctrl_hold.py` | 工作区 `work/ctrl_1920/ctrl_hold.py`（md5 `54b87da4`）及 PC2 线上同版 | **零改动**。运行中指令协议（`/tmp/atom_ctrl_hold.cmd`、`axes`/`expect_now_deg`/`dur_s`、`/tmp/atom_ctrl_hold.json`）、`MOVE_SETTLE_DEG=5.0`、`MOVE_EXPECT_TOL_DEG=5.0`、`MOVE_MAX_STEP_DEG=100`、`MOVE_PEAK_DEG_S=3.0`、`--takeover`/`--lock-ref` 全部原样兼容 |
| 指令客户端 `hold_cmd.py` | 工作区 `work/ctrl_1920/hold_cmd.py`（md5 `8f1dfdf1`）及 PC2 线上同版 | **零改动**。`task_run.py` 直接 import 其 `paths` / `read_state` / `write_cmd` / `wait_result`（注：`hold_cmd.py:26` 会 `import ctrl_hold`，而 `ctrl_hold.py` 顶层只依赖标准库 + `numpy`，可在 `calib_clean/.venv` 下导入；上机 Step 0 仍需跑一行 import 验证） |
| 灵巧手驱动 `hand_ctl.py` | PC2 `~/atom_calib_clean/atom_skill/tools/hand_ctl.py`（md5 `f5def6ce`，与工作区 `atom_skill/tools/hand_ctl.py` 一致） | **零改动**。已具备 `PRESETS["pinch_ready"]`、`GRASP_PROFILES["pinch"]`（四指 75°、拇指下压 38°）、`grasp_sequence`（返回 `ok`/`finger_contact`/`thumb_contact`/`trapped`/`steps`）、`release_sequence`（新增 `cmder.last_release["stuck"]` 检查） |
| 开机 / 进调试 / 头部观察位 SOP | `docs/operation_and_safety_sop.md`（22:20 版） | **零改动**。保持器已在 `HOLD`、头已在观察位即可直接规划并执行 |

### 3.2 相对 `plan_trial.py` 的改动（收口在新文件 `plan_task.py`）

保留 `plan_trial.py` 原样不动作为纯臂试跑回退；新规划器 `plan_task.py` 在其基础上做 6 项增量变化：

| 项 | `plan_trial.py`（现行试跑） | `plan_task.py`（完整任务） | 原因 |
|---|---|---|---|
| 抓取高度 | `tz + 0.45*(z_high−tz) + 20`（依赖被截断的瓶顶高度，偏低） | 固定 **`tz_at(gx, gy) + 85`**（可 `--zt` 调） | 脱离瓶顶截断误差，正中 pinch 窗口 `[65, 105]`，桌面净空 35–48 mm |
| 侧向进入 | `pre` / `approach_side` 抬高 `+30 mm`，再多一段 `descend` | 取消 `SIDE_LIFT` 与 `descend`，在 `tz + 85` 直接 `pre → grasp` | 符合 pinch 侧向叉入要求；同时避开原 `descend` 低净空问题 |
| 沿手指偏移 `TCP_BACK` | `25 mm`（`X_w = 195`） | `35 mm`（`X_w = 205`，可 `--xw` 调） | 正中实测真瓶窗口 `[185, 235]` |
| 大行程拆段 | 单段直接出（最大可超 60°） | `split_path()` 沿同一 smoothstep 曲线按单关节 `≤ 60°` 自动拆子段 | 给保持器留足余量（远低于 100° 上限），且可按段记录回撤点 |
| 持瓶包络与姿态 | 无（只做到空手 `approach_side`） | 持瓶段加瓶身三圈保守包络（`HOLD_R = 73 mm`，`z = −85/−42.5/0/+80`）+ 手 Z 轴竖直度检查（航点 ≤10°、路径 ≤15°） | 防持瓶刮桌、撞篮壁或把瓶翻倒 |
| 投放与回程 | 无 | 篮内贴桌面采样 → 选中心可达落点 → `short→transit_high(300)→hover` → 松手 → `hover→retreat→transit→lift_vert→home`，全段 60 点复查 | 一次规划覆盖全流程，写出 `kind:"task"` 的 `task_plan.json` |

### 3.3 为什么不走 `run_min_loop.py`

抓取调研会话顺手更新了 `~/atom_sorting/scripts/run_min_loop.py`（md5 `c2b6e373`）的手部段，但**真机控制不要调用 `run_min_loop.py`**：
- 它自带臂下发逻辑，与 `ctrl_hold.py` 单源推流架构冲突；
- 其臂侧遗留了 4 个 P0 坑（未传 `table_box`、不执行 `approach_side`、`hand_grasp` 后不查 `trapped` 就直接抬、`plan_place` 自动下探到 90 mm 且撤退前不查 `stuck`）。

---

## 4. 完整流畅任务架构（一次跑完 + 内部自动关卡）

### 4.1 为什么分两个 Python 环境、两个脚本

| 步骤 | 脚本 | 运行环境 | 职责与边界 |
|---|---|---|---|
| 1. 离线规划 | `~/atom_ctrl/plan_task.py` | `~/miniforge3/envs/Atom/bin/python`（3.8，含 D455 / YOLO / `atom_sorting`） | 只读相机与机器人状态；做瓶/篮感知、桌面拟合、IK、持瓶/空手全路径检查；输出自包含 `task_plan.json`。**不写任何控制话题** |
| 2. 一次性执行 | `~/atom_ctrl/task_run.py` | `~/atom_calib_clean/.venv/bin/python`（3.10，含 `hand_ctl` / `ReadOnlyAtomDDS`，配 `CYCLONEDDS_URI`） | 不碰相机与 YOLO；按 `task_plan.json` 顺序编排手和臂：臂段经 `/tmp/atom_ctrl_hold.cmd` 交保持器执行，手动作经 `HandCommander` 写 `rt/hands/cmd` |

好处：两个虚拟环境零依赖冲突；规划产物可先审后跑、也可先 dry-run 预检；保持器 `ctrl_hold.py` 始终独立常驻，哪怕 `task_run.py` 异常退出，上肢依然在 100 Hz 稳态 HOLD。

### 4.2 七相位流水线与内部自动关卡

一次启动 `--go` 后全程自动推进，**每个关卡通过即自动进下一相位，不等人敲回车；任一关卡失败立即停**：

```
[0 预检(只读)]
    │ 计划 ok & 全链连续（含跨手部相位）; 保持器 HOLD/FSM=2/17/17/≥90Hz/仅允许lift告警/首段起点误差≤3°
    │ 手 FSM=2 & rt/hands/state 可读
    ▼
[1 preshape]  右手 → pinch_ready [140, 140, 140, 140, 53.6, 90]（手臂未动，拇指先全对掌）
    │ 关卡：四指/拇指屈 ±12°，拇指旋 ±8°
    ▼
[2 approach]  lift_vert → transit → pre_approach → grasp（单关节≤60°，最后 100mm 沿 +Y 在 zt=85 侧入）
    │ 关卡（每段）：DONE；ref 与目标差 ≤0.3°；实测偏差 ≤5°（兼容 ≤2.6° 重力下垂）；仍 HOLD；无新告警
    ▼
[3 grasp]     grasp_sequence("right", "pinch", speed=40, hold_s=0.5)（四指→75°，拇指下压→38°）
    │ 关卡：res["ok"] 且 res["trapped"] 且 sum(finger_contact) ≥ 2
    │   ├─ 失败 → 立即张回 pinch_ready，绝不抬，中止（空手）
    │   └─ 通过 → 记录接触手指下标，启动 20 Hz keepalive 线程持续重发夹持指令
    ▼
[4 lift_short] 竖直短抬 40 mm（持瓶包络）
    │ 关卡：臂段到位 + 仍夹着（接触手指实测均 ≥ 75° + 8° = 83°；滑出即停）
    ▼
[5 place]     short → transit_high(离桌~300mm) → hover(篮上方 TCP 170~185mm，下限≥150mm)
    │ 关卡（每段）：臂段到位 + 仍夹着
    ▼
[6 release]   先停 keepalive → release_sequence("right", speed=40, hold_s=0.4)（拇指先上摆伸开，四指再张开）
    │ 关卡：release 返回 True 且 cmder.last_release["stuck"] 为空 且 四指≥125°、拇指旋≥150°
    │   └─ 失败/stuck 非空 → 禁止撤退，停在篮上方等人工目视确认（防把篮子带翻或把瓶拖出）
    ▼
[7 retreat]   hover → retreat(transit_high) → transit → lift_vert → home（空手包络）
    │ 关卡（每段）：臂段到位
    ▼
[完成]        记录完整 JSONL 日志（含每段误差、每指早停角、耗时）
```

> **为什么需要 20 Hz 手指令 keepalive**：`hand_ctl.py` 的 `grasp_sequence` 在 `hold_s=0.5s` 后就停止向 `rt/hands/cmd` 发帧。目前**尚未在真机上验证** PC1 停止收到 `rt/hands/cmd` 后是保持最后位置还是卸力。在验证明确之前，夹住后以 20 Hz（与官方 ROS2 示例同频）持续重发 `cmder.last["target_deg"]`（每帧检查 FSM=2），并在松手前停止该线程，是最稳的兜底。

---

## 5. 本地草稿代码现状与上机前必改清单

本分支在 `work/grasp_integration/` 写了两份草稿（尚未部署到 PC2）：

- [work/grasp_integration/plan_task.py](../work/grasp_integration/plan_task.py)（673 行，md5 `b040650d`）
- [work/grasp_integration/task_run.py](../work/grasp_integration/task_run.py)（462 行，md5 `d7f32e61`）

**已做验证（仅本机 Windows，未连 PC2）**：
- `python -m py_compile plan_task.py task_run.py` 通过（Python 3.12）；
- 抽取 `task_run.py` 的 6 个纯函数关卡做了 14 项离线检查（`gate_segment` / `gate_preshape` / `gate_grasp` / `gate_holding` / `gate_released` / `check_plan_chain`），其中顺手暴露出了下方第 4 项缺陷。

### 上机部署前必须先修改的 6 处代码缺陷

> 因用户要求本分支“只写文档、不再改代码”，以下 6 处请原会话在部署到 PC2 前逐一改完并复跑编译/自检：

| 优先级 | 位置 | 现存问题 | 改法 |
|---|---|---|---|
| **P0 阻塞** | `task_run.py:361-368`（`do_release`） | **竞态**：先调 `self.hand.release()` 后调 `self.hand.keepalive_stop()`，导致松手期间 20 Hz 后台线程仍在往 `rt/hands/cmd` 发 75° 闭合指令，与释放序列打架 | 把 `self.hand.keepalive_stop()` **移到 `self.hand.release()` 之前**（第一行） |
| **P0 阻塞** | `task_run.py:361-368`（`do_release`） | **缺 `stuck` 关卡**：未检查 `grasp_action_handover.md`（22:26 版 §3.6 / §7）新增的 `cmder.last_release["stuck"]` | `release()` 返回后读取 `stuck = (self.hand.cmder.last_release or {}).get("stuck") or []`；非空直接 `self.say(False, "释放卡滞（瓶钩住手指或手蹭篮沿）：%s" % stuck)` 并中止（**不撤退**） |
| **P0 安全** | `task_run.py:404-420`（`run` 的 `stop-after` 与 `finally`） | **持瓶退出即断 keepalive**：`--stop-after pick`/`place` 返回 0 或持瓶失败 `return 3` 后立刻进 `finally` 调 `self.hand.close()` 停掉 keepalive；若 PC1 断流卸力，瓶会在脚本退出瞬间掉落 | 在 `finally` 调 `close()` 之前，若 `self.holding and self.hand.keep_error is None`，打印提示并在主线程循环等待 `input("手里有瓶，保持夹持中；请托住瓶后按回车退出（或 Ctrl+C）：")`（捕获 `EOFError`/`KeyboardInterrupt`），确认人工接手后再停 keepalive |
| **P1 缺陷** | `task_run.py:146-147`（`check_plan_chain`） | `if ph.get("hand"): prev = None` 在手部相位清零了 `prev`，导致跨过 `grasp`/`release` 时若前后臂段起点不连续不会被拦住（离线自检已复现 `chain broken: True`） | **删除 146–147 两行**（手部动作期间臂不动，臂关节链必须全程连续） |
| **P1 几何** | `plan_task.py:579-598`（投放 `z_rel`） | `z_rel = tz_c + rim_h + 85 + 30 ≈ tz_c + 225 mm` 写死且无降档，落差 ~140 mm 偏高且高处 IK 不可达时直接弃掉该落点 | 按 `grasp_action_handover.md` §3.6 改为阶梯尝试 `[max(185, rim_h + 85), max(170, rim_h + 70), max(150, rim_h + 50)]`（默认优先 `170–185 mm`，硬下限 `max(150, rim_h + 50)`、绝不低于 138 mm）；TCP x 偏移从 `cx − 35` 可微调为 `cx − 25`（对齐实测 7–35 mm） |
| **P2 健壮性** | `plan_task.py:511-516`、`task_run.py:431-432` | ① `plan_task.py` 短抬 `pos_only` 兜底分支没调 `seg_check`；② `task_run.py` `--auto-retreat` 在瓶旁直接把四指全伸直（`176.7°`）且拇指上翘（`165°`），可能扫倒瓶 | ① 短抬兜底改调 `choose(..., pos_only=True, hand_check=True, holding=True)`；② 自动回撤先保持 `pinch_ready` 退完 `pre->grasp` 离开瓶身，再回到全开手型 |

---

## 6. 给原会话的渐进式上机流程

> 前置条件（沿用 `operation_and_safety_sop.md`）：保持器 `ctrl_hold.py` 已在 `HOLD`（`FSM=2`、上肢 `17/17`、`rate ≥ 90Hz`、无 `lift` 以外告警）、头部已在观察位、桌面目标瓶与红篮在视野内。现场始终备好 F710 手柄（随时 `LB+A`）和物理急停。

### Step 0：部署修改件 + 只读/空手核查（不动臂，约 5 分钟）

1. 原会话按 §5 修改完 6 处缺陷，再做本地 `py_compile` + 纯函数单测（确认 `chain broken` 返回 `False`、`stuck` 非空被拦、`keepalive_stop` 在 `release` 之前）；
2. 推送到 PC2 `~/atom_ctrl/`（不覆盖 `ctrl_hold.py` / `hold_cmd.py` / `plan_trial.py`）；
3. 在 PC2 上用 `calib_clean/.venv` 跑两行只读检查：
   ```bash
   cd ~/atom_calib_clean && export CYCLONEDDS_URI=file://$PWD/config/cyclonedds.xml
   PY=~/atom_calib_clean/.venv/bin/python
   PYTHONPATH=~/atom_ctrl $PY -c "import hold_cmd, task_run; print('import OK')"
   $PY -m atom_skill.tools.hand_ctl status                         # 确认 FSM=2、右手 6 通道有合理读数
   ```
4. **空手手部实测**（手前方留 ≥12 cm 空间）：
   ```bash
   $PY -m atom_skill.tools.hand_ctl pose --hand right --preset pinch_ready --apply --log ~/calib_runs/hand_ctl_logs
   # 顺手观察 10 秒：hand_ctl 退出后，手指/拇指是否保持在 pinch_ready 不松（确认 PC1 断流保持行为）
   $PY -m atom_skill.tools.hand_ctl release --hand right --apply
   ```
   - （可选，强烈建议，约 5 分钟）：按 `grasp_action_handover.md` §6 第 3 步做空手 `102°` 和 `75°` 拍照，把 DDS→真实弯曲比例 `kf` 定下来。

### Step 1：纯规划 + dry-run（不动臂、不动手）

```bash
# 1) 规划（Atom 环境；首次可用 --capture-dir 复用之前采好的帧先离线验一遍，再跑实时）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --out ~/atom_ctrl/plans/task_01
# 核对终端：
#   - 抓取位复核：X_w ∈ [185,235]、Y_w ∈ [25,55]、zt ∈ [65,105] → OK
#   - 投放落点：篮沿高 rim_h 合理、释放时 TCP 离桌 ≥150 mm（建议 170~185 mm）
#   - [7] 全段 60 点复查：全部 OK，task_plan.json ok=true

# 2) 执行器 dry-run（calib_clean venv，不加 --go，只预检）
cd ~/atom_calib_clean && export CYCLONEDDS_URI=file://$PWD/config/cyclonedds.xml
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py \
  --plan ~/atom_ctrl/plans/task_01/task_plan.json
# 确认 GATE-PASS 全绿、无报错
```

### Step 2：首次真抓试跑（抓到 + 短抬 40 mm 即停，看瓶稳不稳）

```bash
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py \
  --plan ~/atom_ctrl/plans/task_01/task_plan.json --go --stop-after pick
```

- 预期一次顺畅连跑：`pinch_ready` → 进场侧入 → `pinch` 闭合 → 短抬 40 mm → 停在半空保持夹持，等待人工托瓶确认。
- **务必记下日志中的 `GRASP` 四指实测早停角度**（预期小指/无名指早停 ≥30°，四指至少 2 根 `contact=True`）。
- 若未夹到，执行器自动张回 `pinch_ready` 并中止、不会抬起；按 §7 调整后重来。

### Step 3（可选）：投放悬停核对（不松手）

```bash
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py \
  --plan ~/atom_ctrl/plans/task_02/task_plan.json --go --stop-after place
```

- 目视核对：悬停在红篮正上方时瓶底在篮口内投影是否居中、手基座与篮沿净空是否充足、瓶身是否竖直不滑。

### Step 4：一次完整流畅闭环（目标形态）

```bash
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py \
  --plan ~/atom_ctrl/plans/task_03/task_plan.json --go
```

- 一气呵成完成：预置 → 进场 → 侧入抓握 → 短抬验稳 → 高位转运 → 篮上悬停 → 停 keepalive 并松手 → 查 `stuck` 为空 → 自动回位。
- 按 `speed=3°/s`（保持器现行峰值上限 `MOVE_PEAK_DEG_S=3.0`），单瓶全程约 60–90 秒；首轮全通后再评估是否适度提高 `MOVE_PEAK_DEG_S`（如 5–8°/s）以进一步提速。

---

## 7. 已知风险与现场排障速查

### 7.1 尚未在真机验证的关键风险

| 风险 | 当前不确定度 | 现场应对 |
|---|---|---|
| **DDS→真实弯曲角度比例未测**（`grasp_action_handover.md` §3.2） | M1–M5 跨度 `kf=0.50~0.75`；75° 是唯一全假设通过的档位 | Step 0 可拍照实测，或直接从 Step 2 日志读四指早停量反推 |
| **PC1 断 `rt/hands/cmd` 后手是否卸力** | 未实测 | Step 0 空手摆 `pinch_ready` 停发后观察 10 秒；执行器内建 20 Hz keepalive 兜底 |
| **TCP 偏置原按 `oy_rohand` 填写** | `(+170, +35, 0)` 与 O6 真机可能存在几毫米~十几毫米系统误差 | Step 2 观察进场时瓶相对掌心和指根的实际落位，通过 `--xw` 或调整 `Y_w` 偏置微调 |
| **头相机下沿截断瓶底** | 之前视角下瓶靠近图底，原瓶高拟合偏短 | `plan_task.py` 抓取高度已改为以桌面拟合面为基准（`tz + 85`），不再依赖瓶顶高度 |
| **篮沿高度 100 mm / 篮尺寸 420×250 为估算** | 决定投放释放高度下限与居中余量 | `plan_task.py` 从 `CollisionVolume` 实采篮周 `rim_h`；Step 1 核对打印值，Step 3 目视确认 |
| **`hand_ctl status` 左右手 12 通道读数相同** | `grasp_action_handover.md` §7 P1（原因未查） | `layout="right-first"` 通道 `0..5` 为右手，Step 0 动右手时确认 `0..5` 变化正常即可 |
| **调试态升降 `3/3` 且每次回阻尼下沉 3–4 mm** | 已实测明确（SOP §3.4） | 连续试跑期间保持在调试态，减少反复进出；若累计高度过低按 SOP §3.3 用手柄调回 |

### 7.2 现场现象排障速查

| 现场现象 | 最可能原因 | 处置 |
|---|---|---|
| 侧入时瓶被推倒或推远超过 60 mm | 实际 `X_w` 或 `Y_w` 偏出窗口（TCP 偏置误差） | 一次只调一个方向：`--xw` 以 `±10 mm` 步进（窗口 185–235），或检查 `pre_approach` 高度与掌心对齐 |
| `grasp` 报 `trapped=False`（四指全走到 75° 无早停） | 瓶没进入虎口（手偏高/偏外，或侧入把瓶推跑） | **不要抬**；核对进场停位照片和 `X_w`/`Y_w`/`zt` |
| `lift_short` 触发 `gate_holding` 失败（瓶滑出） | 拇指下压力不足或抓在细处 | 按 `grasp_action_handover.md` §6 第 7 步，先把拇指下压从 `38°` 试到 `30°`（不加深四指），并核实腕高确实在 85 mm（最粗瓶身 60–115 mm） |
| `release` 触发 `stuck` 非空或未张开 | 瓶钩在手指上，或手背/腕座蹭到篮沿 | **严禁撤退**；人工目视确认并协助取下/扶稳后再手动退回，下轮调高释放高度 |
| `plan_task.py` 报某段路径检查 FAIL | 桌上其它物体/篮沿挡路，或转运/释放高度 IK 边界 | 看终端打印的"最差点 / 障碍最差点"，先检查桌面杂物，再微调 `--transit-dz` 或释放高度档位 |
| `task_run.py` 报保持器拒绝（`REJECTED` / 起点偏差） | 上次中止后臂位置变了但没重新规划，或 `dur_s` 短于保持器 3°/s 上限 | 重新跑 `plan_task.py` 生成新计划，并确保 `--speed` ≤ `ctrl_hold.py` 的 `MOVE_PEAK_DEG_S` |

---

## 8. 文件与校验和索引

### 工作区（`<团队工作区>\`）

| 路径 | MD5 | 本分支状态 | 说明 |
|---|---|---|---|
| `docs/grasp_integration_handover.md` | — | **新增（本文档）** | 抓取接入与流畅任务交接文档 |
| `work/grasp_integration/plan_task.py` | `b040650d` | **新增草稿** | 完整任务离线规划器（Atom 环境）；上机前需改 §5 第 5、6 项 |
| `work/grasp_integration/task_run.py` | `d7f32e61` | **新增草稿** | 一次性流畅执行器（`calib_clean/.venv`）；上机前需改 §5 第 1–4、6 项 |
| `work/grasp_integration/ref/*` | — | 只读拷贝 | 从 PC2 只读拉取的 `task_planner.py` / `collision_volume.py` / `cyclonedds.xml` 参考副本 |
| `docs/grasp_action_handover.md` | — | 只读引用 | 抓取调研交接文档（22:26 版，含 §3.6 放置与 `stuck` 检查） |
| `docs/operation_and_safety_sop.md` | — | 只读引用 | 安全作业 SOP（22:20 版） |
| `atom_skill/tools/hand_ctl.py` | `f5def6ce` | 未动 | 与 PC2 `~/atom_calib_clean/atom_skill/tools/hand_ctl.py` 一致 |
| `work/ctrl_1920/ctrl_hold.py` | `54b87da4` | **未动** | 原会话保持器 |
| `work/ctrl_1920/hold_cmd.py` | `8f1dfdf1` | **未动** | 原会话指令客户端 |
| `work/ctrl_1920/plan_trial.py` | `05cf1e89` | **未动** | 原会话 4 段试跑规划器 |

### PC2（`dobot-pc2` / `192.168.8.13`）

- 本分支**未向 PC2 写入任何文件、未启停任何进程、未发送任何 DDS/RPC 指令**。
- 线上 `~/atom_calib_clean/atom_skill/tools/hand_ctl.py`（md5 `f5def6ce`）已由抓取调研会话就位；`~/atom_ctrl/` 仍完全保持原会话状态。
