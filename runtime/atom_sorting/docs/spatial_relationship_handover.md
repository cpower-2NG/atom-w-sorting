# ATOM-W 空间关系与桌面碰撞模型核查（交接）

| 项目 | 内容 |
|---|---|
| 日期 | 2026-12-03 |
| 范围 | 当前站位、同帧 `cl_measure`、80 cm 桌面、35 cm / 23 cm 实测核对 |
| 机器人 | Dobot Atom-W，PC2（192.168.8.13），FSM=1 阻尼态 |
| 关键文件 | `~/pipeline_test/cl_measure.json`、`cl_depth_m.npy`、`cl_plan.json`、`path_preapproach.json`、`natural_pose.json` |
| 文档位置 | `~/atom_sorting/docs/spatial_relationship_handover.md` |
| 图/脚本 | `~/atom_sorting/docs/spatial_review_20261203/` |

---

## 0. 一句话结论

空间关系目前是自洽的：**骨盆转轴 → 桌沿 350.1 mm；大轴承前端 → 桌沿 229.6 mm；右手 TCP（名义）→ 桌沿 280.7 mm；桌面实际高度 800 mm**。桌面箱体本身是对的，问题出在**规划器用的 `cvol tz=-56.2` 比箱体顶 `-31.3` 低 24.9 mm**，导致抓取高度 18.9 实际只高于桌面 50 mm（不是 75 mm）。建议抓取高度改为 **43.7 mm（骨盆系，桌面上 75 mm）**，手↔桌净空从 12.1 mm 提到 36.8 mm。

---

## 1. 数据源与坐标系

### 1.1 同帧数据

`cl_measure.json`（16:52 采集）：

| 字段 | 值 |
|---|---|
| `pose.waist_deg` | 0.8111° |
| `pose.head_deg` | [1.3098, 20.4487]° |
| `pose.hips_height_mm` | 503.37 |
| `ts_span_s` | 3.126 s |
| `meta.drift_deg` | 0.0 |
| `meta.stable` | true |
| 桌面 cvol 值 `table_z` | −56.2 mm（骨盆系） |
| 桌面 cvol 来源 | `cvol(原点投影)` |

机器人当前（写文档时）为 **FSM=1 阻尼态**：waist 0.51°、head [1.31, 23.27]°、右臂 [43.83, −18.66, 1.22, 32.94, −72.25, −9.62, −75.96]°、升降 q3 [−22.68, 78.28, −54.70]°。图中机器人用当前实测姿态；桌面/瓶/篮仍用 16:52 的 `cl_measure`（基座/升降未变，见下）。**若机器人被挪动或转位，必须重新采同帧数据并重做桌面箱体。**

### 1.2 坐标系

| 坐标系 | 定义 |
|---|---|
| D455 optical | +X 右、+Y 下、+Z 前 |
| `waist_pitch_Link` / `plevis_pitch_link` | 基座系；+X 前、+Y 左、+Z 上；原点为骨盆转轴中心 |
| 桌面/瓶/篮 | 全部在基座系（mm） |
| 相机外参 | `T_base_cam`（标定位姿） + `T_head_pitch_cam`（解耦） → `get_T_base_cam(waist, head_yaw, head_pitch)` |

---

## 2. 桌面高度 80 cm 的核对

### 2.1 深度 + 外参

同帧深度 + `T_base_cam` 拟合桌面，生成桌面箱体：

```
x[350.1, 1546.3]  y[-671.4, 1246.6]
z_top = -31.3     z_bottom = -534.3     （骨盆系 mm）
```

RANSAC 平面：内点率 38.8%，RMSE **4.30 mm**，相对基座 Z 倾角 **2.01°**。桌子是平的；这 2° 是机器人/相机外参的俯仰残差（外参自报旋转 2.791°），不是桌子本身斜。

### 2.2 80 cm 对齐

| 量 | 值 |
|---|---|
| 骨盆系 z=0 的 root 高度 | 502.8 mm |
| 桌面箱体顶 root 高度 | 471.4 mm |
| 轮子网格最低点（URDF） | −311.7 mm |
| 桌面高于轮底 | 783.1 mm |
| 你给的桌面实际高度 | **800 mm** |
| 由此推得实际地面 z | **−328.6 mm**（比轮底低 16.9 mm） |
| 桌面高于实际地面 | **800.2 mm** |
| 瓶底 root 高度 | 473.0 mm → 高于实际地面 **801.5 mm** |
| 同帧深度平面在瓶子处 | 467.8 mm → 高于实际地面 **796.3 mm**（比 800 低 3.7 mm，属外参残差） |

**结论：桌面箱体顶 `z_top=-31.3 mm`（骨盆系）与实际 80 cm 桌面一致；“桌面离地 783 mm”只是按轮子网格最低点算的模型值，实际地面比轮底低约 16.9 mm，所以按实际地面是 800 mm。**

---

## 3. 35 cm / 23 cm / 28 cm 三个参考点

### 3.1 数值

| 参考点 | 基座系 root x | 到桌沿距离 | 数据来源 |
|---|---|---|---|
| 骨盆转轴中心（基座原点） | 214.4 mm | **350.1 mm ≈ 35 cm** | 同帧深度 + 相机外参 |
| 大轴承最前端（`body_yaw_link` 下段，z≈687 mm） | 334.8 mm | **229.6 mm ≈ 23 cm** | URDF 网格 + 同帧深度 |
| 右手 TCP（名义，图中红点） | 283.7 mm | **280.7 mm ≈ 28 cm** | 理论 TCP `[170,35,0]` |
| 桌沿（箱体近边） | 564.4 mm | — | 深度 + 外参 |

- 35 cm 和 23 cm 差 **120.5 mm**，正好是 `body_yaw` 轴承前端相对骨盆转轴的前伸量。
- **23 cm 是“大轴承最前端”到桌沿，不是红点。** 图中红点是当前右手 TCP（名义值），到桌沿约 28 cm；它只是视觉上靠近骨盆/桌面，容易被误认为轴承。
- `body_yaw` 下段 z=680–700 mm 的最大 x 是 334.8 mm；桌沿 x=564.4 mm，差 229.6 mm。你量的 23 cm 与它差 0.4 mm。

### 3.2 参考轴说明

- 若“盆骨转轴中心”指 `plevis_pitch_link`/基座原点：**350 mm**，与你的 35 cm 吻合。
- 若量的是腰 yaw 轴（`body_yaw_joint`）：它比骨盆原点靠前约 2.8 mm（x=217.2），桌沿距离约 **347 mm**，仍接近 35 cm；不是另一个 560 mm 的概念（560 mm 是把轴承前端当成轴心的错误参考）。
- 大轴承最前端是实体表面，比转轴中心向前约 **120 mm**；所以“轴心到桌沿 35 cm、轴承表面到桌沿 23 cm”同时成立。

---

## 4. 相机外参与 TCP 标定状态

### 4.1 相机外参：已完成

`~/atom_sorting/config/calibration.yaml`：

| 字段 | 值 |
|---|---|
| `calibrated` | **true** |
| `rmse_mm` | **7.303** |
| `rot_consistency_deg` | **2.791** |
| `reproj_rmse_px` | 2.355 |
| `T_head_pitch_cam` | **存在** |
| `observation_pose` | waist 1.3847°、head [−1.2394, 28.2182]° |

**35 cm / 23 cm 里的“桌沿”来自：同帧深度 → `T_base_cam`/`T_head_pitch_cam` → 基座系 → RANSAC 桌面 → 箱体近边。不是 TCP，也不是“没有外参”。**

### 4.2 TCP：未完成

| 项目 | 状态 |
|---|---|
| `tcp_nominal.calibrated` | **false** |
| `solve-tcp` | **FAIL，RMSE 30.0 mm** |
| 右臂名义 TCP | `[170, 35, 0] mm`（腕系） |
| 左臂名义 TCP | `[170, −35, 0] mm` |
| `end_effector.type` | 仍是 `oy_rohand`（实机是 Linker Hand O6） |

**图中红点=名义 TCP；28 cm 是名义值。桌沿/轴承距离都不经过 TCP。TCP 标定仍是抓取精度的 P0，但它不是这次 35/23 cm 核查的误差来源。**

### 4.3 170 mm 的几何解释（修正上一会话的 74 mm 结论）

170 mm 是 **腕 yaw 轴 → 法兰/转接 → 掌前端** 的总距离，不是掌长，也不是指尖。O6 官方 URDF 的 hand base 在腕前 **52 mm**；掌网格沿手长方向 **141.6 mm**；指根约在腕前 **188.5 mm**；O6 总长 177 mm（从 hand base 算）→ 指尖约在腕前 **229 mm**。

| 参考 | 距腕 yaw 轴 | 说明 |
|---|---:|---|
| 腕 yaw 轴 | 0 | |
| O6 hand base (`R_base_link_joint`) | 52 mm | 官方 URDF |
| 掌中（估算） | ~120–135 mm | hand base + 掌网格一半 |
| YAML TCP | **170 mm** | 掌前端（ROH-A001 理论值） |
| Step 2 有效 TCP | 147.0 mm (x), 43.2, 25.6 | 3 次采样 z 极差 63 mm，未通过一致性 |
| 指根/掌前端 | ~188.5 mm | hand base + 136.5 |
| 指尖 | ~229 mm | hand base + 177 |
| 代码虚拟指尖 | 240 mm | TCP 170 + `FINGER_LEN=70` |

**结论：**

- 你看到的“TCP 在手掌前端（不算手指）”是对的；17 cm 是“腕轴到掌前端”，掌本身 7–10 cm，加上腕到掌根/法兰/转接约 5–7 cm，正好到 17 cm 附近。
- 上一会话说“170 mm 已接近 O6 指尖；实际指尖 = TCP + 7 mm；代码多推 74 mm”——这条结论**需要撤回**。它把 O6 的 177 mm 总长当成了从腕轴起算；实际 hand base 在腕前 52 mm，腕到指尖约 229 mm，TCP 170 mm 在指尖后约 **59 mm**。代码的 `FINGER_LEN=70` 只比实际 59 mm 长约 **11 mm**，不是 74 mm。
- 手碰桌的主因仍是竖向预算：58.2 mm 自报净空 − 30 mm 手部下坠 − 21.9 mm 桌面基准 − 17.2 mm 到位误差 ≈ **−10.9 mm**；不要把 74 mm 当成原因。
- TCP 仍然没标定：170/35/0 是 ROH-A001 理论值，`solve-tcp` FAIL 30 mm；Step 2 的 147.0/43.2/25.6 三次采样 z 极差 63 mm，不可用。170 mm 在掌前端而不是掌中；真正要标的是 O6 的**掌中/虎口抓取点**，当前名义值可能偏前 2–5 cm。`TCP_BACK=25` 对应的 grip center 在 195 mm，接近实际指根 188.5 mm；这部分比 74 mm 的结论小得多，但仍需实测。

---

## 5. 桌面箱体碰撞体积模型

### 5.1 构造

`atom_skill/guardrail.py::table_box_from_depth()`：

1. 同帧深度 RANSAC 平面，内点阈值 12 mm；
2. 内点转基座系，`z_top = 平面内点 z 中位数 + 3 mm`；
3. 取 `z_top ± 30 mm` 内的点，x/y 取 0.5/99.5 分位，外扩 20 mm；
4. `z_bottom = z_top − 500 mm`（从箱体顶算实际高约 503 mm）；
5. 返回 `(x0, x1, y0, y1, z_top, z_bottom)`。

当前箱体：

```
x[350.1, 1546.3]  y[-671.4, 1246.6]  z[-31.3, -534.3] mm
体积 1.154 m³
```

### 5.2 在护栏里的用法

- `Guardrail` 把它做成一个 **实心 hppfcl Box**，挂在 joint 0（基座）；
- 与除底盘/轮子外的所有机身连杆、O6 手代理做碰撞对；
- `policy=warn`：手/腕 ↔ 桌面 < **10 mm** 硬拦；`policy=block`：不满足 10 mm 余量就拦；
- 实心盒从桌面向下约 503 mm，专门拦“手在桌下 → 向前 → 在桌内升上来”；
- 箱体底在實際地面上方约 300 mm；底盘/轮子不参与桌面碰撞对；桌子腿/桌下空间未建模，但对上半身/手够用；
- 默认箱体（x0=250）会把自然下垂的手误判为进桌；**必须用同帧深度生成的箱体**（当前 x0=350.1）。

### 5.3 箱体本身是对的

- 35 cm（骨盆轴）和 80 cm（桌面高）都支持 `x0=350.1 / z_top=-31.3`；
- 23 cm 是**大轴承前端**到桌沿，不是箱体近边；箱体近边的参考是骨盆转轴；
- 2° 倾角被中位数吸收；箱子在瓶子处比真实桌面高约 3.7 mm，在机器人一侧更保守；瓶子中心/桌沿没有异常。

### 5.4 手代理说明

- 护栏手代理 `177 × 76.5 × 76.5 mm`；
- 76.5 mm 垂直方向是 O6 真实掌宽，桌面净空由它决定；
- 76.5 mm 水平厚度比 O6 实际 40 mm 厚保守；改成 40 mm 只会减少横向误报，**不会改善桌面净空**；
- 要改善桌面净空，正确做法是提高抓取高度（见 §6）。

---

## 6. 规划器桌面基准不一致（P0）

`cl_measure` 的 `table_z=-56.2 mm`（cvol 原点投影）比箱体顶 `-31.3 mm` 低 **24.9 mm**。后果：

| 方案 | gz（骨盆系） | 实际高于箱体顶 | 手↔桌最小距离（护栏） | 结论 |
|---|---|---|---|---|
| 当前 `closed_loop` 计划 | 18.9 | **50.3 mm**（不是 75） | **12.1 mm** | 过，但很贴 |
| 按桌面上 75 mm 修正 | **43.7** | **75.1 mm** | **36.8 mm** | 过，更安全 |
| `task_planner` 旧公式 `gz=bz+20` | ≈96–98 | ≈128–130 mm | 远 | **到瓶顶以上，错** |

- 瓶顶 z=85.4 mm（骨盆系）；`task_planner` 的 gz≈96–98 已经高于瓶顶 10–13 mm，是“没抓住/受力点不好”的直接原因之一。
- 43.7 是“箱体顶 −31.3 + 75 mm”；如果按瓶底/局部平面算，结果接近。
- 修改点：`closed_loop2.py` 的 `GRASP_ABOVE_TABLE=75` 应从 cvol tz 改为箱体顶/局部桌面；`task_planner.plan_pick` 的 `gz=bz+20` 应改为桌面相对高度；`run_min_loop` 不要再用 `ready_transition` 只看不执行。

---

## 7. 护栏路径结论（同帧）

| 路径 | 结果 | 最小距离 |
|---|---|---|
| 当前 cl 姿态 → 新 `pre_approach`（直接插值） | **BLOCK** | 右手 ↔ 桌 **−16.4 mm**（t=0.55；手从桌下升上来穿桌面） |
| 当前 → `task_planner` pre（直接插值） | BLOCK（warn 硬阈值） | 手 ↔ 桌 **+5.6 mm**（<10） |
| 新计划 `pre→approach_side→grasp→lift`（gz=18.9） | PASS | 手 ↔ 桌 **+12.1 mm** |
| 同上，gz=43.7 | PASS | 手 ↔ 桌 **+36.8 mm** |
| 已执行 `natural→wp1→wp2→wp3` | PASS | **+12.6 mm** |
| 候选安全链 A：`current→natural→wp1→wp2→new pre→side→grasp→lift`（gz=18.9） | PASS | 整体 +10.3 mm（身体），桌面段 +12.0 mm |
| 候选安全链 A（gz=43.7） | PASS | 整体 +10.3 mm（身体）；手↔桌 36.8 mm（段内最差为身体 +22.3 mm） |

**结论：新计划本身（侧向进入、合指、抬起）是过的；过不去的是“从当前下垂姿态直接去 pre_approach”这一段。组员已写的 `natural→竖直抬到 z=235→前摆` 正好是缺失的安全过渡；接到新计划前面即可。**

护栏接入缺口：

- `run_min_loop.py` / `closed_loop*.py` 目前都没有调用 `Guardrail`；
- `guardrail_check.py` 只认 `targets`/`tasks`，读不了 `cl_plan.json` 的顶层 `stages`；
- 默认“另一只手”用 `live2_pose.json`（旧姿态），应改为当前实测；
- `check_stages` 的顺序里没有 `approach_side`；
- 默认桌面箱体 x0=250 会把自然垂手误判；必须用同帧深度箱体。

---

## 8. 可视化与复现

### 8.1 图

- PC2：`~/atom_sorting/docs/spatial_review_20261203/spatial_scene_20261203.png`
- Windows 工作区副本（非 PC2）：`work/scene/body_scene_bearing2.png`
- 生成脚本：`docs/spatial_review_20261203/scripts/build_body_scene_v3.py`

图中：

- **绿点** = 骨盆转轴/基座原点；
- **黑点** = 大轴承最前端（`body_yaw_link` 下段 z≈687 mm）；
- **红点** = 当前右手 TCP（名义）；
- **橙点** = 建议抓取点 gz=43.7；
- 手部为 **Linker Hand O6**：官方掌网格 + 官方 link origin 生成的指/拇指胶囊代理；URDF 自带的旧夹爪网格（AG95）未使用。

### 8.2 复现命令

```bash
cd ~/atom_sorting

# 80cm / 箱体 / 抓取高度
~/miniforge3/envs/Atom/bin/python \
  docs/spatial_review_20261203/scripts/check_table_box_80cm.py

# 大轴承前端逐 z 带
~/miniforge3/envs/Atom/bin/python \
  docs/spatial_review_20261203/scripts/check_bearing_front3.py

# 抓取构型手↔桌精确距离
~/miniforge3/envs/Atom/bin/python \
  docs/spatial_review_20261203/scripts/check_grasp_table_clearance.py

# 护栏：当前计划 / 安全链
~/miniforge3/envs/Atom/bin/python \
  docs/spatial_review_20261203/scripts/check_cl_guardrail2.py
~/miniforge3/envs/Atom/bin/python \
  docs/spatial_review_20261203/scripts/check_candidate_segments.py
```

脚本都是只读：不使能、不下发运动指令。

---

## 9. 未决与下一步

**P0**
1. **TCP 标定**：`solve-tcp` 仍 FAIL 30 mm；名义 [170,35,0] 不可信。注意 §4.3：170 mm 是掌前端，不是指尖；上一会话的 74 mm 结论已撤回，实际指尖误差约 11 mm；但仍需重标 O6 的掌中/虎口抓取点。清单 §6 #7/#8。
2. **统一桌面基准**：`closed_loop2` / `task_planner` / `run_min_loop` 全部改用箱体顶或目标处局部桌面，不再用 cvol 原点投影；gz 改 43.7。
3. **护栏接入执行器**：`run_min_loop` 执行前 `if r["blocked"]: return 2`；过渡段先抬后摆。

**P1**
4. `guardrail_check.py` 支持 `cl_plan` 顶层 `stages`；另一只手用当前实测；`check_stages` 加 `approach_side`。
5. 每次换站位/转位重新采同帧数据，重建桌面箱体；默认箱体只对 12:27 站位有效。
6. 2° 外参/桌面残差若要进一步压，重做手眼或加桌面局部平面拟合；当前 35/23/80 cm 在 ~2 cm 内已自洽。

**P2**
7. 手代理横向厚度可从 76.5 改为 40 mm（减少身体误报）；桌面净空仍由 76.5 垂直宽度决定。
8. 放置段（篮子）仍是 `position_only` + 篮内采样，篮体几何未进护栏；不在本次空间核查范围。

---

## 10. 交接一句话

**空间三把尺先记死：骨盆轴→桌沿 350.1 mm，大轴承前端→桌沿 229.6 mm，红点/右手 TCP 名义→桌沿 280.7 mm；桌高 800 mm；箱体模型是对的，cvol tz 低 24.9 mm，抓取高度用 43.7 mm，不要再用 18.9 或 96–98。**
