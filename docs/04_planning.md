# 04 · 任务规划器（单臂 / 双臂 / 跨放）

## 1. 单臂规划器 `plan_task.py`

一次规划**一瓶**：抓取段 + 短抬 + 投放段 + 回位；全部路径检查通过才输出 `ok=true` 的可执行计划。

### 1.1 抓取几何（pinch）

| 量 | 名义 | 窗口 | 含义 |
|---|---|---|---|
| `zt` | 85 mm | 65–105 | 腕轴离桌高度 |
| `X_w` | 205 mm | 185–235 | 瓶轴沿手指方向距腕轴 |
| `Y_w` | 17 mm | 8–55（代码） | 瓶轴在掌平面前的距离；越小掌面越贴 |
| TCP | 腕 + (170, 35, 0) | — | 右臂；左臂镜像 (170, −35, 0) |

`grasp_offset = (dx, dy, dz)` 加在**轴心修正之后**（2026-12-05 起按"该臂的真实世界基座系"定义，左右臂分开配置）：

- `+dx`：手往瓶方向多走 → 等效 `X_w = 205 − dx`（两臂同向）；
- `+dy`：沿该臂的掌面法线压向瓶身：右臂 `+y`、左臂 `−y`（左臂写真实世界值，规划器自动镜像）。
  等效 `Y_w = 17 − dy`（右）/ `17 + dy`（左）；
- **悬停对位**（另一组参数，不是抓取偏置）：`--hover-shift-x/y` 只平移"瓶子上方的悬停点"，
  让虎口空挡（拇指与四指之间）对准瓶心，而不是拇指压在瓶盖正上方；`pre_approach` 与抓取点不动，
  最后 `side_offset=100` 仍是纯侧向。现场量级 40/20，按真实世界该臂方向给，左臂自动镜像。
- `+dz`：抬高抓取点。

来源优先级：`--grasp-offset` > `calibration.yaml` 的 `grasp_offsets.<类>.<臂>` > 无。
左臂没有专用项时按镜像借右臂 `(dx, −dy, dz)` 并在日志注明。
`calibration.yaml` 现带 12-04 单臂最稳配方：右 `30,15`、左 `30,-15`（真实世界值，规划帧等效都是 `30,15`）。
双臂同时/跨放要更浅的侧抓时，`plan_dual` 用 `10,0` 覆盖（或 `--offset-from-config` 改用配置）。

实测：`30,15` → 等效 `X_w≈175 / Y_w≈2`，多次成功；`40,20,3` 在跨放中两次表现不一致（一次滑出、一次抓空），不推荐；`50,20` 侧入路径被挡。

### 1.2 相位与航点

```
preshape  → 手 pinch_ready（四指 140°，拇指预对掌）
approach  → [lift_vert（原地抬升）] → transit（高位）→ [pre_hover → pre_hover_low] → pre_approach（瓶旁 100 mm）
insert    → 沿掌法线侧入到抓取位（执行器按实测重力下垂重解）
grasp     → 四指 75° → 拇指 38°（闸门 ≥2 指被挡才抬）
lift_short→ 竖直短抬 40 mm，并回带到名义位（深抓也能投放）
place     → short→rise（倾斜上提）→ rise→over（高位过篮）→ over→hover（下放）
release   → 先停指令人工保持 → 拇指松开 → 四指张开
retreat   → 篮上竖直升回 → transit → 准备位（--park ready，默认）| lift_vert → 初始位（--park hang）
```

### 1.2.1 准备位（park ready）与连续多轮

2026-12-05 起 `--park ready` 是默认：任务结束把臂停在 `robot_config.yaml` 的 **`ready_pose_deg`**
（场景无关的固定关节角：TCP≈(440, ±300, 桌+280)，肘 21°，手在肩下、离躯干 ~200 mm），不再回下垂位。效果：

- 结束用 `retreat->ready` **直连关节**（不跑 IK、不依赖瓶子位置），下一轮检测到高位起步就跳过 `lift_vert`；
- 第一轮从垂位起步：先 `lift_vert` 竖直离桌，再 `prep->ready` 直连到固定准备位（垂位→准备位的直接
  关节插值会扫过桌面，规划器实测 46 点穿桌，所以必须先抬离桌）；
- 离线：首轮 44.7→46 s（略慢，换固定停位），后续轮 32.5/33.4→30.5/33.4 s；规划里不再有"按本次瓶子
  位置算 transit 当停位"的 IK，停位可复现；
- 两臂都停在各自外侧固定准备位 → 不再出现"左手贴着躯干下垂"的姿态差异（旧逻辑回到现场示教的当前姿态，
  左臂示教值是全零、右臂带外张，所以看起来左右不一样）。

`--ready-pose none` 退回"按本次 transit 点当准备位"的旧行为。`--lift-skip-clear`（默认 140 mm）决定
"多高算已在准备位"；`--lift-side`（默认 50 mm）控制抬升点外让距离。
`plan_dual` 默认仍用 `hang`（12-04 验证过的顺序安全行为）；`sort_loop_dual` 默认 `ready`
（两臂停在各自外侧，顺序轮首次真机需目视确认）。

**准备位自遮挡**：臂停在桌面上方时，下一帧深度图会拍到自己（固定准备位 TCP 投影到图像 (697,318)，
仍在大图内）。规划器在建高度图后，把**起始姿态包络在 XY 上 45 mm 内**的格置 NaN（未知），
避免把"自己的手"记成 ~250 mm 障碍（起步段/回程穿障）或被篮沿扫描误当成篮壁。
只影响"表上障碍"，自碰撞仍由运动学球链独立检查；被停住的手挡住的真障碍本来也是深度盲区。
`fast/` 路径同步实现（`FC.envelope_clouds` + 同一掩码），fast 与 legacy 在带自遮挡的合成深度上仍逐位一致。

### 1.3 路径检查

每个航点枚举肘角合规（15–110°）的 IK 候选，按“离上一航点最近”排序，逐个做路径检查，取第一个通过：

- 桌面净空（手/瓶包络，`TABLE_MARGIN=25 mm`；持瓶瓶底允许 `BOTTLE_LIFT_TOL_MM=-10`）；
- 自碰撞球链（`SELF_MIN=20 mm`）；
- 障碍物（篮壁/其它瓶；目标瓶排除圈固定在真实轴心）；
- 软限位盒（右臂 x 180–620、y ≤140；左臂 y ≥−140）；
- 关节限位余量；持瓶段手 Z 轴倾斜 ≤35°（拾取段 ≤10–15°）。

任一航点无解或路径不通过 → `ok=false`，不执行。

### 1.4 左臂镜像

`--arm left` 把真实场景镜像进右臂世界跑同一套规划器，输出前再镜像回左臂世界：

- 关节 `q_right = [1,−1,−1,1,−1,1,−1]·q_left`；腰取反；位姿 `y→−y`、`rpy→(−rx,ry,−rz)`；
- 相机/点云/桌面用真实腰头位姿，只在查询和结果处镜像；
- 左臂限位按 `jointLimit.json` 下标 13–19 镜像检查；回位点夹到标称限位内 0.8°（左肘实测 89.6° > 标称 84.8°）。

## 2. 双臂规划器 `plan_dual.py`（一次观察）

### 2.1 流程

```
一次取帧（或 --capture-dir）
  ├─ 右臂 plan_task_fast/plan_task --arm right --target-cls <右类>
  └─ 左臂 plan_task_fast/plan_task --arm left  --target-cls <左类>
→ 按相位/基名配对两臂段
→ 对每对同步插值路径做双臂球链净空检查（阈值 --dual-clearance 35 mm）
→ 全过：mode=simultaneous（一条 move 同时带两臂）
→ 任一对不足：mode=sequential（右臂 task_run --go，然后左臂）
→ 单侧无解：mode=single_right / single_left
```

输出：`<out>/right/task_plan.json`、`<out>/left/task_plan.json`、`<out>/dual_plan.json`。

### 2.2 实测模式

| 摆法 | 命令要点 | 结果 |
|---|---|---|
| 自然（橙右、绿左） | `--right-offset 30,15 --left-offset 0,0 --speed 6 --transit-speed 12` | `simultaneous`，14 段成对，净空 201 mm |
| 跨放（绿右、橙左） | `--cross-place --right-offset 30,15,0 --left-offset 30,15,0 --plan-args "--hover-offset 100 --hover-shift-x -20 --hover-shift-y 40 --approach-yaw-deg -10"` | `sequential`，8 组配对，`rise->over` 净空 −22.4 mm（<35 回退） |

> 自然摆法的左臂偏置实测用 `0,0`（四指全接触，最稳）；左臂 `30,15`（旧规划帧语义）在顺序跨放中可用，
> 但同时模式未验证。2026-12-05 起偏置语义改为"该臂真实世界基座系"：`plan_dual` 左臂默认与右臂同为
> `10,0`（前推同深、Y 仍 0），旧的左 `0,0` 配方用 `--left-offset 0,0` 恢复；
> 单臂自然侧默认改用 `calibration.yaml` 的 30,15 / 30,-15（`--offset-from-config` 可让双臂也用配置）。
> `plan_dual` 默认 `--park hang`：顺序模式必须先让右臂退回垂位，才不挡左臂/相机。

### 2.3 `--cross-place` 的自动改写（务必知道）

- `--right-cls` 若是 `orange_bottle` 自动改成 `green_bottle`；`--left-cls` 若是 `green_bottle` 自动改成 `orange_bottle`。
- offset 若恰好是 `30,15` / `40,20,3` / `10,0`，会被强制改成 `10,0`；要保留 `30,15` 必须写成三段 `30,15,0`。
- 速度若恰好是默认 `8/16`，会被降到 `6/12`。
- 规划器固定为 `plan_task_cross_shift.py`（不是 fast）；跨放速度上限仍为 12。

### 2.4 跨放规划器 `plan_task_cross_shift.py`

在 `plan_task.py` 基础上增加：

1. **跨侧识别**：目标篮心在规划帧 `y > 盒上限 140` → 走跨侧分支。
2. **近沿落点**：不投篮心，取盒内近沿、离可达甜点 `(585,90)` 最近的落点。
3. **rise/over/hover 专用模板**：rise 在抓取位附近高位上提；over 在落点 + (−25,+17)、离桌 262；hover 在落点、离桌 240。
4. **VR 交叉种子**：over/hover 用 VR 实录关节姿态做 IK 种子，把 j2 肩滚从贴限位分支换到 j2≈0（余量 20–25°）。
5. **悬停平移**：`--hover-shift-x/y` 平移 `pre_approach`（配合 `--hover-offset 100` 关闭 145 绕行）；实测 `y+40, x−20` 最稳。
6. **斜插**：`--approach-yaw-deg` 绕竖直轴转手/进入方向；实测 `-10°`（CLI）配合 `30,15,0` 成功。
7. **回程幽灵排除**：空手回程从抓取位正上方过，排除目标瓶点云。
8. **瓶底闸**：hover 瓶底高出篮沿 <30 mm 换落点。

## 3. 执行器 `task_run.py`（单臂）

- 只写保持器指令文件 `/tmp/atom_ctrl_hold.cmd` 和 `rt/hands/cmd`；不写臂话题。
- 预检：保持器 HOLD/FSM=2/17/17/≥90 Hz、hips 与计划差 ≤5 mm、起点差 ≤3°、计划 arm 一致。
- `insert` 前用实测关节 FK 求重力下垂量，原地对准（≤2 次），用同一校正量重解侧入终点及后续持瓶航点。
- **分臂关节限位**（2026-12-05 修正）：运行时校正的 IK 解按 `--arm` 查 `jointLimit.json`
  13–19（左）/20–26（右）。以前固定查右臂，左臂会拿右肘 206.3° 去放行左肘（左肘标称上限 84.8°），
  或用右肩 ±90° 误拒合法左臂解。
- 关卡：到位 ≤7°（`POSE_TOL_DEG`）、保持、夹持 ≥2 指、松手最终手型；失败即停。
- 检查点：`--stop-after preshape/approach/insert/lift_short/place`；`/tmp/atom_task_continue` 继续，`/tmp/atom_task_abort` 中止，`/tmp/atom_task_exit` 持瓶失败后退出。

## 4. 双臂执行器 `task_run_dual.py`

- `simultaneous`：保持器一条 move 同时带 `left_arm/right_arm`，按配对相位 lockstep；双手同一个 `HandCommander` 同步闭合/张开。
- `sequential`：直接调用右臂 `task_run.py --go`，再左臂。
- `single_right/left`：只跑有解的一侧。
- 预检失败且尚未运动时默认回退 `sequential`（`--no-fallback` 关闭）。
- **原型边界**：没有 `task_run` 的重力下垂闭环校正；只验证过 6/12；任一段中止/手未夹住即停，不回退已运动段。

## 5. 输出 JSON 关键字段

```jsonc
{
  "kind": "task", "ok": true, "arm": "right", "offline": false,
  "created": "...", "capture_dir": "...", "pose": {...},
  "target": {"cls": "orange_bottle", "axis_xy": [x,y], "radius_mm": ...},
  "geometry": {
    "zt": 85, "x_w": 205, "y_w": 17, "side_offset": 100, "hover_offset": 145,
    "grasp_offset": [30,15,0], "grasp_offset_plan": [30,15,0], "approach_yaw_deg": 0,
    "park": "ready", "high_start": false, "lift_side": 50,
    "grasp_check": {"X_w": ..., "Y_w": ..., "zt": ...}
  },
  "phases": [{"name": "preshape", ...}, ...],
  "segments": [{"name": "lift_vert#1", "group": "right_arm",
                "q0_deg": [...], "q1_deg": [...], "dur_s": ...,
                "speed_deg_s": 16, "motion_class": "transit", ...}],
  "waypoints": {...}, "state": {"hips_height_mm": ...}, "table": {...}
}
```

`grasp_offset` 是真实世界基座系（该臂方向），`grasp_offset_plan` 是规划器实际应用值（左臂 y 已镜像）。
`waypoints_deg.park_mode/park_q` 记录本轮停位；`high_start=true` 表示本轮从准备位起步、计划里没有 `lift_vert`。

`task_run.py` 只认 `ok=true`、`offline=false`、`arm` 一致、段链完整。

## 6. 什么时候用哪个

| 任务 | 入口 |
|---|---|
| 单瓶、自然侧、要最快 | `plan_task_fast.py --algo fast` + `task_run.py` |
| 单瓶、要最保真/回退 | `plan_task.py` + `task_run.py` |
| 两瓶、自然摆法、想同时 | `plan_dual.py`（默认 fast） |
| 两瓶、交换摆法（跨放） | `plan_dual.py --cross-place` + `task_run_dual.py` |
| 多瓶连续 | `sort_loop.py --arm right|left`（逐瓶重规划；默认 fast + park ready，规划 ~0.3 s/瓶） |
| 常驻规划提速 | `plan_daemon.py` / `sort_loop_fast.py`（未上机验证） |
