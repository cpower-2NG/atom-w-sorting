# 14 · 真机快速验证清单（2026-12-05 离线修订版）

> 用途：机器人接回来后，用**最短路径**把 12-05 这批改动逐项验证掉，任何一项不过就按第 8 节的开关回退。
> 所有命令都在 **PC2** 上执行；`PYA` = Atom 环境，`PY` = calib venv：
>
> ```bash
> PYA='~/miniforge3/envs/Atom/bin/python'
> PY='~/atom_calib_clean/.venv/bin/python'
> ```
>
> 安全前提不变：FSM 只用 F710 切；软件不切模式、不写 `rt/lower/cmd`、不给升降上使能。
> 每轮开始前确认：保持器 HOLD、FSM=2、上肢 17/17、头部在观察位、升降 0/3 LOCKED。

---

## 0. 这批改动一句话

| 改动 | 默认 | 回退开关 |
|---|---|---|
| 抓取偏置按"该臂真实世界基座系"分臂 | 读 `calibration.yaml`：右 30,15 / 左 30,-15 | `--grasp-offset 10,0` 或 `0,0` |
| 固定准备位（场景无关关节角） | `--park ready` + `--ready-pose config` | `--park hang` / `--ready-pose none` |
| 第一轮垂位→准备位 | 先 `lift_vert` 再 `prep->ready` | `--lift-skip-clear 9999`（强制旧两段式） |
| 悬停对位偏置（虎口空挡对瓶心） | 0,0（不偏） | 显式 `--hover-shift-x/y` |
| 执行器/保持器/规划器限位统一 | `sdk_limits.py` | 无（安全项，不建议回退） |
| 每段休眠 | 0.4 s（记 `ARM-SETTLE`） | `--settle-s 0.4` |
| 双臂多瓶循环 | 新增 `sort_loop_dual.py` | 继续用单臂 `sort_loop.py` |

---

## 1. 部署 + 自检（5 min）

```bash
# 开发机
bash scripts/deploy_to_pc2.sh

# PC2
ssh dobot-pc2 'bash ~/atom_ctrl/selfcheck.sh'
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run.py --hand-check"
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run.py --hand-check --arm left"
```

**通过**：部署 md5 全 OK（脚本已加 `sdk_limits.py`/`sort_loop.py`/`sort_loop_dual.py`）；自检无 FAIL；
两只手都能到 pinch_ready 并保持。

---

## 2. 单臂规划 + 审查（不动臂，2 min）

```bash
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_task_fast.py --algo fast \
  --out ~/atom_ctrl/plans/chk_r_\$(date +%H%M%S) --arm right --target-cls orange_bottle \
  --speed 8 --transit-speed 16"
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_review.py ~/atom_ctrl/plans/<刚生成的目录>/task_plan.json"
```

`plan_review` 里逐项看：

| 字段 | 期望 | 不对时 |
|---|---|---|
| `ok` | True | 看日志 `[BLOCK]` |
| `停位` / `起手` | 准备位（不回垂位）；首轮“从低位/垂位（含 lift_vert）” | `--park hang` 对比 |
| `抓取偏置` | 右 `[30,15,0]`，`calibration.yaml...` | 检查配置/`--grasp-offset` |
| 左臂计划 | `规划帧应用值 [30,15,0]`（真实 `[30,-15,0]`） | 确认左臂 y 镜像 |
| `ready_pose_used` | true | 准备位超限/路径不通会退回 |
| 悬停对位 | 只有显式 `--hover-shift-x/y` 才非 0 | — |

**通过**：右/左各规划一次都 `ok=True`，左臂段全部在左限位内。

---

## 3. 单臂低速首跑（新手第一次，10 min）

```bash
# 只到 insert 检查点，人看着
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run.py --plan ~/atom_ctrl/plans/<目录>/task_plan.json \
  --arm right --go --stop-after insert"
# 现场确认手在瓶旁、虎口/手指不被瓶盖顶住
ssh dobot-pc2 'touch /tmp/atom_task_continue'
```

**通过**：`HAND-PREGATE` ok；`MEASURE` 残余 ≤12 mm/4°；`GRASP-POSE-ACTUAL` 的 `X_w/Y_w` 在计划参考
±15/±5 mm 内；夹住后 `lift_short` 的 `HOLDING` 被挡 ≥2 指；`TASK-DONE`。

> 建议第一轮用 6/12 而不是 8/16：`--speed 6 --transit-speed 12`。确认后再 8/16。

---

## 4. 单臂多轮：不回垂位 + 周期（10 min，3 瓶）

```bash
ssh dobot-pc2 "$PYA ~/atom_ctrl/sort_loop.py --max-bottles 3 --arm right \
  --target-cls orange_bottle \
  --plan-python "$PYA" --exec-python "$PY" \
  --plan-args '--speed 8 --transit-speed 16' --exec-args '--go'"
```

**看三件事**：
1. 第 2 轮开始日志里应有 **`起步姿态已在高位`**、没有 `lift_vert`；
2. 每轮末 `回程停位：固定准备位`，不应出现 `lift_vert->home`；
3. 日志里 `ARM-SETTLE` 的 `settle_s=0.4`。

**预期**（离线口径，真机含手/关卡约 +20 s）：第 1 瓶 ~46 s 臂运动 + 关卡；第 2/3 瓶 ~31 s + 关卡。
若第 2 轮仍看到 `lift_vert`，检查停位是否被 `--ready-pose` 禁用或路径检查退回。

### 4b. 持瓶搬运提速（carry，可选）

`rise->over`（夹着瓶、高位过桌）是单段最大头；默认按 fine 8°/s。确认单瓶稳定后：

```bash
# 先 10，再 12
... --carry-speed 10
... --carry-speed 12
```

**通过**：`rise->over` 日志 `motion_class=carry`、`dur` 约 5.7 s（10）/4.8 s（12）；`HOLDING` 仍 ≥2 指被挡；
无滑瓶、无 `SPEED-FALLBACK`。**回退**：`--carry-speed 8`（默认，计划与旧版一致）。
> 保持器 carry 档硬上限 12（`MOVE_PEAK_CARRY_DEG_S`）；12 以上会拒收。

### 4c. 全段速度扫描（离线先做）

```bash
ATOM_ROOT=~/atom_sorting ATOM_SDK_CFG=~/sdk_1120_rc/1120_rc/sdk/config   $PYA ~/atom_ctrl/../bench/speed_sweep.py ~/atom_ctrl/plans/<目录>/task_plan.json
```

看“最大 TCP 加速度/手角速度”，再按 `docs/06` §2.1 的分层表决定每层上限。真机抬高时**保持器与规划器成对设置**：

```bash
ATOM_PEAK_FINE=10 ATOM_PEAK_TRANSIT=18 $PYA ~/atom_ctrl/ctrl_hold.py start ...
# 规划侧
... --speed 10 --transit-speed 18
```
不一致时执行器会 `SPEED-FALLBACK` 自动降速，不会超速；但会变慢，所以两边要一致。

### 4d. 20 s/轮配方（离线已验证，真机分级）

```bash
ATOM_PEAK_FINE=12 ATOM_PEAK_TRANSIT=20 ATOM_PEAK_CARRY=16 ATOM_PEAK_ABS=20   $PYA ~/atom_ctrl/ctrl_hold.py start ...
# 规划器
... --speed 12 --transit-speed 20 --carry-speed 16
```
稳态轮臂运动 **20.8 s**（默认 8/16 是 30.5 s）。建议真机顺序：空手 18→20，carry 12→16，贴瓶 fine 10→12；
每步看 `GRASP-POSE-ACTUAL` 的 `Y_w`（±5 mm）、`GATE-PASS` 偏差 p90、j2 报码、`HOLDING`。
任何一项变差就回退该层。

### 4e. 压低休眠（可选，确认稳定后）

```bash
... --exec-args '--go --settle-s 0.2'
```
**只压一次 0.1–0.2**，看 `ARM-SETTLE` 后紧跟的 `GATE-FAIL … 实测离目标` 是否增多；增多就回 0.4。

---

## 5. 悬停对位 40/20（验你之前的手感，5 min）

同一瓶、同一速度，只改悬停偏置，做 A/B：

```bash
# A：不偏（现状）
... --hover-shift-x 0 --hover-shift-y 0
# B：虎口空挡对瓶心（你之前的 40/20）
... --hover-shift-x 40 --hover-shift-y 20
```

**看**：`--stop-after approach`（到瓶旁）后，从瓶正上方看，B 的手部空挡（拇指与四指之间）应在瓶心上方，
而不是拇指压在瓶盖正上方；然后续跑看下降/侧入是否更准。

**注意**：这个偏置只移**悬停点**，`pre_approach` 与抓取点不动，最后 `side_offset=100` 仍是纯侧向
（日志会打 `最后 100 mm 沿 (0.00, 1.00) 侧入`）。若你的量级是反向（x=20,y=40），直接换参数试，
一次只改这一个量。左臂请按真实世界方向给 `--hover-shift-y`（规划器自动镜像）。

---

## 6. 双臂：先看模式，再决定停位（15 min）

### 6a. 只规划 + dry-run

```bash
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_dual.py --out ~/atom_ctrl/plans/dual_chk_\$(date +%H%M%S) \
  --right-offset 10,0 --left-offset 10,0 --speed 6 --transit-speed 12"
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run_dual.py --plan ~/atom_ctrl/plans/<目录>/dual_plan.json"
```

**通过**：`mode=simultaneous`（自然摆法 14–15 段成对、净空 ≥35 mm）或 `sequential` 有明确原因；
dry-run 预检通过。

### 6b. 双臂多瓶循环（先 plan-only，再 dry-run，最后 go）

```bash
# 只规划（不接保持器），看每轮能否两瓶
ssh dobot-pc2 "$PY ~/atom_ctrl/sort_loop_dual.py --max-rounds 2 \
  --plan-python "$PYA" --exec-python "$PY" --plan-only"
# dry-run（执行器只预检）
ssh dobot-pc2 "$PY ~/atom_ctrl/sort_loop_dual.py --max-rounds 2 \
  --plan-python "$PYA" --exec-python "$PY" --dry-run"
# 真执行
... --go
```

**通过**：每轮 `PLAN-OK mode=simultaneous`（或 sequential）；`simultaneous` 失败会立即停（设计如此）；
`sequential` 下右成左败只排除左瓶。默认 `--park ready`：右臂停右外侧，**第一次顺序轮必须目视**
确认不挡左臂/相机；不放心就加 `--park hang`。

> `plan_dual` 本身仍默认 `--park hang`（12-04 验证过的顺序安全行为）；只有 `sort_loop_dual` 默认 ready。

---

## 7. 左臂/限位回归（5 min）

```bash
ssh dobot-pc2 "$PYA ~/atom_ctrl/test_left_arm_pure.py --plan ~/atom_ctrl/plans/<左臂目录>/task_plan.json"
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_task_fast.py --algo fast --arm left --target-cls green_bottle ..."
```

**通过**：`每个段的目标都在左臂限位内`；`test_left_arm_pure` 全 PASS；
执行时不再出现“左肘被右肘 206.3° 放行”的隐患（日志里 `sdk_limits` 按左 13–19 检查）。

---

## 8. 回退开关速查（任何一项不对就退这一项）

| 现象 | 回退 | 说明 |
|---|---|---|
| 准备位挡相机/挡另一条臂 | `--park hang` | 回规划时的当前姿态 |
| 固定准备位超限/路径不通 | `--ready-pose none` | 退回按本次 transit 点当停位 |
| 首轮不想先 lift | 无（直接垂位→准备位会穿桌） | 这是几何结论，不是参数问题 |
| 抓取太深/推瓶 | `--grasp-offset 10,0`（右）/ `10,0`（左，真实世界） | 或 `0,0` |
| 左臂偏 | 检查 `calibration.yaml` 左臂 `30,-15`；`measure_grasp_offset --arm left_arm` 重测 | 不要直接沿用右臂值 |
| 到位置信度差 | `--settle-s 0.4` | 先别压 |
| 双臂顺序被挡 | `sort_loop_dual --park hang`；`plan_dual --park hang` | 保守 |
| 悬停对位不合适 | `--hover-shift-x 0 --hover-shift-y 0` | A/B 只改一个量 |

---

## 9. 日志采集清单（每次真机跑完拷贝）

| 日志/字段 | 位置 | 看什么 |
|---|---|---|
| `ARM-SETTLE` | `task_run_*.jsonl` | `settle_s`、`wait_s`；压休眠的依据 |
| `起步姿态已在高位` / `prep->ready` | 规划器 stdout | 第 2 轮是否跳过 lift |
| `回程停位` / `fixed ready` | 规划器 stdout | 是否固定准备位 |
| `HAND-PREGATE` / `GRASP-POSE-ACTUAL` / `HOLDING` | `task_run_*.jsonl` | 手型、Y_w、夹持 |
| `MEASURE` / `CORRECTED` | 同上 | 重力下垂与校正量 |
| `SEQ-DONE` | `task_run_dual_*.jsonl` | 顺序模式每臂 rc（循环排除依据） |
| `TASK-DONE` / `FAIL` | 同上 | 成功/失败原因 |

判定口径与 `docs/10_test_matrix.md` 一致；新增项（固定准备位、自遮挡、双臂循环）的离线证据也在那一页 §2。

---

## 10. 失败处置（保持器仍 HOLD）

- **空手失败**：`--auto-retreat` 沿来路退回；或 `hold_cmd.py` 逐段 `--reverse`；
- **持瓶失败**：不要自动退；保持夹持指令，人工托住取下瓶后 `touch /tmp/atom_task_exit`；
- **simultaneous 失败**：`sort_loop_dual` 直接停，按现场日志排查，不自动继续；
- **任何异常**：先看 `ctrl_hold.py status` 的 `phase/fsm/ref_deg/alarms`，再决定是否 LB+A。

---

## 11. 预期时间（离线臂运动，真机加手/关卡约 +20 s）

| 场景 | 旧 | 新 |
|---|---|---|
| 右臂首轮（垂位起步） | 57 s | **46 s** |
| 右臂后续轮 | 57 s | **30.5 s** |
| 左臂首轮 | 65 s | **49 s** |
| 左臂后续轮 | 65 s | **33.4 s** |
| 规划（fast） | ~9.2 s/瓶 | **~0.3 s/瓶** |
| 每段休眠 | 0.4 s×段数 | 可调，日志可查 |

> 12-04 真机 84 s/瓶 = 臂运动 57 s + 约 27 s 手/关卡；按此推算后续轮约 **58–60 s/瓶**。

---

## 12. 变更文件（部署后核对）

`runtime/atom_ctrl/`：`plan_task.py`、`fast/plan_task_impl.py`、`plan_task_cross_shift.py`、`plan_task_fast.py`、
`task_run.py`、`ctrl_hold.py`、`plan_dual.py`、`sort_loop.py`、`sort_loop_fast.py`、`sort_loop_dual.py`（新）、
`sdk_limits.py`（新）、`start_task.py`、`measure_grasp_offset.py`、`plan_review.py`、`test_left_arm_pure.py`、
`test_task_run_pure.py`；配置 `runtime/atom_sorting/config/calibration.yaml`、`robot_config.yaml`
（`ready_pose_deg`）；文档 `README.md`、`docs/04/07/10/11/12/13`、本文件；`VERSION`、`MANIFEST.md5`、
`scripts/deploy_to_pc2.sh`。
