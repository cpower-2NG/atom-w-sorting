# 交接：提速 + 虎口抓（2026-12-04 下午版）

> 给接手的会话/同事：按 **A → B → C** 三阶段做，**每阶段只改一个变量**。
> A、B 不碰保持器、不切状态机；C 需要现场用**手柄**操作。
> 所有命令在 PC2 上执行，路径与解释器已按 PC2 现状写好。

---

## 0. 起点状态（做之前先核对）

| 项 | 值 |
|---|---|
| 机器 | 可正常运行，单瓶"抓→抬→投→回"已成功过若干次 |
| 现场遗留问题 | ① 抓取是**指尖捏**、不是虎口握，不稳 ② 抖动变大（疑电机磨损），`MOVE_SETTLE_DEG` 已 5→8 |
| PC2 `~/atom_ctrl` | `ctrl_hold.py 0aba1948`、`hold_cmd.py 8f1dfdf1`、`plan_task.py d879e9ae`、`task_run.py b4810a44` |
| 本地源（唯一可信） | `work/ctrl_1920/ctrl_hold.py`、`work/grasp_integration/*.py` |
| 本地快照（回滚用） | `work/grasp_integration/_snapshot_v1/`（13:13 版）、`_pc2_1348/`（PC2 14:05 版） |

**PC2 上那份 `plan_task/task_run` 是坏的**：偏置会被"轴心点云修正"覆盖、排除圈会跟着偏置跑。这就是上次"像旧代码"的原因。本地已修。

---

## 1. 这次改了什么

| 类型 | 内容 | 目的 |
|---|---|---|
| 修 | 偏置改到"轴心修正之后"应用 | 偏置不再被覆盖 |
| 修 | 排除圈固定在**真实瓶轴**，不跟偏置走 | 大偏置不再把目标瓶当障碍 |
| 新 | `--grasp-offset dx,dy[,dz]`（+dx = 手往前多走 = 瓶靠掌根） | 虎口握 |
| 新 | **短抬回带**：抓深后短抬点退回名义位 | 抓得深也能投放（否则臂展不够） |
| 新 | 速度两档：`fine 6` / `transit 12`（硬上限 15） | 提速 |
| 新 | 保持器档位不匹配时**自动降速重试**（6→3→1.5） | 新计划能在旧保持器上跑，不会被整段拒收 |
| 新 | `sort_loop.py`（多瓶循环）、`measure_grasp_offset.py`（一点法测偏置） | 连续作业 / 现场标偏置 |
| 保留 | 另一会话的 `release_stuck_is_false_alarm`、8° 静止阈值 | 未改动 |

离线自检：保持器 66/66、执行器 89/89、新功能 53/53、循环 7/7。
同场景同时长对比：**旧 240 s → 新 81 s**（6/12°/s + 偏置 30,20）。

---

## 2. 阶段 A：只换计划侧（不碰保持器，速度仍 3）

### A1 部署（在 Windows 开发机）

```bash
cd <工作区根>
bash work/grasp_integration/deploy_to_pc2.sh
```

预期：6 个文件 md5 一致 → 双环境 compile OK → 远程 `89/89` + 两个附加自检 `[OK]`。
失败就别往下走，先看报错。

### A2 规划（在 PC2，Atom 环境）

**先不要提速**，显式写 `--speed 3`（新默认是 6）：

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --out ~/atom_ctrl/plans/task_$(date +%H%M%S) \
  --speed 3
```

### A3 审查

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_review.py <上面输出目录>/task_plan.json
```

必须看到：`ok=True`、16 段、`速度分档` 那行**不出现**（因为没开 transit）。

### A4 上机（分段，别一把梭）

```bash
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py \
  --plan <dir>/task_plan.json --go --stop-after insert
```

到 `[insert]` 检查点会停住等人。此时**先目视**：手指是在瓶身两侧、还是只搭在瓶口/指尖。
`touch /tmp/atom_task_continue` 继续；`touch /tmp/atom_task_abort` 中止。

日志里该有 `HAND-PREGATE ok=True`（新增的手型前提闸）。

---

## 3. 阶段 B：虎口抓（还是速度 3）

> **2026-12-04 20:30 修正**：上一版这里写的 `--grasp-offset 30,20` 是**错的**，会让拇指撞瓶。
> 离线仿真（`work/grasp_sim/thumb_probe.py`，392 位姿那套模型的同一份）复算如下：

| 等效 X_w | 仿真结果（现行 pinch 手型） |
|---|---|
| 215 | 夹住，四指 4、拇指+掌心都接触，推瓶 9~38mm |
| 205 | 同上（现行名义值） |
| 195 | 同上 |
| 185 | 同上，推瓶 8~39mm |
| **175** | **夹不住（cls=0/1）、拇指顶住、瓶被推走 48~70mm** |
| 165 | 完全夹不住、四指 0 根接触 |

也就是说：**X 方向的安全区是 X_w 185~215，即 `--grasp-offset` 的 X 只能取 −10 ~ +20**。
再往前推不是"更进虎口"，而是**拇指当前锋把瓶子顶跑**——现场看到的拇指撞就是这个。
把 X 偏置打到 +30 等于 X_w=175，正好落进仿真里最差的那一格。

两条安全做法：

1. **X 偏置留 0~+10**（X_w 195~205），Y 偏置按需负 5~15（Y_w 越小掌面越贴，代价是推瓶量变大：Y_w=5 时推 39mm）。
2. **不要开 `--approach-yaw-deg`**。原始设计和那 392 位姿的仿真里**都没有转手腕这个维度**：只有
   `side`（沿掌法线 +Y_w）和 `front`（沿手指 +X_w）两种进入方向，且手腕全程 rpy=(0,0,0)。
   yaw 会把整只手绕 Z 转，拇指跟着转到瓶子正前方，是新增的碰撞风险。

### 3.0 拇指撞的另一个来源：下降段（现场 20:05/20:16 已修）

`--side-offset` 是相对**抓取 TCP** 量的，不是相对瓶轴：`pre_approach` 到真实瓶轴只有
`side_offset − (X_w − TCP_OFF_X) = 100 − 35 = 65mm`。手长 ~170mm，在这种距离上竖直下降，
拇指会投影到瓶盖上。现行代码已加 `--hover-offset 145`（默认开）：先在高位横移到 145mm 外，
竖直下降，再横移回原 `pre_approach`，最后才是原 100mm 侧入。**这个默认值别关。**

### B1 规划（修正后）

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --out ~/atom_ctrl/plans/grasp_$(date +%H%M%S) \
  --speed 3 --grasp-offset 10,0
```

看这几行：

```
抓取位 TCP=[...]  悬停 [...]（离抓取点 145）→ 最后 100 mm 沿 (...) 侧入 [...]
等效手系位置（真实瓶轴相对腕轴）：X_w≈195.0  Y_w≈17.0
短抬点退回名义位：抓取 TCP [...] → 短抬 TCP [...]（回带 ... mm）
```

| 数 | 目标 |
|---|---|
| 等效 `X_w` | **185~215**（低于 185 就会拇指撞瓶/推瓶） |
| 等效 `Y_w` | 5~17；越小掌面越贴，推瓶越多 |
| `悬停` 那行 | 有 `145` 且 `approach` 段里出现 `pre_hover` |

### B2 判定与调参（修正后）

| 现象 | 动作 |
|---|---|
| 拇指撞瓶盖 | 确认 `--hover-offset` 生效（145 不能关）；确认 `--approach-yaw-deg` 是 0 |
| 瓶子被顶跑 | X 偏置往回收（+20 → +10 → 0）；Y 偏置别比 −10 更负 |
| 还是指尖捏 | 只调 Y（−5~−15），**X 不要再加** |
| `[BLOCK] pre->grasp` | 偏置太大或 yaw 太陡，回 `10,0` + yaw 0 |
| `[BLOCK] 没有可达且路径安全的投放落点` | X 偏置太大把投放推出臂展，回 0 或 +10 |

**不要**用 `--xw`/`--yw` 调虎口：`--xw` 会被 185~235 窗口直接 BLOCK，`--yw` 只改横向贴靠、改不了"瓶子在手指方向上的深浅"。

### B3 想让偏置变成配置（可选）

调到满意后，把偏置写进 `calibration.yaml`，以后不用每次带参数：

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/measure_grasp_offset.py \
  --plan <dir>/task_plan.json --mode hand \
  --measured-xw <日志里 GRASP-POSE-ACTUAL 的 X_w> \
  --measured-yw <日志里 GRASP-POSE-ACTUAL 的 Y_w> \
  --write ~/atom_sorting/config/calibration.yaml
```

> 注意：`GRASP-POSE-ACTUAL` 报的是"相对补偿后目标"的值，**不能**直接反映虎口深度；要反映真实深度看规划时打印的"等效手系位置"。想省事就直接把 `--grasp-offset` 写进 `sort_loop` 的 `--plan-args`。

---

## 4. 阶段 C：换保持器提速（要用手柄）

### 4.1 需要先切阻尼吗？——**是，必须先切**

原因：`ctrl_hold` 在 FSM=2（调试态）下停推流，上肢会**立刻失去保持掉下来**。脚本里有 `[SAFETY BLOCK]` 拦着，但正确做法是先把状态机退回阻尼。

### 4.2 完整顺序（一步都别跳）

```bash
# ① 看现状（只读）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py status
```

记下 `FSM=` 和保持进程 PID。

**② 若 FSM=2 → 现场按手柄 `LB+A` 回阻尼（FSM=1）**
保持器检测到 FSM 离开 2 会**自己停推并退出**，不需要 kill。

```bash
# ③ 确认进程已经没了
pgrep -af ctrl_hold.py || echo "已无保持进程"
```

```bash
# ④ 复制新的保持器（只复制，不重启）
cd <工作区根>
WITH_HOLD=1 bash work/grasp_integration/deploy_to_pc2.sh
```

> `WITH_HOLD=1` 只是多传一个 `ctrl_hold.py`，脚本**不会**重启它。

```bash
# ⑤ 只读预检（必须全通过）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py preflight
```

```bash
# ⑥ 启动新保持器（参数与原来那次一致）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py start \
  --wait-timeout 1800 --max-drop-mm 8.0 --allow-fsm2 --accept-lift-servo --head-move-s 3.0
```

此时 FSM 还是 1，保持器以"目标=实测"推流（不产生力矩），**不会动**。

**⑦ 现场按 `LT+RT` → FSM=2（调试态）**

```bash
# ⑧ 确认到位
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py status
```

必须看到：`FSM=2`、推流 `rate_hz ≥ 90`、无报警、`lift` 只有已知告警。

```bash
# ⑨ 再规划：这次才开速度
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --out ~/atom_ctrl/plans/fast_$(date +%H%M%S) \
  --speed 6 --transit-speed 12 --grasp-offset 30,20
```

### 4.3 怎么确认新保持器生效

跑起来的日志里找：

```
[MOVE] #… 接受：轴组 right_arm  行程 max 38.4°  时长 6.5s  smooth  峰值 12.00°/s  档位 transit
```

- 有 `档位 transit` + `峰值 12.00` → 新保持器生效
- 出现 `SPEED-FALLBACK … from_deg_s=12.0 to_deg_s=6.0` → 还是旧保持器，已自动降速，**不会失败但也没提速**；回 4.2 重做

---

## 5. 多瓶循环（可选，跑通 C 之后）

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/sort_loop.py \
  --max-bottles 5 --target-cls orange_bottle \
  --plan-python ~/miniforge3/envs/Atom/bin/python \
  --exec-python ~/atom_calib_clean/.venv/bin/python \
  --plan-args "--speed 6 --transit-speed 12 --grasp-offset 10,0" \
  --exec-args "--go"
```

- 同一瓶失败 2 次 → 自动加 35mm 排除圈换下一瓶
- 连续失败 3 次 → 整体停
- 想中途停：`touch /tmp/atom_loop_abort`（下一轮开始前生效）

先空跑验证流程：`--dry-run --max-bottles 2`（执行器只预检不加 `--go`）。

---

## 6. 判据速查（日志里看什么）

| 关键字 | 含义 | 期望 |
|---|---|---|
| `HAND-PREGATE` | 进场前手型闸 | `ok=True`；出现"已复位"说明手型漂过 |
| `等效手系位置` | 真实瓶轴在手系里的位置 | `X_w≈175 / Y_w≈-3`（30,20） |
| `短抬点退回名义位` | 贪心回带生效 | 回带 30~40mm |
| `GRASP-POSE-ACTUAL` | 闭手前实测抓取位 | 与 `ref` 差 ≤5mm |
| `档位 transit` | 新保持器 + 提档生效 | 峰值 12.00 |
| `SPEED-FALLBACK` | 保持器是旧的 | 不该出现（出现 = 没提速） |
| `RELEASE-STUCK-IGNORED` | 拇指滞后但最终张开 | 正常，按已松手处理 |

---

## 7. 回滚

| 场景 | 做法 |
|---|---|
| 计划侧要退回 14:05 版 | `cp work/grasp_integration/_pc2_1348/plan_task.py work/grasp_integration/` 等，再 `bash deploy_to_pc2.sh` |
| 保持器要退回 | `cp work/grasp_integration/_snapshot_v1/ctrl_hold.py work/ctrl_1920/`，然后按 4.2 的顺序（先 LB+A）重装重启 |
| 只想慢下来 | 规划时 `--speed 3`、不传 `--transit-speed`，**不用动保持器**（新保持器对慢指令完全兼容） |

---

## 8. 已知边界（别在这上面浪费时间）

| 项 | 边界 |
|---|---|
| `--grasp-offset` X | **物理安全区 −10 ~ +20（X_w 185~215）**；超过 +25 仿真里拇指顶瓶、推走 50~70mm |
| 组合偏置 | `30,20` 能出计划但**不可用**（拇指撞）；`20,25` 还会在 `short->rise` 擦篮沿 13.9mm |
| `--approach-yaw-deg` | **建议保持 0**；这是本次新增维度，原始设计/仿真都没有。10° 能出计划但会把拇指转向瓶子 |
| 速度 | fine 6 / transit 12 是常量硬上限；`--speed >12` 规划器直接报错 |
| 抖动 | 提速会放大跟踪误差。**先看 `ARM-START`/`GATE-PASS` 的实测偏差 p90**，超过 3° 就退回 `--speed 3` |

---

## 9. 不要做的事

1. **不要在 FSM=2 下 `kill` 保持器**——会掉臂。走 4.2 的 LB+A。
2. **不要同时改两处的 `ctrl_hold.py`**——唯一源是 `work/ctrl_1920/ctrl_hold.py`，PC2 上那份是副本。
3. **不要用 `--xw` / `--yw` 调虎口**（见 3.2 末尾）。
4. **不要把 `--speed` 和 `--grasp-offset` 一起第一次上**——一次只改一个变量。
5. **不要跳过 A 阶段直接上偏置**：先确认新计划在真机上跑出来的轨迹与旧版一致（速度 3 时应当几乎无差别）。

---

## 10. 一句话

A 阶段验证"新代码没把老流程弄坏"，B 阶段验证"瓶子进了虎口"，C 阶段才提速。
三阶段都通过，再考虑多瓶循环。
