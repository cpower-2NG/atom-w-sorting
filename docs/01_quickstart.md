# 01 · 快速开始 / 上机清单

> 本文是“照着做”的清单；原理见 [00_overview.md](00_overview.md)，红线见 [02_safety.md](02_safety.md)。
> 所有命令默认在 PC2 上执行；从 Windows 开发机执行时加 `ssh dobot-pc2 "..."`。

## 0. 上机前 60 秒检查

- [ ] 机器人周围（尤其双臂前方、桌沿、篮子）无人、无杂物；手不在机械臂活动范围。
- [ ] 头部被托平/扶住（阻尼态头会下垂；低垂上电会红闪限位）。
- [ ] 电量充足（低电量红灯 3 s 间隔闪烁；低于 ~20% 不要开始长任务）。
- [ ] EmbodyLink / VR 遥操作已退出：`ps -ef | grep -i teleoperateapp | grep -v grep` 为空。
- [ ] 桌面、瓶子、篮子按本次任务的摆法放好；记住“必须现场重新取帧规划”。

## 1. 部署（开发机）

```bash
cd <本仓库>
bash scripts/deploy_to_pc2.sh                 # 代码 + 基础库 + calib 包
# 首次/换机：
WITH_MODELS=1 WITH_MESHES=1 bash scripts/deploy_to_pc2.sh
# 需要拆分刚度（肩肘 800/20、腕 200/1）：
WITH_GAINS=1 bash scripts/deploy_to_pc2.sh
```

期望：每个文件 md5 一致；远程 `py_compile` 通过；`test_task_run_pure.py` 打印 `合计 91 项，通过 91，失败 0`；`test_left_arm_pure.py` 10/10；`test_new_features.py` 53/53；`sort_loop.py --selftest` 7/7。

## 2. 起保持器（FSM=1 阻尼态）

```bash
PYA=~/miniforge3/envs/Atom/bin/python
PY=~/atom_calib_clean/.venv/bin/python

# 2.1 只读基线
$PYA ~/atom_sorting/scripts/robot_ctl.py status
# 期望：FSM=1；lift(leg) enabled=0/3 mech_brake=LOCKED；各节点 errs=[]；上肢 0/17 或 17/17

# 2.2 仅上肢 17 轴上使能（升降绝不上使能）
$PYA ~/atom_sorting/scripts/robot_ctl.py enable --confirm
# 期望：腰1/1 左臂7/7 右臂7/7 头2/2；lift 仍 0/3 LOCKED；零报码

# 2.3 先起 100 Hz 推流（目标=实时实测，不产生运动）
$PYA ~/atom_ctrl/ctrl_hold.py start \
  --wait-timeout 1800 --max-drop-mm 8.0 --allow-fsm2 --accept-lift-servo --head-move-s 3.0
# 期望：PID、100 Hz、[WAIT_FSM2]，上肢 17/17，无告警
```

## 3. 手柄进调试态（只由人操作）

1. 确认手柄顶部滑块在 **X** 位、MODE 灯灭。
2. 按 **`LT+RT`**，听到语音/看到 App 显示 Debug Mode。
3. 回到 PC2 核对：

```bash
$PYA ~/atom_ctrl/ctrl_hold.py status
# 期望：FSM=2；rate_hz ≥90；上肢 17/17；lift 3/3（固件行为，PC1 托举）；只允许 lift 告警
```

> 进 FSM=2 后升降 **必然** 变成 3/3（手柄和 RPC 都一样）。保持器只监视高度：HOLD 下沉 >8 mm 告警，动作段 >5 mm 中止。**这不是故障，不要试图用软件给升降上使能。**

## 4. 空手手测（每次上机第一件事）

```bash
$PY ~/atom_ctrl/task_run.py --hand-check
$PY ~/atom_ctrl/task_run.py --hand-check --arm left
```

现场盯：动的是指定那只手；到达 pinch_ready（四指 ≈140°）；停流 10 s 内手保持（日志 `HOLD-AFTER-STREAM-STOP`）。异常就不要继续。

## 5. 单臂任务（自然侧）

### 5.1 规划

```bash
OUT=~/atom_ctrl/plans/r_$(date +%H%M%S)
$PYA ~/atom_ctrl/plan_task_fast.py --algo fast --out "$OUT" \
  --arm right --target-cls orange_bottle \
  --speed 8 --transit-speed 16 --grasp-offset 30,15

# 左臂（雪碧→蓝篮）
OUT=~/atom_ctrl/plans/l_$(date +%H%M%S)
$PYA ~/atom_ctrl/plan_task_fast.py --algo fast --out "$OUT" \
  --arm left --target-cls green_bottle \
  --speed 8 --transit-speed 16 --grasp-offset 30,15
```

### 5.2 审查

```bash
$PYA ~/atom_ctrl/plan_review.py "$OUT/task_plan.json"
```

必须看到：`ok=True`、`offline=False`、`arm` 与执行臂一致、16–18 段、抓取位 `X_w 185–235 / Y_w 8–55 / zt 65–105`、`hover 瓶底相对篮沿 ≥30`。任何 `[BLOCK]` 或 `ok=False` 都不执行。

### 5.3 dry-run（不发指令）

```bash
$PY ~/atom_ctrl/task_run.py --plan "$OUT/task_plan.json" --arm right
# 期望：预检通过（含运动学加载），未发送任何指令
```

### 5.4 分段执行（首次务必）

```bash
$PY ~/atom_ctrl/task_run.py --plan "$OUT/task_plan.json" --arm right \
  --go --stop-after insert
# 到检查点后现场看：手指在瓶身两侧？指尖离桌 1–2 cm？瓶还直立？
touch /tmp/atom_task_continue        # 继续
touch /tmp/atom_task_abort           # 中止
```

熟练后去掉 `--stop-after` 全程自动。持瓶失败时**不自动退、不卸夹持**：人工托住瓶，`touch /tmp/atom_task_exit` 再退出。

## 6. 双臂任务（一次观察）

### 6.1 同时优先（自然摆法：橙右、绿左）

```bash
OUT=~/atom_ctrl/plans/dual_$(date +%H%M%S)
$PYA ~/atom_ctrl/plan_dual.py --out "$OUT" \
  --right-offset 30,15 --left-offset 0,0 \
  --speed 6 --transit-speed 12
# 看输出：[dual] mode=simultaneous 或 sequential
$PY ~/atom_ctrl/task_run_dual.py --plan "$OUT/dual_plan.json"        # dry-run
$PY ~/atom_ctrl/task_run_dual.py --plan "$OUT/dual_plan.json" --go   # 执行
```

### 6.2 顺序跨放（交换摆法：绿右、橙左）

```bash
OUT=~/atom_ctrl/plans/cross_$(date +%H%M%S)
$PYA ~/atom_ctrl/plan_dual.py --cross-place --out "$OUT" \
  --right-offset 30,15,0 --left-offset 30,15,0 \
  --speed 6 --transit-speed 12 \
  --plan-args "--hover-offset 100 --hover-shift-x -20 --hover-shift-y 40 --approach-yaw-deg -10"
$PY ~/atom_ctrl/task_run_dual.py --plan "$OUT/dual_plan.json"        # dry-run
$PY ~/atom_ctrl/task_run_dual.py --plan "$OUT/dual_plan.json" --go
```

> `--cross-place` 会把与默认值相同的 offset（`30,15`/`40,20,3`/`10,0`）自动降为 `10,0`。要保留实测过的 `30,15`，**必须写成三段 `30,15,0`**。速度同理：默认 8/16 会被降到 6/12。

## 7. 结束 / 交还

1. 任务结束，臂回初始位，双手张开。
2. **用手托住头**（回阻尼后头会垂）。
3. 手柄 **`LB+A`** 回阻尼 FSM=1；保持器检测到 FSM 离开 2 会自动停推退出。
4. 核对：`robot_ctl.py status` → FSM=1、lift 0/3 LOCKED、零报码、高度只掉 3–4 mm。
5. 按底盘电源按钮关机（按钮弹起、灯灭）。

## 7.5 一条龙脚本（可选）

```bash
ARM=right CLS=orange_bottle bash ~/atom_ctrl/bin/run_single.sh        # 只规划+审查+dry-run
GO=1 ARM=right CLS=orange_bottle bash ~/atom_ctrl/bin/run_single.sh   # 执行到 insert 检查点
MODE=natural bash ~/atom_ctrl/bin/run_dual.sh                         # 双臂只规划+dry-run
GO=1 MODE=cross bash ~/atom_ctrl/bin/run_dual.sh                      # 跨放执行（6/12）
```

默认不执行；`GO=1` 才动。参数可用 `SPEED/TRANSIT/OFFSET/STOP_AFTER` 覆盖。

## 8. 常见偏离

| 现象 | 处理 |
|---|---|
| 保持器 `REJECTED`：实测与参考差 >8° | 不要硬发。`LB+A` → `LT+RT` 重锁参考，再继续 |
| 执行器 `GRASP-POSE-ACTUAL` 偏差 >5 mm | 臂停在瓶旁、不闭手；重新规划或现场把瓶摆正 |
| 抓握闸门 <2 指 | 不抬；检查瓶是否被推走、手型是否到位 |
| 规划 `[BLOCK]` | 不执行；按日志换目标/挪瓶/重拍；不要用 `--xw/--yw` 硬调 |
| 手/臂异常、报码 | `LB+A` 或拍物理急停；先托住头/手臂 |

详细故障字典：[11_troubleshooting.md](11_troubleshooting.md)。
