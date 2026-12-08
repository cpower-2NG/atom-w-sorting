# 交接：双手成功抓放的实际运行代码与产物（2026-12-04）

> 用途：把“右橙→红、左雪碧→蓝”两次**真机完整成功**的运行，对应到确切的代码版本、计划文件、日志和路径，交给其他人接手/复核。
> 结论：两次成功分别发生在 **15:02（右臂）** 和 **16:03（左臂）**；当时的代码版本已记录在案（md5 见 §3）。
> 后续迭代覆盖了 PC2 上的文件；**当前部署的版本是这两个成功版本的超集**，对默认行为无破坏性差异（差异逐条列在 §4）。

---

## 1. 两次成功运行（一页速查）

| 项 | 右臂成功 | 左臂成功 |
|---|---|---|
| 时间 | 2026-12-04 15:02–15:04 | 2026-12-04 16:03–16:06 |
| 目标 | 橙瓶 → 红篮 | 雪碧（绿瓶）→ 蓝篮 |
| 执行日志 | `~/atom_ctrl/logs/task_run_20261204_150248.jsonl` | `~/atom_ctrl/logs/task_run_20261204_160318.jsonl` |
| 运行时计划（实际执行段，含重力校正） | `~/atom_ctrl/logs/task_plan_rt_20261204_150333.json` | `~/atom_ctrl/logs/task_plan_rt_20261204_160547.json` |
| 规划文件 | `~/atom_ctrl/plans/run3_150038/task_plan.json` | `~/atom_ctrl/plans/left_dbg_160207/task_plan.json` |
| 结果 | `TASK-DONE`（110.7 s，含手部动作） | `TASK-DONE`（220 s，含 120 s 检查点等待） |
| 抓取位实测 | `X_w=204.0 Y_w=21.2 zt=94.9`（参考 205/17） | `X_w=205.8 Y_w=17.4 zt=96.7`（参考 205/17） |
| 抓握接触 | 拇指 + 至少 2 指（`gate_grasp` 门槛） | **四指全部接触 + 拇指**（96.9/92.6/89.5/97.8，拇指 50.7） |
| 落篮核验 | 拍照：橙瓶 `in_basket=red_basket` | 拍照：绿瓶 `in_basket=blue_basket`（同帧橙瓶在红篮） |
| 计划参数 | `ok=True`、16 段、6/12°/s、zt 85、X_w 205、Y_w 17 | 同左（左臂镜像规划，`arm=left`） |

两份 `task_plan_rt_*.json` 是执行器在真机上按实测重力下垂重解后的**实际执行段**，可以作为“当时到底发了什么关节角”的最权威记录。

---

## 2. 代码在哪里（路径）

### 2.1 PC2（运行位置）

| 文件 | 路径 | 说明 |
|---|---|---|
| 保持器 | `~/atom_ctrl/ctrl_hold.py` | 唯一写 `rt/upper/cmd`，100 Hz |
| 规划器 | `~/atom_ctrl/plan_task.py` | Atom 环境运行；`--arm right/left` |
| 执行器 | `~/atom_ctrl/task_run.py` | calib venv 运行；臂段→保持器，手→`HandCommander` |
| 手控 | `~/atom_calib_clean/atom_skill/tools/hand_ctl.py` | `HandCommander`/profile/松手顺序 |
| 自检 | `~/atom_ctrl/test_task_run_pure.py`、`test_left_arm_pure.py`、`test_new_features.py`、`sort_loop.py --selftest`、`sim_exec.py` | 部署脚本自动跑 |
| 计划/日志 | `~/atom_ctrl/plans/`、`~/atom_ctrl/logs/` | 见 §1 |

### 2.2 工作区（唯一可信源，改动从这里出发）

```
work/ctrl_1920/ctrl_hold.py            # 保持器唯一源
work/grasp_integration/plan_task.py    # 规划器
work/grasp_integration/task_run.py     # 执行器
work/grasp_integration/test_task_run_pure.py
work/grasp_integration/test_left_arm_pure.py
work/grasp_integration/sim_exec.py
work/grasp_integration/plan_review.py
work/grasp_integration/deploy_to_pc2.sh
atom_skill/tools/hand_ctl.py           # 手控（PC2 上是 ~/atom_calib_clean 下的同名副本）
```

### 2.3 部署

```bash
# 只换计划/执行/测试（不碰保持器）
bash work/grasp_integration/deploy_to_pc2.sh
# 连保持器一起复制（只复制、不重启；重启必须按 SOP 先 LB+A）
WITH_HOLD=1 bash work/grasp_integration/deploy_to_pc2.sh
```
部署脚本会校验本地/远端 md5、双环境编译、并跑全部离线自检。

---

## 3. 成功当时的确切代码版本（md5）

| 文件 | 右臂成功（15:02） | 左臂成功（16:03） |
|---|---|---|
| `plan_task.py` | `a9456504…` | `8350dfdf6266c122dd51d183b498a561` |
| `task_run.py` | `e46e0852…` | `4e736b71e239dc81cba2923bfaed4a38` |
| `ctrl_hold.py` | `36c873da…`（fine 6 / transit 12 / settle 8） | 同左 |
| `hand_ctl.py` | `9b66f984e454581220c1aa25085c1163`（先张四指、再收拇指） | 同左 |

说明：`a9456504/e46e0852/36c873da` 是 14:42 组员部署的版本，PC2 上已被后续迭代覆盖，**没有逐字节快照**；左臂成功用的 `8350dfdf/4e736b71` 也被覆盖。
但两次成功的行为路径都被 §1 的日志+运行时计划完整记录；且**当前版本是超集**（§4），默认参数下与成功版本行为一致。

当前部署版本（2026-12-04 17:20 核对，PC2 与本地一致）：

| 文件 | md5 |
|---|---|
| `plan_task.py` | `973b461c6a8c5c912c8637d7c23562f9` |
| `task_run.py` | `7aacba352bbae882f8222c0e6d802e1d` |
| `ctrl_hold.py` | `d8ba0f27413d561fbe0492ab62c44506` |
| `hand_ctl.py`（PC2 calib） | `9b66f984e454581220c1aa25085c1163` |
| `test_task_run_pure.py` | `c6d530e4300571f00388be8bbda6b03e` |
| `test_left_arm_pure.py` | `b361ff58a3568d3873de46f168b3002f` |
| `sim_exec.py` | `22dbb49fddd5c7fb445d2f434b5722eb` |
| `plan_review.py` | `1cb4a81e61a41387b44a189996616727` |

---

## 4. 成功版本 → 当前版本的差异（全部为增量/不影响默认行为）

| 文件 | 后续改动 | 对成功流程的影响 |
|---|---|---|
| `plan_task.py` | ①左臂镜像层（`--arm left`，默认 right）②左臂限位镜像 + 回位夹限位 ③短抬允许 `ELBOW_PLACE(0~110°)` ④`BOTTLE_LIFT_TOL_MM −6→−10` ⑤`--table-margin` 真正生效（默认仍 25）⑥速度上限试过 16 后已回到 12 | 默认（右臂/6-12/zt85/25mm）路径不变；③④只在原解失败时放宽候选，不会改变能通过的解 |
| `task_run.py` | ①左臂参数化（`--arm left`，默认 right 的 `IDX0=8`、`ysign=+1`）②抓取位对准后重建短抬的起点改用最后一条对准段终点 `q_after` | 右臂默认路径的指令不变；②只修运行时计划链 `chain_ok` 日志（左臂成功那轮曾 `chain_ok=False`，但功能正常） |
| `ctrl_hold.py` | 试过 8/16/20 档，已回滚到 **6/12/15** + settle 8 | 与 15:02/16:03 成功时的常量一致（注释不同） |
| `hand_ctl.py` | 无 | 完全一致 |

> 如果接手人需要“与成功轮完全一致的字节”，只能以 §1 的运行时计划 + 日志为准；代码本身按上表增量演进，默认行为等价。

---

## 5. 成功轮的运行方式（照抄即可）

```bash
# 0) 前提：FSM=2、上肢 17/17、保持器 HOLD、头部在观察位、相机空闲
#    每轮开始先看 hips_height（建议 ≥520 mm；低于 515 先用手柄调高）

# 1) 空手手测（右手；左臂任务再加 --arm left）
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --hand-check

# 2) 现场规划（右臂 / 左臂）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --out ~/atom_ctrl/plans/r_$(date +%H%M%S) --target-cls orange_bottle --speed 6 --transit-speed 12
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --out ~/atom_ctrl/plans/l_$(date +%H%M%S) --arm left --target-cls green_bottle --speed 6 --transit-speed 12

# 3) dry-run
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --plan <plan.json> [--arm left]

# 4) 执行（可加 --stop-after approach 检查点；成功后不加）
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --plan <plan.json> [--arm left] --go
```

成功轮的关键参数：`zt=85`（窗口 65–105）、`X_w=205`（185–235）、`Y_w=17`（8–55）、速度 `fine 6 / transit 12`、保持器 `settle 8°`、松手顺序“先四指 140°→再拇指 165°”。

---

## 6. 现场状态（2026-12-04 17:20 交还时）

- FSM=1 阻尼；升降 0/3、机械抱闸 LOCKED；上肢 17/17；无报码；双手张开；双臂初始位；hips 517.8 mm；
- 已恢复厂商默认增益（两臂 kp=200；kd 3/3/3/4/4/1/1，左肘 kd=8）；备份 `~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json.bak_kp200_20261204_161331`；
- 无 `task_run/plan_task/ctrl_hold` 进程；`/tmp/atom_task_*`、`/tmp/atom_ctrl_hold.*` 已清理；
- 场地/瓶子可能已被移动：**任何重跑都必须现场重新规划**（旧计划只作记录，不要直接上机）。

---

## 7. 相关文档

- `docs/analysis_handover_2026-12-04_1710.md` —— 当晚问题分析（j2 报警、保持闸门单指误报、hips 漂移、虎口现状等）。
- `docs/handover_local_verified_2026-12-04.md` §15 —— 左臂实现与真机记录。
- `docs/runbook_pick_place.md` —— 上机运行手册/SOP 索引。
- `docs/operation_and_safety_sop.md` —— 模式切换、升降高度、安全铁律（唯一安全准则）。
