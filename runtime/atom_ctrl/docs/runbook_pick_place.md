# 明日上机运行手册：单瓶分拣（抓 → 抬 → 投放 → 回位）

本手册只讲"明天怎么跑"。背景与设计见 `docs/grasp_integration_handover.md`、`docs/grasp_action_handover.md`；
操作与安全的总纪律见 `docs/operation_and_safety_sop.md`（本手册不重复，只引用）。

## 0. 铁律（不因任何原因放松）

| 项 | 规则 |
|---|---|
| 模式切换 | **只用手柄**。软件从不 `SetFsmId`、不跑 `robot_ctl.py fsm`。进/出调试态都由人按键 |
| 升降 | **绝不写 `rt/lower/cmd`、绝不由软件给升降上使能**。调试态下升降 3/3 由固件托举，保持器只监视高度 |
| 离线计划 | `offline=true` 的 `task_plan.json` **禁止上机执行**（执行器 precheck 会拒绝）；上机必须现场重新规划 |
| 相机 | 规划时相机必须空闲：先确认 EmbodyLink / 遥操作已完全退出（`ps -ef \| grep teleoperateapp` 为空） |
| 单源推流 | `rt/upper/cmd` 只由 `ctrl_hold.py` 写；本套工具不另建 writer |

## 1. 开机与部署

```bash
# 1.1 PC2 开机后，从本机（工作区根目录）部署并自检
bash work/grasp_integration/deploy_to_pc2.sh
# 期望最后一行：部署完成（自检全部通过，当前 82 项），并生成 ~/atom_ctrl/deploy_ok.txt
# 说明：已设置自动化——PC2 开机后约 10 分钟内会自动探测并部署（成功后自动停止）。
#       手动跑一次也行；跑完确认：ssh dobot-pc2 'cat ~/atom_ctrl/deploy_ok.txt'

# 1.2 确认 EmbodyLink 没在跑
ssh dobot-pc2 'ps -ef | grep -i teleoperateapp | grep -v grep || echo "(无遥操作进程)"'

# 1.3 手柄把机器人从阻尼态切到调试态（LT+RT）；先在 FSM=1 下起保持器：
#     PY=~/miniforge3/envs/Atom/bin/python
#     $PY ~/atom_ctrl/ctrl_hold.py start --allow-fsm2 --accept-lift-servo
#     （若保持器已在跑，跳过；`status` 确认 HOLD / FSM=2 / 上肢 17/17 / 推流 ≥90 Hz）
```

## 2. 空手手部实测（每次上机第一件事）

```bash
PY=~/atom_calib_clean/.venv/bin/python
$PY ~/atom_ctrl/task_run.py --hand-check              # 右手
$PY ~/atom_ctrl/task_run.py --hand-check --arm left   # 左手（左臂任务前必做）
```

> 执行器会自动设 `CYCLONEDDS_URI=file://~/atom_calib_clean/config/cyclonedds.xml`（shell 里已设则以 shell 为准）。
> 若手动跑 `hand_ctl.py` 等工具，先 `cd ~/atom_calib_clean && export CYCLONEDDS_URI=file://$PWD/config/cyclonedds.xml`。

现场盯三件事：
1. 动的是**指定的那只手**（2026-12-04 16:00 实测：左右手状态**独立**，左右读数差 32.7°，右手不跟着左手动）；
2. 预置后到达 pinch_ready（四指约 140°）；左手自然位四指约 168~172°、拇指旋转 164°；
3. **停流 10 s 内手是否保持**（日志 `HOLD-AFTER-STREAM-STOP`）。若不保持，不要继续，先记录现象。

## 3. 现场规划

```bash
PYA=~/miniforge3/envs/Atom/bin/python
$PYA ~/atom_ctrl/plan_task.py --out ~/atom_ctrl/plans/task_$(date +%H%M%S) \
     [--target-xy 460,-88] [--target-cls green_bottle]
$PYA ~/atom_ctrl/plan_task.py --out ~/atom_ctrl/plans/left_$(date +%H%M%S) \
     --arm left --target-cls green_bottle --speed 6 --transit-speed 12   # 左臂：绿瓶→蓝篮
# --target-xy 用于多瓶时指定"离该点最近的同类瓶"；不指定则取置信度最高的
# --target-xy / --exclude-xy 用真实基座系坐标；左臂模式内部会镜像
```

> 左臂模式：规划日志里的坐标是**镜像规划帧**（y 已取反），真实世界 y 取反即可；
> `--grasp-offset` 的 dx/dy 也在规划帧里语义不变（+dx = 更进虎口）。
> 左臂限位按 `jointLimit.json` 下标 13..19 镜像检查；当前姿态小幅越界时，回位点会自动夹回限位内（日志"回位点修正"）。

**计划审查清单（逐条看日志，或先跑一遍速览）**
```bash
$PYA ~/atom_ctrl/plan_review.py ~/atom_ctrl/plans/task_<时间戳>/task_plan.json
```
- `ok=True  offline=False arm=right/left`（live 规划必须是 offline=False；arm 要与执行时的 `--arm` 一致）；
- `目标 ... 轴心 [x, y] 拟合半径 25~35`；半径离谱说明瓶子被遮挡，换目标或重拍；
- `抓取位复核：X_w 185~235 / Y_w 25~55 / zt 65~105` 必须 `OK`；
- `[6] 投放段` 打印 `rise / over / hover` 三个航点：
  - `rise` 手倾斜 ≈29°、肘 0~20°，`over` 抬高到离桌 ≈300+，`hover` 手倾斜 ≈17°；
  - `hover 处：瓶底相对篮沿 ≥ +30`（今晚离线为 +76）；
  - 目标篮若桶心超出软限位盒（x>620），日志会写"只能投到篮子近侧"，属预期；
- 最后一行 `已保存 ... ok=True`，命令退出码 0。`ok=False` 一律不执行。

## 4. dry-run（不发任何指令）

```bash
$PY ~/atom_ctrl/task_run.py --plan <task_plan.json> [--arm left]
# 期望："dry-run：预检通过（含运动学加载），未发送任何指令。"
# 预检要求：保持器 HOLD、FSM=2、上肢 17/17、推流 ≥90 Hz、仅 lift 告警、hips 与计划差 ≤5 mm、首段起点与保持器参考差 ≤3°
# 另：计划里的 arm 必须与 --arm 一致（不一致直接拒绝，防止把一条臂的关节角发给另一条）
```

## 5. 分段执行（每段之间现场确认）

```bash
$PY ~/atom_ctrl/task_run.py --plan <task_plan.json> [--arm left] --go --stop-after approach
# 到检查点会打印：>>> 检查点 [approach] ... 现场确认无误 → touch /tmp/atom_task_continue 继续
touch /tmp/atom_task_continue
```

推荐顺序（每段都停下来看一眼）：

| 检查点 | 现场确认 | 之后 |
|---|---|---|
| `preshape` | 右手已成 pinch_ready，瓶旁无遮挡 | 继续 |
| `approach` | 手停在瓶旁约 100 mm、高度正常 | 继续 |
| `insert` | 手已到抓取位（指腹离桌 1~2 cm、包住瓶身） | 继续 |
| `lift_short` | **瓶已被夹住并抬起 4 cm**（关键：确认没夹空） | 继续 |
| `place` | 瓶已到篮子上方、离篮沿还有一段高度 | 继续 → release + retreat 自动完成 |

一次跑完（熟练后）：去掉 `--stop-after`，`--go` 后全自动。

## 6. 异常处置

| 现象 | 处置 |
|---|---|
| 保持器 `REJECTED` / 段失败（空手） | 进程停住、保持器继续 HOLD。可 `--auto-retreat` 重跑，或 `hold_cmd.py move --plan ... --seg ... --reverse` 逐段退回 |
| 夹住后任何失败 | **不自动退、不卸夹持**：持续重发夹持指令。人工托住瓶取下后 `touch /tmp/atom_task_exit` 再退出 |
| 释放 `stuck` 非空（张不开/挂在手指上） | **先看最终手型**：四指 ≥125°、拇指旋转 ≥150° 视为已松手（执行器会记 `RELEASE-STUCK-IGNORED` 并继续，2026-12-04 真机拇指旋转滞后曾误报）；最终手型没张开才是真卡滞——**禁止撤退**，停在篮上方，目视确认，人工协助取下后再处理 |
| 手保持指令报错（离开调试态） | 手可能已卸力：立即人工托住瓶/手，手柄 LB+A 回阻尼 |
| 任何紧急情况 | 手柄 **LB+A** 回阻尼态（保持器自动停止推流）；不要用软件切模式 |
| 规划无解（`ok=False` / `[BLOCK]`） | 不执行。按日志最后一行的原因处理：换目标瓶（`--target-xy`）、把瓶子/篮子摆到更近处、或重新取帧 |

## 7. 已知余量与风险（今天验证到的）

0. **抓取深度（指腹捏取，不是虎口）**：规划默认 `Y_W=17`（瓶轴离掌面 17 mm 的深捏位）。执行器在**闭合手指前**会再闭环校正一次并检查抓取位：`|Y_w−规划|>5 mm` 就不闭手、臂停在瓶旁——这是 2026-12-04 一次滑瓶（Y_w=46.8、掌心悬空）后的保护。**注意**：两次真机成功都是拇指+食指/中指/无名指的指腹捏住，小指常无接触；"斜向插入把瓶卡进虎口"尚未实现（另一会话在做）。若现场看到"抓取位不合格"，重新规划并确认瓶子仍直立。
1. **保持器稳定阈值**：`MOVE_SETTLE_DEG` 已于 2026-12-04 由 5° 放宽到 **8°**（伸展持瓶位实测下垂 5.13° 会卡住下放）。改的是 PC2 `~/atom_ctrl/ctrl_hold.py`；**下次启动保持器生效**。

1. **真实指腹离桌**：模型余量 25 mm。真机实测下垂：逐关节最大 2.5°（TCP 位移 12.4 mm / 1.86°），日志稳态 1.0~2.5°、运动中瞬时 3.9°。执行器在侧入前按实测闭环校正（残余 ≤3 mm），仍需目视确认指腹与桌面的距离（目标 1~2 cm）。
2. **投放是"高位松手"**：这是 2026-12-04 00:30 VR 遥操作实录里人的做法（悬停 TCP 离桌约 240、瓶底高出篮沿 ≥70、手倾斜 17°）。VR 里两瓶都是这样投进去的（其中一次离桌 273）。若现场瓶子弹跳大，下一轮把悬停高度往下调（改 `plan_task.py` 的 `VR_DEMO["hover"]` 偏置）再规划。
3. **左右手**：2026-12-04 16:00 实测左右手状态**独立**（左右读数最大差 32.7°，右手不跟着左手动），可分别控制；
   执行器仍保留"两半读数完全相同 → 把另一只手固定在启动读数"的镜像保护（遇到异常状态才会触发）。
   左臂任务前先跑 `--hand-check --arm left`。
4. **反手倾斜持瓶的自碰撞**：投放段的持瓶包络已按"瓶跟随手倾斜"建模，路径检查按 60 点采样；但真实瓶身/手指的贴合没有在真机上验证过，第一次投放务必盯住 `over → hover` 这一段。
5. **里程/高度**：每次回阻尼再进调试态，升降会下沉 3~4 mm。规划用当前实测高度；若 `hips` 与计划差 >5 mm，执行器会拒绝——重新规划即可。
6. **软限位盒**：右臂 x ≤ 620。篮心常在盒外（约 666~694），所以只能投到篮子近侧，落点偏离篮心 50~80 mm 属正常设计（`hover` 会被截到 x≤612）。
7. **左臂限位与回位**：左臂 `jointLimit.json`（下标 13..19）与右臂不对称，左肘自然位 ~89.6° 超出标称上限 84.8°。
   保持器允许该姿态保持，但拒绝把目标发到 >84.8°；规划器已按左臂限位镜像检查、并把**回位点夹回限位内**（日志"回位点修正"）。
   首段起点仍是真实姿态（本次 4.8°，预检容差 5°）。若左臂姿态比标称越界 >10°，规划器会拒绝，需要先用手柄/遥操作把臂收回。
8. **左臂真机记录（2026-12-04 16:03–16:07）**：左手抓绿瓶→蓝篮一次通过；四指+拇指全部接触，运输稳定，
   先四指后拇指松手无卡滞，回位正常；拍照核验绿瓶 `in_basket=blue_basket`、橙瓶 `in_basket=red_basket`。
   日志 `~/atom_ctrl/logs/left_run_160318.out`。

## 8. 文件与产物

| 文件 | 作用 |
|---|---|
| `~/atom_ctrl/plan_task.py` | 规划器（Atom 环境；`--arm right/left`、`--target-cls`；左臂模式内部镜像场景） |
| `~/atom_ctrl/task_run.py` | 执行器（calib venv；`--arm right/left` 必须与计划一致；臂段经 `/tmp/atom_ctrl_hold.cmd` 交保持器，手经 `HandCommander`） |
| `~/atom_ctrl/test_task_run_pure.py` | 89 项离线自检（含 4 项真机数据回归；部署脚本自动跑） |
| `~/atom_ctrl/test_left_arm_pure.py` | 左臂镜像自检（镜像公式、FK/IK 恒等、计划的 arm/group/限位/FK 一致性；部署脚本自动跑） |
| `~/atom_ctrl/audit_wire_pose.py` | 线缆位姿审计（可选：把一个计划的所有段按真实 IDL 编码再解回，核对单位/字段/FK）。**只能在 PC2 上跑**（需要 `dobot_atom` IDL）：`$PYA ~/atom_ctrl/audit_wire_pose.py <task_plan.json>` |
| `~/atom_ctrl/sim_exec.py` | 执行器离线彩排（模拟保持器 + 重力下垂；只读，用来预演一份计划） |
| `~/atom_ctrl/plans/<时间戳>/task_plan.json` | 规划产物（含 `waypoint_tcp`、`phases`、`segments`、`place_chain`） |
| `~/atom_ctrl/logs/task_run_*.jsonl` | 执行日志（每段/每关卡的通过情况） |
| `~/atom_ctrl/logs/task_plan_rt_*.json` | 运行时校正后的计划（持瓶续跑时用 `--from` 指向它） |

## 9. 今天就绪状态（2026-12-04 凌晨，离线）

- 检测：用今天 VR 头部相机的真实画面（4 瓶 + 2 篮）跑 YOLO，`red_basket/blue_basket` 0.94~0.98、4 个瓶子 0.63~0.96 全部检出；**今天现场的摆法可以直接规划**；
- 规划器：真实采集（18:05，YOLO→3D→规划）完整跑通 `ok=True`，16 段（抓取 6 段 + 投放 3 段 + 回程 7 段），全部路径检查通过；
- 执行器：82/82 离线自检；模拟保持器彩排用**真机实测下垂向量**（最大 2.5°）走完 17 段，抓取位 X_w≈205 / Y_w≈34 / zt≈95；≥5° 的极端下垂会被保持器 5° 稳定阈值拒绝（正确行为，真机最大 2.5° 不触发）；
- 未验证、必须明天在真机上确认的：手部镜像/停流保持、真实指腹离桌、真实瓶在倾斜持握下的碰撞、松手后瓶子落位。
