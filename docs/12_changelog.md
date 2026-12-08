# 12 · 变更记录（2026-12-03 → 12-05）

> 只记录会影响行为的改动；md5 为 PC2 最终部署值。更长的交接见 `docs/reference/`。

## 1. 时间线

| 时间 | 事件 | 关键结果 |
|---|---|---|
| 12-03 晚 | 接手组员代码，建立保持器/切调试/只读状态工具 | “推流先行”方案；实测 100 Hz、首帧锁定 |
| 12-04 00:30 | VR 遥操作实录还原投放 | 纠正“投放不可达”；改为倾斜上提→高位过篮→下放→松手 |
| 12-04 02:03 | 离线全链路 + 自动部署 | 检测→3D→规划→执行器彩排全通；PC2 开机自动部署 |
| 12-04 10:14 | PC2 部署（6 文件 md5） | 远程自检 82/82 |
| 12-04 12:25 | 首次真机抓取 | `Y_w=46.8` 掌心离瓶 17 mm，手指把瓶挤跑；未倒 |
| 12-04 12:54 | 深抓 `Y_W 27→17` | 手更深 2 cm |
| 12-04 13:24 | 真机全流程首次跑通 | 夹住、短抬、投放、落红篮 |
| 12-04 14:05 | `MOVE_SETTLE_DEG 5→8` | 伸展持瓶下垂 5.13° 不再卡下放 |
| 12-04 15:02 | 右臂 6/12 offset 40,20 | TASK-DONE 110.7 s（真实 X_w≈164） |
| 12-04 16:03 | 左臂完整控制 | 左手雪碧→蓝，四指+拇指，TASK-DONE 220 s |
| 12-04 16:31 | 全 800 + 腕 800/12 + 8/16 + 持瓶 | **j2 29056**；确认腕高刚度是放大器 |
| 12-04 17:00 | 拆分刚度探针 | 肩肘 800/20 + 腕 200/1：静态 ≤0.38°，j2 无报码 |
| 12-04 18:09 | 6/12 复跑 | 107.7 s |
| 12-04 18:21 | 8/16 提速 | 87.1 s（−19%），跟踪 p90≈1° |
| 12-04 18:37/18:46 | 深推 30,15 + fast | 87.6 s / **84.2 s**，真实 X_w≈175 |
| 12-04 18:55 | 双手自然侧 8/16 | 右 83.4 s、左 83.2 s |
| 12-04 19:51–19:56 | 双臂同时（natural） | 6/12，14 段成对，净空 201 mm，约 95 s |
| 12-04 20:16 | 跨放首轮 | `sequential`；40,20,3 滑瓶 |
| 12-04 21:0x | 悬停点外移 145 | 修“拇指压瓶盖”；自然侧默认 |
| 12-04 22:42–23:05 | 跨放悬停平移标定 | y+40 / x−20 / yaw −10 / 30,15 成功，108.5 s |
| 12-04 23:11 | 双臂跨放顺序（最终） | `sequential`，8 组配对，约 220 s，两瓶落篮 |
| 12-04 23:23 | 双臂同时（最终复跑） | `simultaneous`，14 段，约 95 s，两瓶落篮 |
| 12-04 23:35 | 完整拉取 PC2 | 主包 98 MB + 日志/计划/模型/网格 |
| 12-05 | 离线深度检查 + 左右差异/提速修订（**未上机**） | 分臂偏置语义、准备位停位、高位起步、pre_hover 修复、分臂限位、sort_loop 左臂/fast；离线臂运动 57→31 s/轮 |
| 12-05 晚 | 拍照姿态三套（P1–P4 / D1–D4 / H1–H2）+ `pose_show.py` / `render_pose_show.py` | 仅离线 dry/sim 验证，未上真机；见 `poses/` |
| 12-07 | 真机演示视频：双臂同时抓放（53 s，720×1280，12-04 已部署代码） | `docs/media/`；仅演示，不含代码变更 |

## 1.1 2026-12-05 离线修订（机器人已移开，全部仅离线验证）

| 改动 | 文件 | 行为影响 |
|---|---|---|
| 抓取偏置改为"该臂真实世界基座系"、左右分臂 | `plan_task.py` / `fast/plan_task_impl.py` / `plan_task_cross_shift.py` / `measure_grasp_offset.py` / `plan_dual.py` / `start_task.py` / `calibration.yaml` | 左臂不再是"沿用右臂规划帧值"：左臂写入真实值后应用时 `dy` 取反。`calibration.yaml` 增加右 30,15 / 左 30,-15；`plan_dual` 左臂默认 10,0（旧行为 `--left-offset 0,0` 可恢复） |
| 连续多轮不回垂位（`--park ready` 默认） | 三个规划器 + `sort_loop.py` | 结束停在本轮 transit 点（手在肩下、离躯干 ~100 mm）；下一轮 `high_start` 跳过 `lift_vert`。离线右臂 57→45 s（首轮）/31 s（后续），左臂 65→49/33 s |
| 高位起步（`--lift-skip-clear 140`） | 同上 | 起步 TCP 离桌 ≥140 mm 且在盒内 → 跳过 8 s 的 lift_vert；`--lift-skip-clear 9999` 可强制旧两段式 |
| 抬升外让距离可调（`--lift-side`，默认 50） | 同上 | 贴躯干时加到 70–100；两臂镜像同值 |
| pre_hover 可达性修复 | 同上 | 旧版右臂因水平手近身高位无解而放弃 pre_hover（侧入点仅 100 mm）；改为"transit 同高横移 + 允许下降倾斜 + 三级兜底"，右/左都插入成功（+2.6 s） |
| 运行时校正按臂查限位 | `task_run.py` | 左臂不再用右肘 206.3° 放行（左肘标称 84.8°），也不再用右肩 ±90° 误拒 |
| `sort_loop` 支持左臂 + 默认 fast | `sort_loop.py` / `sort_loop_fast.py` | `--arm`、`--plan-script`、`--algo`、`--grasp-offset`、`--park`；规划 ~9 s→0.3 s/瓶 |
| 零长段丢弃 | 三个规划器 | 下一轮 `ready->transit` 恰好同点时不再被保持器以"目标与当前参考相同"拒收 |
| 准备位自遮挡掩码 | 三个规划器 | 停住的臂会出现在下一帧深度图里（投影 (605,393) 在 848×480 内）：把起始姿态包络 45 mm 内的 hmap 置未知，避免起步/回程被判穿障、篮沿被手臂误判。合成深度验证：旧版 BLOCK，新版 ok |
| 左臂 `pre_hover_xy` 镜像 | 三个规划器 | 输出计划里 `geometry.pre_hover_xy` 之前漏了 y 取反（只影响展示/排障字段） |
| 固定准备位 `ready_pose_deg` | `robot_config.yaml` + `plan_task.py` / `fast/plan_task_impl.py` | 场景无关关节角（TCP≈(440,±300,桌+280)，肘 21°）：`retreat->ready`/`prep->ready` 直连关节，不跑 IK；垂位先 lift_vert 再 prep（直接插值会穿桌）。`--ready-pose config|none` |
| 执行器限位统一 | 新 `sdk_limits.py` + `task_run.py` / `ctrl_hold.py` / 三个规划器 | 文件路径（ATOM_SDK_CFG 优先）、左右臂下标 13–19/20–26、镜像到规划帧，全在一处；不再各自抄 |
| 双臂多瓶循环 | 新 `sort_loop_dual.py` + `plan_dual.py --right-exclude/--left-exclude` | 每轮一次取帧两瓶；左/右独立失败计数与排除圈；simultaneous 失败即停，sequential 可继续；`--park ready` 默认 |
| 每段休眠可调/记录 | `task_run.py --settle-s` | 默认 0.4 s 不变；日志 `ARM-SETTLE` 记实际等待，真机可压到 0.15–0.3 |
| 20 s/轮速度配方（离线） | `ctrl_hold.py` 环境变量 + 规划参数 | 保持器 12/20/16/20，规划 `--speed 12 --transit-speed 20 --carry-speed 16`：稳态轮臂运动 30.5→20.8 s；fast 逐位一致、validate_move 全接受；贴瓶段仍 12（先试 10） |
| 持瓶搬运提速档 carry | `ctrl_hold.py` + `task_run.py` + 三个规划器 | `rise->over` 可 `--carry-speed 10/12`（保持器 `MOVE_PEAK_CARRY_DEG_S=12`）；默认 8 不改变计划。离线 30.5→28.1 s（12°/s） |
| 悬停对位偏置（虎口空挡对瓶心） | `plan_task.py` / `fast/plan_task_impl.py` 新增 `--hover-shift-x/y` | 只移悬停点（有独立 145 悬停时），`pre_approach` 与抓取点不动、最后 100 mm 仍纯侧向；真实世界该臂方向，左臂自动镜像。现场 40/20 量级用于“拇指不再压瓶盖、空挡在瓶心上方” |
| 真机快速验证清单 | 新 `docs/14_onrobot_quickcheck.md` | 接机后按 1–12 节逐项过；每项带通过判据/回退开关/日志字段 |
| `plan_dual --park` 默认 `hang` | `plan_dual.py` | 顺序模式右臂必须先退回垂位，避免挡左臂/相机；同时模式可显式 `--park ready` |

> 新代码的 md5 见各文件；上机前请重新 `scripts/deploy_to_pc2.sh` 并在现场重新取帧规划。旧计划（12-04 产出）仍可被新 `task_run.py` 执行，但左臂限位检查变严、且没有新停位字段。

## 2. 代码版本（本仓库 = 2026-12-05 离线修订版）

| 文件 | md5（本仓库当前） | 说明 |
|---|---|---|
| `plan_task.py` | `e043ef15073dbfc6f0fb97927e5c9ee9` | 自然侧；分臂偏置；ready_pose；hover-shift（12-05 修订） |
| `plan_task_cross_shift.py` | `de503d82c7f7898a71c59b24566a776f` | 跨放；hover shift；yaw；速度上限 12（12-05 修订） |
| `plan_task_fast.py` | `fd3b0ca289eaee45f6b1c7c7e79c826a` | fast 入口（12-05 修订） |
| `fast/plan_task_impl.py` | `5f9fd677df3622b2fde3e2c0cb67118a` | fast 实现（12-05 修订） |
| `task_run.py` | `9d182cc775ef75c03b89e2d3baf68ba8` | 单臂执行器；重力校正；按臂限位；--settle-s（12-05 修订） |
| `task_run_dual.py` | `7fb7bf2b0d89e5336467f44ddf6fc483` | 双臂执行器（与 12-04 真机版相同） |
| `plan_dual.py` | `564b36bb7260720ec65ee33ff2b362e1` | 一次观察双臂规划；--exclude；--park（12-05 修订） |
| `ctrl_hold.py` | `1dc47f033c859d0f2ef3ad3debe32852` | 8/16/20，settle 8；carry 档；sdk_limits 接入（12-05 修订） |
| `hand_ctl.py` | `9b66f984e454581220c1aa25085c1163` | 先四指后拇指（与 12-04 真机版相同） |
| `best_atomw_v3.pt` | `68a9ed6c5b0580bbc7cc5e46ab51e1af` | YOLO v3（与 12-04 相同） |
| `sdk_limits.py` | `fba7101a2e564f646668b554e41274fa` | 12-05 新增：执行器/保持器/规划器统一限位 |
| `sort_loop_dual.py` | `a01772dad03240515aa4ac85e55fe12b` | 12-05 新增：双臂多瓶循环 |
| `pose_show.py` | `866eb82a2d9369c8d9389c15c241b5ba` | 12-05 新增：拍照姿态执行（10 姿态） |
| `render_pose_show.py` | `ceaecfaa3b7ce0d73c45fa73ea206303` | 12-05 新增：姿态离线出图（开发机用） |

> 12-04 真机部署（18:14，档1）时的核心文件 md5 原始记录见 `docs/reference/deploy_ok_2026-12-04_1814.txt`（其中 `plan_task.py` = `11662f82…` 为 18:14 版）；12-04 21:20 版 `plan_task.py` = `87c6da93…`。

## 3. 关键参数演进

| 参数 | 早期 | 最终 | 原因 |
|---|---|---|---|
| fine / transit | 3 / — | **8 / 16** | 拆分刚度后跟踪 p90≈1° |
| 绝对上限 | 15 | **20** | 16 会被旧上限拒收 |
| 肩/肘 kp/kd | 200 / 3–4 | **800 / 20** | 压重力下垂 |
| 腕 kp/kd | 200 / 1 → 800/12 | **200 / 1** | 800/12 触发 j2 29056 |
| settle | 5° | **8°** | 伸展持瓶下垂 5.13° |
| 抓取偏置 | 0 | **30,15**（自然/跨放） | 指腹→更深；40,20 不稳定 |
| 自然侧悬停 | 100 | **145** | 防拇指压盖 |
| 跨放悬停 | 145 | **100 + shift x−20/y+40** | 跨放专用标定 |
| 投放 | 早期两段式 | **VR 三段 rise/over/hover** | 人的实际做法；可达性更好 |
| 抓握闸门 | 每指都要被挡 | **≥2 指被挡** | 单指回闭误报 |
| 松手 | 同步张开 | **先四指 140° → 再拇指 165°** | 拇指旋转滞后 |

## 4. 未合并/未采用

- `turbo` 模式（更快的惰性候选）：计划可能换等效解，未作为默认。
- `start_task.py` 一键启动：未上机验证。
- `plan_daemon` / `sort_loop_fast`：只离线验证。
- 跨抓（右臂去左/左臂去右）：实测不可行，未合并。
- 左臂厂商 `jointLimit.json` 重建：故意不做，规划器侧夹限位。
- `40,20,3` 深推：跨放不稳定，未作为默认。

## 5. 证据位置

- PC2 日志/计划：`~/atom_ctrl/logs/`、`~/atom_ctrl/plans/`
- 本工作区拉取：`_pc2_pull2/extracted/logs/`、`_pc2_pull2/extracted/plans/`
- 两次成功轮：`runtime/atom_ctrl/docs/handover_successful_two_hand_runs.md`
- 问题分析：`runtime/atom_ctrl/docs/analysis_handover_2026-12-04_1710.md`
- fast 交接：`docs/reference/HANDOVER_opt_perf_to_pc2_2026-12-04.md`
