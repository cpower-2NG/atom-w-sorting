# Atom-W 双臂桌面分拣系统

**Release：2026-12-04（真机复测后冻结） · 2026-12-05（离线修订 + 拍照姿态，未上机）**

面向 Dobot Atom-W（1120 RC 固件）的饮料瓶分拣系统：头部 D455 取帧 → YOLO 检测 → 瓶轴/桌面拟合 → 双臂任务规划（一次观察）→ 路径/碰撞/限位检查 → 100 Hz 上肢保持器执行 → 灵巧手抓取/投放。

本仓库不是"算法草稿合集"，而是把 2026-12-04 真机跑通的那一套代码、配置、模型、离线样本、部署与自检脚本收拢成的**可交付单仓库**，并包含 2026-12-05 的离线修订（机器人已移开，全部仅离线验证）与三套拍照姿态。所有"已实测 / 未实测 / 已知不可行"都写进了 [docs/10_test_matrix.md](docs/10_test_matrix.md)。

---

## 真机演示：双臂同时抓放

**双臂各抓一瓶（橙汁→红篮、雪碧→蓝篮），同时拿起、同时投放**——对应下表「双臂同时抓放（约 95 s）」能力。2026-12-07 真机录制，53 s，720×1280。

[![双臂同时抓放演示视频](docs/media/demo_video_poster.jpg)](docs/media/dual_arm_simultaneous_pick_place.mp4)

> 点击图片观看视频（仓库内文件：[docs/media/dual_arm_simultaneous_pick_place.mp4](docs/media/dual_arm_simultaneous_pick_place.mp4)，GitHub 文件页可直接播放；也可下载后播放）。
> 视频为手机竖屏拍摄原片（HEVC → H.264 转码以便浏览器播放），内容未剪辑。

---

## 1. 现在能做什么（真机实测结论）

| 形态 | 规划器 | 实测配置 | 结果 |
|---|---|---|---|
| 单臂自然侧（右：橙→红；左：雪碧→蓝） | `plan_task_fast.py --algo fast` | fine 8 / transit 16，`--grasp-offset 30,15` | 右臂 **84.2 s**、左臂 **83.2 s**，TASK-DONE，瓶落对应篮 |
| 双臂同时抓放（自然摆法） | `plan_dual.py` → `simultaneous` | 6/12，14 段成对，最小双臂净空 **201 mm** | **约 95 s**，两瓶同时落篮，跟踪 0.27–0.98° |
| 双臂顺序跨放（交换摆法） | `plan_dual.py --cross-place` → `sequential` | 6/12，8 组配对，右绿→蓝、左橙→红 | **约 220 s**，两瓶落篮；右臂单侧标定轮 108.5 s |
| 单臂慢速基线 | `plan_task.py` | 6/12，offset 0 | 107.7 s；8/16 同条件 87.1 s |
| 感知+规划加速 | `fast/` + C++ IK 热核 | 离线同采集 | 稳态 **0.34 s/瓶**（旧版 9.2 s），计划与旧版逐位一致 |
| 多瓶循环（单臂） | `sort_loop.py`（12-05 起默认 fast、支持左臂） | 离线 | 规划 ~9→**0.3 s/瓶**；臂运动右 57→**45 s（首轮）/31 s（后续）**，左 65→**49/33 s** |
| 多瓶循环（双臂） | `sort_loop_dual.py`（12-05 新增） | 离线 | 每轮一次取帧、两臂各一瓶；独立失败计数与排除圈 |

**一句话任务能力：一次取帧、一次规划，两瓶（每臂一瓶）；能同时就 lockstep 同时执行，双臂净空不足自动回退顺序；单侧无解自动退化为该侧单臂。**

> **2026-12-05 离线修订（机器人已移开，未上机）**：分臂抓取偏置（左臂不再沿用右臂规划帧值）、
> 连续多轮停在准备位（`--park ready`，不再回垂位、下一轮跳过 `lift_vert`）、高位起步、
> pre_hover 可达性修复、执行器按臂查关节限位、`sort_loop` 支持左臂并默认 fast、
> 新增 `sort_loop_dual` 双臂多瓶循环。
> 细节与风险见 [docs/12_changelog.md](docs/12_changelog.md) §1.1、[docs/13_limitations.md](docs/13_limitations.md)。
> 上机前必须重新部署 + 现场重新取帧规划；单臂自然侧偏置现在默认读 `calibration.yaml`（右 30,15 / 左 30,-15）。

---

## 2. 不能做什么（先看，避免误用）

- **不支持跨抓**：右臂去左半边抓、左臂去右半边抓，`transit` 段会自碰/障碍，已实测不可行。支持的"跨"是**跨放**（每臂抓本侧，放到对侧篮）。
- **一次观察最多两瓶**（每臂一瓶）。更多瓶用 `sort_loop.py` / `sort_loop_dual.py` 逐轮重新观察/规划，不是"一次规划全部"。
- **双臂同时执行器没有重力下垂闭环补偿**（`task_run_dual.py` 原型），只验证过 6/12；不要第一次就上 8/16。
- **PC2 上的 C++ 热核尚未编译/部署**，`fast` 目前走 Python 回退；C++ 源码在 `runtime/atom_ctrl/cpp/`，可在 PC2 用 `cpp/build.py` 编译。
- **TCP 名义值未精标**（170/35 mm，标定判定 FAIL，±30 mm），真机靠执行器"重力下垂闭环校正 + 抓取位关卡"兜底；换手/换腕需重新标定。
- **任何旧计划都不能直接重跑**：桌面高度、瓶子位置、头部角度一变，必须现场重新取帧规划；`offline=true` 的计划执行器会拒绝。
- **12-05 离线修订未上真机**（见 §1 注）；上机按 [docs/14_onrobot_quickcheck.md](docs/14_onrobot_quickcheck.md) 逐项验证。

完整边界见 [docs/13_limitations.md](docs/13_limitations.md)。

---

## 3. 姿态展示（拍照模式，2026-12-05，离线验证）

同一运行时程序 [`pose_show.py`](runtime/atom_ctrl/pose_show.py) 提供 10 个固定姿态，分三套（详见 [poses/README.md](poses/README.md)）：

| 套 | 目录 | 姿态 | 说明 |
|---|---|---|---|
| 稳妥版 | [poses/P1-P4_稳妥版/](poses/P1-P4_稳妥版/) | 托盘献宝 / 高擎火炬 / 双臂呈献 / 招手迎宾 | 单臂为主、最容易放取 |
| 动态版 | [poses/D1-D4_动态版/](poses/D1-D4_动态版/) | 托星 / 呈献 / 双掌承月 / 英雄 | 双臂+头+双手 28 通道，动态构图 |
| 合掌大盘 | [poses/H1-H2_合掌大盘/](poses/H1-H2_合掌大盘/) | 双掌大盘·高位 / 胸前珍视·低位近合 | 双掌合托 Ø30/22 cm 大盘，腰设计角 −15° |

![H1/H2 合掌大盘](poses/H1-H2_合掌大盘/figs/overview.png)

每套目录含 README（姿态定义/离线验证表/风险）、计划 JSON、dry/sim 日志、150 dpi 六视图。**全部仅离线验证，未上真机**；H1/H2 需先用 F710 把腰摆到 −15°（程序不自己转腰，预检会核对）。

---

## 4. 仓库结构

```
atom_w_sorting/
├── README.md                     # 本文件
├── config/                       # 增益 / 限位 / 速度档（部署到 PC2 的 SDK 配置）
│   ├── atomW_controlParams.json  # 肩肘 800/20、腕 200/1（实测配置）
│   ├── atomW_controlParams.vendor.json
│   ├── jointLimit.json           # 厂商标称限位（注意左臂不对称）
│   └── speed_profiles.yaml       # 6/12、8/16 与保持器硬上限对照
├── runtime/                      # 按 PC2 真实路径组织，部署后可直接运行
│   ├── atom_ctrl/                # ~/atom_ctrl：规划/执行/保持器/双臂/自检
│   │   ├── ctrl_hold.py          # 唯一写 rt/upper/cmd 的 100 Hz 保持器
│   │   ├── task_run.py           # 单臂执行器（相位、关卡、重力校正、按臂限位）
│   │   ├── plan_task.py          # 单臂规划器（自然侧；12-05 修订）
│   │   ├── plan_task_cross_shift.py  # 跨放规划器（近沿落点 + 悬停平移）
│   │   ├── plan_task_fast.py + fast/ # 快路径（与旧版逐位一致）
│   │   ├── plan_dual.py          # 一次取帧双臂规划（同时/顺序/单侧回退）
│   │   ├── task_run_dual.py      # 双臂执行器（lockstep / 顺序）
│   │   ├── sort_loop.py          # 多瓶循环（逐瓶重规划；支持左臂，默认 fast）
│   │   ├── sort_loop_dual.py     # 双臂多瓶循环（12-05 新增）
│   │   ├── sdk_limits.py         # 执行器/保持器/规划器统一限位（12-05 新增）
│   │   ├── pose_show.py          # 拍照姿态规划+执行（10 姿态）
│   │   ├── render_pose_show.py   # 姿态离线出图（开发机用）
│   │   ├── start_task.py         # 一键启动（未上机验证，默认勿用）
│   │   └── cpp/                  # C ABI IK 热核源码 + build.py
│   ├── atom_sorting/             # ~/atom_sorting：atom_skill 基础库、pipeline、robot_ctl、标定
│   ├── atom_calib_clean/         # ~/atom_calib_clean：hand_ctl + DDS IDL + calib 配置 + 标定工具
│   ├── vision_test/              # ~/vision_test：YOLO v3 权重 + 检测脚本 + 相机检查留档
│   └── atom-w-p2*/               # 整机 URDF + 网格（guardrail / 姿态渲染用）
├── poses/                        # 拍照姿态三套（离线验证，未上真机）— 见 poses/README.md
├── samples/scene_125706/         # 离线采集（rgb/depth/pose），用于冒烟与等价性测试
├── scripts/                      # 部署、PC2 本机安装、增益安装、自检、离线冒烟、C++ 编译
├── tests/                        # 自检入口（实际测试文件在 runtime/atom_ctrl）
├── bench/                        # fast/legacy 等价性、周期基准、速度扫描（含实测报告）
├── research/                     # 仿真/跨放可行性分析（非生产，见 research/README.md）
└── docs/                         # 分册文档（见 §8）+ docs/media/ 演示视频
```

> `runtime/` 下的目录名就是 PC2 上的目录名；`scripts/deploy_to_pc2.sh` 按此映射部署。

---

## 5. PC2 环境（已核实）

| 用途 | 解释器 | 关键依赖 |
|---|---|---|
| 规划 / 感知 | `~/miniforge3/envs/Atom/bin/python`（3.8.20） | numpy 1.23.5、opencv 4.1.2.30、torch 2.3.0、ultralytics 8.4.225、pyrealsense2 2.55.1、cyclonedds 0.10.5、pyyaml |
| 执行 / 手控 | `~/atom_calib_clean/.venv/bin/python`（3.10.22） | cyclonedds 0.10.5、numpy 2.2.6、opencv-headless 5.1.0、pyrealsense2 2.59.2、scipy、pyyaml |
| C++ 热核（可选） | 上述 Atom 环境 | `pip install ziglang`，或系统 g++ |

PC2：Ubuntu 20.04.6，RTX 5000 Ada，IP `192.168.8.13`，PC1 `192.168.8.234`（RPC 51234/51235）。完整环境清单见 `docs/reference/pc2_env_info.txt`。

---

## 6. 快速开始（PC2 开机后）

> **安全前提：所有 FSM 切换只用 F710 手柄；软件不切模式、不写 `rt/lower/cmd`、不给升降上使能。** 详见 [docs/02_safety.md](docs/02_safety.md)。

```bash
# 0) 开发机：部署代码（不含模型/网格时很快）
bash scripts/deploy_to_pc2.sh
#    首次或换机：WITH_MODELS=1 WITH_MESHES=1 bash scripts/deploy_to_pc2.sh
#    需要拆分刚度：WITH_GAINS=1 bash scripts/deploy_to_pc2.sh
#    只有 U 盘 / 无开发机：在 PC2 本机跑 bash scripts/install_on_pc2.sh

# 1) PC2：确认环境与自检
ssh dobot-pc2 'bash ~/atom_ctrl/selfcheck.sh'

# 2) 现场：把手柄切到阻尼 FSM=1，确认头部托平、升降 0/3 LOCKED
#    然后在 FSM=1 先起保持器（目标=实测，不产生运动）
ssh dobot-pc2 '~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py start \
  --wait-timeout 1800 --max-drop-mm 8.0 --allow-fsm2 --accept-lift-servo --head-move-s 3.0'

# 3) 现场：手柄 LT+RT 进调试态 FSM=2；保持器锁定当前位姿
ssh dobot-pc2 '~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py status'
#    期望：FSM=2、rate ≥90 Hz、上肢 17/17、无报码、lift 仅已知提示

# 3.5) 把头摆到观察位（不摆头相机多半看不到桌面）
ssh dobot-pc2 '~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/hold_cmd.py move \
  --axes head --target 1.0,21.5 --profile linear --dur-s 4'

# 4) 空手手测（每次上机第一件事）
ssh dobot-pc2 '~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --hand-check'
ssh dobot-pc2 '~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --hand-check --arm left'

# 5) 现场规划 + 审查 + dry-run + 执行（单臂示例：右橙→红）
#    --grasp-offset 可省：默认读 calibration.yaml 的分臂 grasp_offsets（右 30,15 / 左 30,-15）
PYA='~/miniforge3/envs/Atom/bin/python'; PY='~/atom_calib_clean/.venv/bin/python'
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_task_fast.py --algo fast \
  --out ~/atom_ctrl/plans/r_\$(date +%H%M%S) --arm right --target-cls orange_bottle \
  --speed 8 --transit-speed 16 "
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_review.py ~/atom_ctrl/plans/<刚生成的目录>/task_plan.json"
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run.py --plan ~/atom_ctrl/plans/<目录>/task_plan.json --arm right"
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run.py --plan ~/atom_ctrl/plans/<目录>/task_plan.json --arm right \
  --go --stop-after insert"
# 到检查点：现场确认手/瓶 → ssh dobot-pc2 'touch /tmp/atom_task_continue'
```

双臂一次规划：

```bash
# 自然摆法（橙右、绿左）→ 能同时就 simultaneous
# 偏置语义（12-05 起）：真实世界基座系、左臂自动镜像；左臂默认已与右臂同为 10,0
ssh dobot-pc2 "$PYA ~/atom_ctrl/plan_dual.py --out ~/atom_ctrl/plans/dual_\$(date +%H%M%S) \
  --right-offset 10,0 --left-offset 10,0 --speed 6 --transit-speed 12"
# 预检（不发指令）→ 确认 mode 后执行
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run_dual.py --plan ~/atom_ctrl/plans/<目录>/dual_plan.json"
ssh dobot-pc2 "$PY ~/atom_ctrl/task_run_dual.py --plan ~/atom_ctrl/plans/<目录>/dual_plan.json --go"
```

多瓶连续（逐轮重新观察/规划；12-05 起默认 fast + 停在准备位 + 支持左臂）：

```bash
ssh dobot-pc2 "$PYA ~/atom_ctrl/sort_loop.py --max-bottles 5 --arm right --target-cls orange_bottle \
  --plan-python ~/miniforge3/envs/Atom/bin/python \
  --exec-python ~/atom_calib_clean/.venv/bin/python \
  --plan-args '--speed 8 --transit-speed 16' --exec-args '--go'"
```

双臂多瓶（每轮一次取帧、两臂各一瓶；12-05 新增）：

```bash
ssh dobot-pc2 "$PY ~/atom_ctrl/sort_loop_dual.py --max-rounds 4 \
  --plan-python ~/miniforge3/envs/Atom/bin/python \
  --exec-python ~/atom_calib_clean/.venv/bin/python --dry-run"
# 确认后把 --dry-run 换成 --go；中止 touch /tmp/atom_loop_dual_abort
```

> 准备位：`--park ready` 默认用 `robot_config.yaml` 的 `ready_pose_deg`（场景无关、直连关节，不停回垂位）。
> 第一轮从垂位先 `lift_vert` 再 `prep->ready`（直接插值会穿桌）；之后每轮跳过 lift_vert。

现场也可用封装脚本（部署后在 PC2 上）：

```bash
# 单臂：默认只规划+审查+dry-run；GO=1 才执行到 insert 检查点
ARM=right CLS=orange_bottle bash ~/atom_ctrl/bin/run_single.sh
GO=1 ARM=right CLS=orange_bottle bash ~/atom_ctrl/bin/run_single.sh

# 双臂：默认只规划+dry-run；GO=1 执行
MODE=natural bash ~/atom_ctrl/bin/run_dual.sh
GO=1 MODE=cross bash ~/atom_ctrl/bin/run_dual.sh
```

一键启动（**未上机验证**，首次勿用）：`runtime/atom_ctrl/start_task.py`，见 [docs/07_fast_cpp.md](docs/07_fast_cpp.md) 与 [docs/10_test_matrix.md](docs/10_test_matrix.md)。

---

## 7. 关键参数（实测值，不要凭感觉改）

| 参数 | 值 | 位置 / 说明 |
|---|---|---|
| 精动作速度 | **8.0 °/s** | `ctrl_hold.MOVE_PEAK_DEG_S`；规划 `--speed 8` |
| 过渡段速度 | **16.0 °/s** | `ctrl_hold.MOVE_PEAK_TRANSIT_DEG_S`；规划 `--transit-speed 16` |
| 硬上限 | 20.0 °/s | `ctrl_hold.MOVE_PEAK_ABS_DEG_S` |
| 保持器稳定阈值 | 8.0° | `ctrl_hold.MOVE_SETTLE_DEG`；伸展位重力下垂可达 5° |
| 肩/肘增益 | kp 800、kd 20 | `config/atomW_controlParams.json`（index 13–17、20–24） |
| 腕增益 | kp 200、kd 1 | 同上（index 18–19、25–26） |
| 手部增益 | kp 50、kd 2 | `hand_ctl.GAINS["sdk"]`（厂商值，未改） |
| 抓取名义几何 | zt 85 / X_w 205 / Y_w 17 | 窗口 65–105 / 185–235 / 8–55 |
| 深推偏置 | `30,15`（等效 X_w≈175 / Y_w≈2） | 实测可用；`40,20,3` 在跨放中不稳定，`50,20` 侧入被挡 |
| 悬停点 | 145 mm（自然侧）/ 100 mm + shift（跨放） | 防拇指压瓶盖，详见 [docs/05_waypoints.md](docs/05_waypoints.md) |
| 工作高度 | 510–560 mm 推荐；实测 493–527 | 低于 515 规划告警；换高度必须重拍 |
| 双臂净空阈值 | 35 mm | `plan_dual --dual-clearance` |

---

## 8. 文档索引

| 文档 | 内容 |
|---|---|
| [docs/00_overview.md](docs/00_overview.md) | 硬件/坐标系/进程/数据流，一页看懂系统 |
| [docs/01_quickstart.md](docs/01_quickstart.md) | 从开机到执行的逐步清单（含预期输出） |
| [docs/02_safety.md](docs/02_safety.md) | FSM/抱闸/头部/关机/急停，红线 |
| [docs/03_perception_yolo.md](docs/03_perception_yolo.md) | D455、手眼标定、YOLO v3、平面/瓶轴、告警 |
| [docs/04_planning.md](docs/04_planning.md) | 单臂/双臂/跨放规划器、相位、回退逻辑、输出 JSON |
| [docs/05_waypoints.md](docs/05_waypoints.md) | 所有导航点与偏置参数、实测取值、拇指压盖的教训 |
| [docs/06_holder_speed_stiffness.md](docs/06_holder_speed_stiffness.md) | 保持器 100 Hz、8/16、拆分刚度、下垂、热接管 |
| [docs/07_fast_cpp.md](docs/07_fast_cpp.md) | fast/turbo/legacy、C++ 热核编译、等价性、daemon |
| [docs/08_config_calibration.md](docs/08_config_calibration.md) | 标定、TCP、限位、工作空间、增益文件 |
| [docs/09_deployment.md](docs/09_deployment.md) | PC2 路径、部署/回滚、依赖、模型放置 |
| [docs/10_test_matrix.md](docs/10_test_matrix.md) | **已实测/未实测/不可行** 全表（最重要） |
| [docs/11_troubleshooting.md](docs/11_troubleshooting.md) | j2 29056、单指闸门误报、压盖、规划 BLOCK 等 |
| [docs/12_changelog.md](docs/12_changelog.md) | 12-03 → 12-05 的版本演进与 md5 |
| [docs/13_limitations.md](docs/13_limitations.md) | 能力边界、残余风险、上机前检查 |
| [docs/14_onrobot_quickcheck.md](docs/14_onrobot_quickcheck.md) | **接真机后的快速验证清单（12-05 修订）** |
| [docs/操作手册_官方手册要点.md](docs/操作手册_官方手册要点.md) | 官方手册精华（带页码）：安全/开关机/手柄/状态机/指示灯/错误码表 |
| [docs/部署与环境搭建_全新PC2.md](docs/部署与环境搭建_全新PC2.md) | 全新/重置过的 PC2 从零装起 |
| [docs/故障排查手册.md](docs/故障排查手册.md) | 按现象/按日志关键字的完整故障字典（团队踩坑全集） |
| [docs/代码结构与参数说明.md](docs/代码结构与参数说明.md) | 三个程序怎么配合、每个文件干什么、关键常量与单位 |
| [docs/真机运行记录.md](docs/真机运行记录.md) | 12-03～12-04 每一轮真机运行（成功与失败的原因） |
| [docs/reference/](docs/reference/) | 原始长文档（SOP、runbook、跨放可行性、fast 交接等） |
| [poses/README.md](poses/README.md) | 拍照姿态三套总览 |

---

## 9. 版本校验（核心文件 md5，= 本仓库当前文件）

| 文件 | md5 | 备注 |
|---|---|---|
| `plan_task.py` | `e043ef15073dbfc6f0fb97927e5c9ee9` | 12-05 修订版 |
| `plan_task_cross_shift.py` | `de503d82c7f7898a71c59b24566a776f` | 12-05 修订版 |
| `plan_task_fast.py` | `fd3b0ca289eaee45f6b1c7c7e79c826a` | 12-05 修订版 |
| `fast/plan_task_impl.py` | `5f9fd677df3622b2fde3e2c0cb67118a` | 12-05 修订版 |
| `task_run.py` | `9d182cc775ef75c03b89e2d3baf68ba8` | 12-05 修订版 |
| `task_run_dual.py` | `7fb7bf2b0d89e5336467f44ddf6fc483` | 与 12-04 真机版相同 |
| `plan_dual.py` | `564b36bb7260720ec65ee33ff2b362e1` | 12-05 修订版 |
| `ctrl_hold.py` | `1dc47f033c859d0f2ef3ad3debe32852` | 12-05 修订版 |
| `hand_ctl.py` | `9b66f984e454581220c1aa25085c1163` | 与 12-04 真机版相同 |
| `best_atomw_v3.pt` | `68a9ed6c5b0580bbc7cc5e46ab51e1af` | YOLO v3，与 12-04 相同 |
| `sdk_limits.py` | `fba7101a2e564f646668b554e41274fa` | 12-05 新增 |
| `sort_loop_dual.py` | `a01772dad03240515aa4ac85e55fe12b` | 12-05 新增 |
| `pose_show.py` | `866eb82a2d9369c8d9389c15c241b5ba` | 12-05 新增 |
| `render_pose_show.py` | `ceaecfaa3b7ce0d73c45fa73ea206303` | 12-05 新增 |

- 12-04 真机部署时（18:14）的核心文件 md5 原始记录见 [docs/reference/deploy_ok_2026-12-04_1814.txt](docs/reference/deploy_ok_2026-12-04_1814.txt)。
- `scripts/deploy_to_pc2.sh` 部署时逐项比对开发机与 PC2 的 md5；真机成功轮的代码/日志/计划路径见 `runtime/atom_ctrl/docs/handover_successful_two_hand_runs.md`。

---

## 10. 安全与责任

- 本仓库的"保持器"是**唯一**写 `rt/upper/cmd` 的进程；不要同时起第二个 writer。
- **FSM=2 下停推流 = 上肢失去保持**。任何时候要停保持器，先手柄 `LB+A` 回阻尼；保持器会自动退出。
- 进调试态后升降会变成 `3/3`（固件行为，PC1 托举），不是故障；下沉只发生在回阻尼重新抱闸的瞬间（3–4 mm）。
- 头部没有抱闸，回阻尼后 1–2 分钟会垂到止挡（≈39.9°）；**每次 LB+A 前用手托住头**，下次开机先把头托平。
- 详细红线与应急动作：[docs/02_safety.md](docs/02_safety.md)、`docs/reference/operation_and_safety_sop.md`。

---

## 11. 相比 2026-12-04 冻结版的补充内容

> 本仓库在 12-04 冻结版（commit `b3520c5`）之上并入了 12-05 离线修订与下列交付配套内容；运行行为的变化全部记录在 [docs/12_changelog.md](docs/12_changelog.md) §1.1。

### 11.1 追加内容一览

| 位置 | 内容 | 原因 |
|---|---|---|
| [docs/](docs/) 下 6 份中文文档 + `docs/reference/团队踩坑与文档矛盾_原文.md`、`deploy_ok_2026-12-04_1814.txt` | 见 §8 文档索引 | 面向没有经验的接手人 |
| [docs/14_onrobot_quickcheck.md](docs/14_onrobot_quickcheck.md) | 接真机后的快速验证清单（12-05 修订配套） | 每项带通过判据/回退开关/日志字段 |
| `scripts/install_on_pc2.sh` | **在 PC2 本机安装**（不需要开发机 SSH）：复制 → md5 校验 → 语法检查 → 离线自检 → 写 `deploy_ok.txt`；`WITH_GAINS=1` 同时装增益 | 现场往往只有 PC2 和一个 U 盘 |
| `runtime/atom-w-p2/` + 两个 URDF | 整机网格（31 MB）+ URDF | `deploy_to_pc2.sh WITH_MESHES=1` 与姿态渲染需要 |
| `runtime/atom_calib_clean/atom_skill/tools/{check_board,generate_aruco_board,remote_watch,test_calib_e2e}.py`、`runtime/atom_calib_clean/assets/` | 标定工具与标定板打印文件 | 重新标定要用 |
| `runtime/vision_test/new_robot_check/` | 相机到货检查留档（含左右腕 D405 序列号） | 留档 |
| [poses/](poses/) | 三套拍照姿态（12-05，离线验证） | 展示/宣传用途 |
| `docs/media/` | 真机演示视频（双臂同时抓放） | 交付展示 |
| `bench/speed_sweep.py` | 速度配方扫描脚本（12-05 离线提速用） | 复现离线 20 s/轮配方 |

### 11.2 读快速开始之前请知道的四件事

1. **单臂基线请用 `plan_task_fast.py --algo fast`**（§6 的示例就是它，12-04 多轮真机成功）。本仓库的 `plan_task.py`（12-05 修订版）默认 `--hover-offset 145` 会**在进近前插入一段 `pre_hover` 绕行**——该方案只在 12-04 21:27 上过一次真机（结果空手、被「没夹到」关卡拦下），**没有成功记录**。要复现与冻结版相同的进近路径，加 `--hover-offset 100`（不插绕行）。§1 表里「单臂慢速基线」那两轮（12-04 18:10、18:22）实际跑的是 18:14 版规划器（即 `runtime/atom_ctrl/legacy/atom_sorting/scripts/plan_task.py`）。
2. **跨放用 `plan_task_cross_shift.py` 或 `plan_dual.py --cross-place`**，实测配方是 `--grasp-offset 30,15 --approach-yaw-deg 10 --side-offset 100 --hover-offset 100 --hover-shift-y 20/40`（12-04 三轮右臂 + 23:11 双臂顺序）。早于 20:30 的偏置/悬停建议都已过时。
3. **开跑前清掉上次的中止文件**：`rm -f /tmp/atom_task_abort /tmp/atom_task_continue`（`/tmp/atom_task_abort` 存在时执行器拒绝启动）。§6 已含「把头摆到观察位」一步。`--stop-after` 可填 `preshape / approach（别名 pre）/ insert / pick（=短抬之后）/ place`，都是「该相位做完后暂停」。
4. `WITH_MESHES=1` 现在可用（本仓库已补齐网格与 URDF）；`runtime/atom_ctrl/test_validate_move.py` 是 12-03 版保持器的单元测试，按旧常量（3 °/s、5°）写死，对现行保持器会报 3 项失败，属预期，保持器行为以四套离线自检为准。

### 11.3 脱敏说明

仓库中 11 个**非运行时**文件做过文本替换（运行代码、配置、模型、计划逐字节未动）：

| 替换内容 | 涉及文件 |
|---|---|
| 厂商默认 Wi-Fi 密码 → 「见《用户手册》」 | `docs/reference/operation_and_safety_sop.md`、`runtime/atom_ctrl/docs/operation_and_safety_sop.md`、`runtime/atom_sorting/docs/operation_and_safety_sop.md` |
| 团队开发机的用户目录路径 → `<开发机用户目录>` | `docs/reference/ssh_setup.md`、`runtime/atom_sorting/docs/ssh_setup.md` |
| 团队工作区的绝对路径 → `<团队工作区>` | `docs/reference/grasp_integration_handover.md`、`research/proto_fk.py`、`research/proto_fk2.py`、`research/proto_ik.py`、`research/cross_check/cross_clearance.py`、`research/cross_check/env_sweep.py` |

任何账号、密码（App 登录、机器人 Wi-Fi、底盘触摸屏、PC2 远程桌面）都不在本仓库中，请查随机文档；官方手册与本文档不一致时，以官方手册为准。

---

## 12. 来源与致谢

本仓库由 2026-12-03～12-05 多个会话的成果合并：控制/保持器会话、抓取-放置全流程会话、感知/规划加速会话、双臂/跨放会话、跨侧可行性会话、12-05 离线深度检查与提速会话、拍照姿态会话。原始长文档与实测日志保留在 `docs/reference/` 与 PC2 `~/atom_ctrl/logs/`（已拉取到开发工作区）。代码按"能跑优先、可回退、可审查"的原则组织，未做与实测无关的重构。

演示视频由团队 2026-12-07 真机录制。

---

*本仓库为团队参赛/研发成果存档，未附开源许可证；引用或复用前请先与作者联系。*
