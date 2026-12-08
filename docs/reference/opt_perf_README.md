# 感知 / 规划算法加速（opt_perf）

> 目标：在不干扰另一会话实机运行的前提下，压缩"感知 → 3D → IK → 路径检查 → 计划"的耗时；
> 旧实现归档为 `legacy/` 作为退化版；新实现默认与旧版**计划逐位一致**。
>
> **给另一会话的部署交接：`HANDOVER_opt_perf_to_pc2_2026-12-04.md`**（含 PC2 部署/冒烟/真机/回退步骤）。

---

## 0. v2 重基（2026-12-04 18:14 现网版 = 16:56 + 速度上限 12→16）

- 基线从 15:17 更新到 **18:14 现网 `plan_task.py`**（md5 `11662f82...`；相对 16:56 只改了速度上限
  12→16，与保持器 fine8/transit16/abs20 对齐），15:17 旧版在 `legacy/archive_1517/`，16:56 在 `legacy/archive_1656/`；
- 合并了现网新特性：**`--arm left` 左臂镜像**、`TM=--table-margin` 真正生效、
  `BOTTLE_LIFT_TOL_MM=-10`、`q_home` 回位点夹限位、短抬段肘角放开到 0~110°；
- 新增**规划侧告警（不改轨迹/不改 ok）**：
  - P4：`hips < 515 mm` 时 WARN，写入 `state.hips_low_warn`；
  - P5：桌面倾斜 >5° / cvol 内点率 <0.35 / detect 与 cvol 在瓶轴处 z 差 >15 mm 时 WARN，
    写入 `table.warnings`；
- 新增**执行器 P2 补丁**：`patches/task_run_p2_gate_holding.patch`（≥2 指仍被挡才继续），
  只交付 patch，未改现网 `task_run.py`；
- `fast`/C++ 在右臂、左臂、`--grasp-offset 30,20`、`--approach-yaw-deg 10` 五组场景下，
  与 18:14 现网计划 **JSON 逐位一致**（最大差 ≤3e-13）；
- 2026-12-04 18:43 另一会话已把 `plan_task_fast.py + fast/` 部署到 PC2，18:46 用 fast v2 跑通一轮：
  TASK-DONE 84.25s，max 跟踪 1.43°、p90 1.23°、0 拒收（offset 30,15 → 真实 ≈175/1.7）。

---

## 1. 目录

| 路径 | 作用 |
|---|---|
| `plan_task_fast.py` | 入口。参数与 `plan_task.py` 完全一致，多一个 `--algo fast|turbo|cpp|legacy` |
| `fast/kinematics_fast.py` | 标量 FK / 雅可比 / DLS-IK（与 AtomKinematics 同 API；可选 C++ 热核） |
| `fast/collision_fast.py` | 批量 FK、包络点云、桌面/障碍判定、自碰撞（对应 `seg_check` / `SCC.check_path`） |
| `fast/pipeline_fast.py` | 感知前后处理：平面/瓶轴 RANSAC 向量化、YOLO 实例缓存、PoseReader 复用 |
| `fast/plan_task_impl.py` | 由 `plan_task.py` 生成的快路径实现（唯一的 fast 规划源码） |
| `plan_daemon.py` / `plan_client.py` | 常驻规划进程：每瓶不再重复付 Python/torch/YOLO 加载 |
| `start_task.py` / `start_task.sh` | **一键启动层**：规划→预检→全程执行，无中途检查点 |
| `plan_dual.py` / `task_run_dual.py` | 双臂一次规划 / 同时抓原型（同时优先，碰撞回退顺序） |
| `sort_loop_fast.py` | 可选：在原 `sort_loop` 外接常驻规划进程，执行器/状态机原样复用 |
| `cpp/` | C ABI 的 IK 热核（zig 编译）、构建脚本与实测报告 |
| `legacy/` | 18:14 现网版快照（含 md5），`--algo legacy` 可运行；15:17/16:56 在 `archive_1517/`、`archive_1656/` |
| `patches/` | 执行器 P2 `gate_holding` 补丁 + 离线验收（不改现网 task_run） |
| `bench/validate_equiv.py` | 三档模式 × 多采集的等价性 + 安全检查报告 |
| `bench/bench_cycle.py` | 端到端单瓶规划周期基准 |
| `bench/results/` | 实测报告与日志 |
| `scratch/` | 原型与调试脚本（不参与运行） |

---

## 2. 优化了什么

### 2.1 规划侧

| 热点 | 旧实现 | 新实现 | 加速 |
|---|---|---|---|
| FK + 几何雅可比 | 7 次 4x4 SE3 连乘 + `make_se3/rot_axis` | 标量 3x3 递推，直接产出 6x7 J | **~11×**（0.19→0.017 ms） |
| DLS-IK | 每次迭代构造 4x4 / 多次 numpy 小调用 | 复用标量 FK/Jacobian；保留原 inv/零空间公式 | **~4×**（难例 90→22 ms） |
| IK 热核 | 纯 Python | C ABI + zig 编译，ctypes 调用；`fast` 默认启用，失败自动回退 Python | **~111×**（20.8→0.19 ms/次） |
| 路径检查 `seg_check` | 每个采样逐点 Python 循环 + 每点 `tz_at/hmap_h` | n+1 个采样一次批量 FK；包络点/桌高/障碍查询全部 NumPy 向量化 | **~22×**（1.5s→0.07s/规划） |
| 自碰撞 `SCC.check_path` | 每个采样重建球链、逐对求距离 | 批量球心 + 成对距离广播 | **~22×**（12.4→0.55 ms/条路径） |
| IK 候选 | 每个 `choose` 先解完全部 seed 再排序 | `fast` 保序；`turbo` 惰性 yield | turbo 再省 ~0.04s（C++） |

数值等价：
- 标量 FK/Jacobian 与旧版差 `≤3.3e-16`；
- 批量包络点与旧 `envelope` 差 `≤1.1e-13 mm`；
- 自碰撞 50 条随机路径最小距离**完全一致**；
- 桌面/障碍指标（净空、穿桌/穿障计数）**逐位一致**。

### 2.2 感知侧

| 热点 | 处理 |
|---|---|
| 桌面平面 RANSAC（300 次循环） | 保留逐次 `rng.choice` 的**同一 RNG 顺序**，候选评估批量化 |
| 瓶轴圆拟合（300 次循环 + 每次 3 点 lstsq） | 同上；三点外接圆闭式解 + 批量内点统计 |
| YOLO 模型 | 进程内按权重路径缓存；daemon 下只加载一次 |
| DDS PoseReader | daemon 内复用，省掉每次 0.8s 建 participant |

结果与旧版**完全一致**：3 个采集的所有检测框、平面法向/高度、每个瓶的轴心/半径/z 范围逐位相同。
YOLO 推理参数可通过环境变量做 A/B（默认全部关闭，保持旧调用）：
`ATOM_YOLO_HALF=1`、`ATOM_YOLO_IMGSZ=640`、`ATOM_YOLO_DEVICE=0`、`ATOM_YOLO_INFER_MODE=1`。

### 2.3 端到端

`plan_daemon.py` 把每瓶重复的 Python 启动 + torch/ultralytics 导入 + YOLO 权重加载
（约 5.5~6 s）变成只付一次；之后每瓶只跑感知 + 规划。

---

## 3. 实测结果

测试机：Windows 11 / Python 3.12 / RTX 本地环境；同一采集、同一参数、`--offline`。
报告见 `bench/results/cycle_report.md`、`equiv_report.md`、`equiv_report_offset3020.md`、`equiv_report_left.md`；C++ 细节见 `cpp/README.md`。

### 3.1 单瓶规划周期（2 个采集 × 3 次）

| 跑法 | 首次/冷启动 | 稳态中位 | 稳态最小 |
|---|---|---|---|
| legacy 子进程 | 9.23 s | 9.23 s | 7.64 s |
| fast 子进程（C++） | 6.70 s | 6.70 s | 6.49 s |
| turbo 子进程（C++） | 6.20 s | 6.20 s | 5.93 s |
| **fast 常驻进程（C++ 保序）** | 5.38 s | **0.34 s** | 0.30 s |
| **turbo 常驻进程（C++ 惰性）** | 5.29 s | **0.28 s** | 0.27 s |

> 稳态 = 同一常驻进程内第 2 瓶以后；不含真机取帧/相机 warmup。
> 真机上取帧约 0.4~1.5 s（取决于是否复用 PoseReader），仍远低于旧版每瓶 9 s。

### 3.1b 直观对比（按“旧版 PC2 实机感知规划约 40 s”估算）

| 口径 | 旧版 | 新版 fast 常驻（C++ 保序） | 变化 |
|---|---|---|---|
| 单瓶感知+规划 | ~40 s（用户记忆，本地无原始日志） | 本机离线 **0.34 s**；PC2 含取帧估算 **1~3 s** | 约 **13~40×** 更快 |
| 单瓶总周期（规划 + 81 s 臂运动） | ~121 s | ~82~84 s | 每瓶省 **~37~39 s（约 31%）** |
| 一轮 5 瓶 | ~605 s | ~410~420 s | 约省 **3 分钟** |

> 说明：本地归档没有 40 s 的原始时间戳；能查到的是“臂运动 240 s / 81 s”和“规划 74 s（旧 240 s）”
> 这些**运动时长**口径。若 40 s 指的是 PC2 上 `plan_task` 从启动到出计划的墙钟，它与旧版构成
> （torch 冷启动 + YOLO 加载 + 相机 warmup 重试 + 原 IK）是吻合的；我们本机旧版 8.7 s，
> PC2 CPU/取帧更慢时到 40 s 合理。真机上以实际 `time` 输出为准。

### 3.2 计划等价性

| 场景 | legacy（18:14） | fast（C++ 保序） | turbo |
|---|---|---|---|
| `scene_125706` 右臂 | ok=True，16 段 | 最大差 **4.3e-14**，超差字段 **0** | ok=True，最大差 8.3 |
| `live_capture_121417` 右臂 | ok=True，16 段 | 最大差 **5.7e-14**，超差字段 **0** | ok=True，最大差 8.1 |
| `live_capture_121417 --arm left` 绿瓶 | ok=True，16 段 | 最大差 **5.7e-14**，超差字段 **0** | ok=True，最大差 7.1 |
| `scene_125706 --grasp-offset 30,20` | ok=True，16 段 | 最大差 **1.1e-13**，超差字段 **0** | ok=True，最大差 10.3 |
| `scene_125706 --approach-yaw-deg 10` | ok=True，16 段 | 最大差 **3.0e-13**，超差字段 **0** | ok=True（需复核净空） |
| `scene_132432` | BLOCK（竖直面误拟合） | 同样 BLOCK | 同样 BLOCK |
| `planonly_150740` | BLOCK（目标已在篮内） | 同样 BLOCK | 同样 BLOCK |

**结论：`--algo fast`（C++ 或 Python 回退）与 18:14 现网计划逐位一致（差异仅浮点末位，JSON 完全相同），可直接替换上机；左臂同样成立。**

`--algo turbo` 会在多解时落到不同的等效关节解，计划数值不同但 `ok` 状态一致；
使用前必须按 `SAFETY_REVIEW.md` 复核每段净空。

---

## 4. 怎么用

### 4.1 离线复现（本地）

```bash
export ATOM_ROOT=<repo>/work/offline_pc2/atom_sorting
export ATOM_SDK_CFG=<repo>/work/ctrl_1920/official
export ATOM_YOLO=<repo>/work/offline_pc2/atom_sorting/models/best_atomw_v3.pt

# 保真加速（推荐）
python plan_task_fast.py --algo fast --offline \
  --capture-dir <repo>/work/scene_125706 --out /tmp/plan_fast

# 最快（计划可能不同）
python plan_task_fast.py --algo turbo --offline \
  --capture-dir <repo>/work/scene_125706 --out /tmp/plan_turbo

# 退化版
python plan_task_fast.py --algo legacy --offline \
  --capture-dir <repo>/work/scene_125706 --out /tmp/plan_legacy
```

### 4.2 PC2 真机（规划侧）

```bash
# 与原命令只差脚本名 + --algo fast
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task_fast.py \
  --out ~/atom_ctrl/plans/task_$(date +%H%M%S) --speed 6 --transit-speed 12
```

`plan_task_fast.py` 里 `--algo` 默认 `fast`，其余参数与 `plan_task.py` 完全一致；
输出 `task_plan.json` 字段、`plan_review.py` 审查方式、`task_run.py` 执行方式都不变。

### 4.3 常驻规划（端到端最省）

```bash
# 单次调试
python plan_client.py --offline --capture-dir <cap> --out /tmp/plan_daemon

# 多瓶循环（替换原 sort_loop.py；执行器仍走 task_run.py，未改动）
ATOM_PLAN_DAEMON=1 \
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/sort_loop_fast.py \
  --max-bottles 5 --target-cls orange_bottle \
  --plan-python ~/miniforge3/envs/Atom/bin/python \
  --exec-python ~/atom_calib_clean/.venv/bin/python \
  --plan-args "--speed 6 --transit-speed 12 --grasp-offset 30,20" \
  --exec-args "--go"
```

- `ATOM_PLAN_DAEMON=0` 恢复"每瓶新起子进程"。
- daemon 规划失败/崩溃时，`sort_loop_fast.py` 按原状态机累计失败，不会吞错。
- 执行器、保持器、关卡、护栏全部保持原样。

### 4.4 一键启动（无中途检查点）

```bash
# PC2：规划→预检→全程执行；不会加 --stop-after
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/start_task.py \n  --target-cls orange_bottle --arm right --grasp-offset 10,0 --speed 8 --transit-speed 16

# 只看计划 / 只预检
... start_task.py --plan-only
... start_task.py --dry-run
```

> 保持器/FSM 必须已经是 HOLD/FSM=2；启动层不启动、不停止保持器。
> 安全关卡仍会停；中止仍用 `touch /tmp/atom_task_abort`。

### 4.4a 悬停点/拇指压瓶盖修正

`--side-offset` 保持 100（最后侧入），新增 `--hover-offset` 默认 145：
规划器会插入 `transit->pre_hover`（高位横移到 145）→ 竖直下降 → 横移回原 `pre_approach` → 原 100 mm 侧入。
原 `pre_approach/grasp` 关节解不变，所以投放/回程分支不变。20:05/20:16 现场两轮即因 100 mm 名义值
实际距真实瓶轴只有 ~62 mm，拇指投影压瓶盖；本地 `cap_201442` 右绿跨蓝 full plan + `sim_exec` 已通过。
详见 HANDOVER §3d。

### 4.5 双臂一次规划 / 同时抓（原型）

```bash
# 一次规划右橙+左绿，自动判断 simultaneous/sequential
python plan_dual.py --out /tmp/dual --right-offset 30,15 --left-offset 0,0
# 同时执行（原型；先低速/空载）
~/atom_calib_clean/.venv/bin/python task_run_dual.py --plan /tmp/dual/dual_plan.json --go
```

> `task_run_dual.py` 未实现重力下垂闭环校正，先低速验证；碰撞/段不齐会自动回退 sequential，
> 单侧无解会自动退化为该侧单臂执行。
>
> 对侧摆放（跨放）用一键开关（自动交换类别/offset/速度，需 `plan_task_cross_shift.py`）：
> ```bash
> python plan_dual.py --cross-place --capture-dir <采集> --out /tmp/dual_crossB --offline
> ```
> B 场景实测投放段双臂净空 −29.2mm（H=550/D220），会回退 sequential；不设 HIPS/EDGE 时 −36.7mm。
> 跨抓（右臂去左/左臂去右）实测 `lift->transit` 自碰 −32/−30mm，固定腰/现有模板下不可行；
> **腰是上肢第 0 轴，不是下肢**；当前 `MOVE_GROUPS` 故意不开放腰，所以跨抓不能靠“开下肢”解决。
> 若只是“左瓶进右篮”，用左臂跨放即可。

### 4.6 安全审查与基准

```bash
python bench/validate_equiv.py --captures <cap1> <cap2> ...
python bench/bench_cycle.py --captures <cap1> <cap2> --iters 3
```

---

## 5. 回退

| 场景 | 做法 |
|---|---|
| 想完全回到旧版 | `--algo legacy`，或继续用原 `plan_task.py`（未改动） |
| fast 出问题 | 删掉/停用 `opt_perf/`，`grasp_integration/plan_task.py` 仍是原文件 |
| 不想用常驻进程 | `ATOM_PLAN_DAEMON=0` 或继续用原 `sort_loop.py` |
| 旧文件对照 | `legacy/manifest.md5` + `legacy/atom_sorting/` |

**没有修改** `work/grasp_integration/plan_task.py`、`task_run.py`、`ctrl_hold.py`，
也没有修改 `work/offline_pc2/atom_sorting/` 的任何文件；另一会话的实机流程不受影响。

---

## 6. C++ 热核（已实现/已实测，`fast` 默认启用）

本机通过 Clash 代理安装了 `ziglang`，已把 `cpp/fast_kernels.cpp` 编译成 C ABI DLL，
用 ctypes 接入（不绑定 Python ABI，PC2 上可用同一份源码重新编译）。

- 单次 IK：**0.19 ms（C++） vs 20.8 ms（Python fast）≈ 111×**；
- 规划内 IK 总耗时：0.9 s → **~0.015 s**；
- **修复零空间参考 bug 后**：200 个随机难例 **0 失配**，q 差 4.3e-12；
- `fast` 用 C++ + 保序候选，计划与旧版**仍逐位一致**（右臂/左臂/偏置/斜进近五组场景，
  最大差 4e-14~3e-13，JSON 无差异）；
- `fast` 常驻进程稳态 **0.34 s/瓶**，`turbo`（惰性候选）**0.30 s/瓶**（offline 采集）。

回退：
- C++ 库缺失/导入异常/数值异常 → 自动回退纯 Python，计划不受影响；
- `FAST_IK_CPP=0` 强制 Python；
- `--algo cpp` 是 `fast` 的别名（显式要求 C++）。

编译/接入/验收细节见 `cpp/README.md`。

---

## 7. 已知边界

- `fast` 的"逐位一致"依赖 IK 候选**保序**（`PLAN_LAZY=0`）与 C++/Python 同一套 `ik_arm` 公式；
  若上游 `plan_task.py` 改了 IK/候选逻辑，需要重跑 `bench/validate_equiv.py`。
- `turbo` 的计划与旧版不同，属"算法改良"路径，必须按 `SAFETY_REVIEW.md` 复核后再上机。
- 常驻进程的 DDS 实时链路（真机取帧、FSM 状态）只在离线等价性上验证过；
  真机首次使用请先用 `--algo fast` 子进程模式跑通，再切 daemon。
- 感知的 YOLO 实例缓存只对"同进程多次规划"有效；单次子进程模式收益主要是 RANSAC 向量化。
- C++ 库是平台相关产物；PC2 上必须用 `cpp/build.py` 重新编译，不能直接拷 Windows DLL。


---

## 8. 现场 P1-P8 对照（2026-12-04 17:10 交接）

| 项 | 状态 | 本次做了什么 |
|---|---|---|
| P1 虎口抓 | ✅ 18:46 fast 深推成功 | `fast_hukou_184539`（fast v2）offset 30,15：`GRASP-POSE-ACTUAL 205.0/16.7`（相对偏置目标）→ 真实 ≈175/1.7，3 指+拇指，TASK-DONE 84.25s；15:02 右臂 40,20 则真实 ≈164/1.2 |
| P2 保持闸门单指误报 | ✅ 现网 18:09 已修 | 当前 `task_run.py` 已用 `need=min(2,len)`；`patches/` 仅 7aacba 历史留档 |
| P3 j2 29056 | ❌ 需硬件/增益实验 | 建议先拿码表，再做 kp 400/600/800 × 6/12 vs 8/16 小矩阵 |
| P4 hips 下沉 | ✅ 规划侧告警 | `hips<515` 打印 WARN + `state.hips_low_warn`；不改轨迹/ok |
| P5 桌面平面不稳 | ✅ 规划侧告警 | 倾斜>5°/内点率<0.35/detect-vs-cvol 瓶轴 z 差>15 mm 打印 WARN + `table.warnings` |
| P6 肘角 15° 下限 | ❌ 未改 | 仍靠挪瓶；降下限需重新验证近奇异 |
| P7 捏力/闭合角 | ❌ 不在规划范围 | 与手部 kp/闭合角、闸门阈值联动 |
| P8 速度 8/16 | ❌ 等 P2/P3 | 建议先只提 transit |

> P4/P5 告警只提示、不改变 `ok`；是否 BLOCK 由现场按 SOP 决定。P2 现网已在 18:09 自行修复，
> 不要再套旧 patch。成功轮与现网逐项对照见 `ANALYSIS_success_runs_vs_current.md`。
