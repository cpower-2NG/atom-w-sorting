# 交接：感知/规划优化版（opt_perf v2）→ 另一会话 / PC2

> 日期：2026-12-04 18:5x
> 本会话状态：**未直接部署/运行、未改现网 `plan_task.py`/`task_run.py`**；
> 另一会话已于 18:43 把 `plan_task_fast.py + fast/` 部署到 PC2，并用 fast 版跑通一轮。
> 现网 PC2：
> - `~/atom_ctrl/plan_task.py` md5 `11662f82`（18:14，未改）；
> - `~/atom_ctrl/plan_task_fast.py`、`~/atom_ctrl/fast/` 已部署（18:43，与本地 md5 一致）；
> - `~/atom_ctrl/cpp/` 尚未部署/编译，fast 目前走 Python 回退；
> - 最新 fast 轮 `fast_hukou_184539`：TASK-DONE。
>
> 19:40 追加：`plan_dual.py` 增加 `--cross-place` 一键跨放开关（自动交换类别/offset/速度）；
> 腰属于上肢 index 0，不是下肢；当前保持器故意不开放腰，跨抓仍不做。
>
> 20:40 追加：悬停点外移 `--hover-offset 145`（本地已改 `plan_task.py` / fast / cross-shift，未部署）；
> 20:05/20:16 右绿空手/压盖问题见 §3d。

---

## 0. 最新两轮真机结果（fast v2 已跑通）

最新一轮（只读日志核对）：

| 项 | 18:37 `hukou_r_183645`（原版） | 18:46 `fast_hukou_184539`（fast v2） |
|---|---|---|
| 规划器 | `plan_task.py` | **`plan_task_fast.py`**（source 已确认） |
| 速度 | fine 8 / transit 16 | fine 8 / transit 16 |
| `--grasp-offset` | 30,15,0 | 30,15,0 |
| `GRASP-POSE-ACTUAL`（相对偏置目标） | 205.1 / 17.0 | 205.0 / 16.7 |
| 换算真实手系 | ≈175.1 / 2.0 | ≈175.0 / 1.7 |
| 接触 | `[true,true,false,true]` + 拇指 | `[true,true,false,true]` + 拇指 |
| 保持器拒收/降速 | 0 | 0 |
| 结果 | TASK-DONE 87.59 s | **TASK-DONE 84.25 s** |

结论：
- **深推已成功**：offset 30,15 把真实手系从名义 205/17 推到 ≈175/2；
- `GRASP-POSE-ACTUAL` 的 205 是**相对偏置目标**，不是真实瓶轴；真实深度 = `205 - offset_x`、`17 - offset_y`；
- fast v2 已接管规划，计划/执行链路正常；这轮没有保持器拦截、j2 也未报警。

### 0.1 18:46 fast 轮可改进的点

| 项 | 数据 | 建议 |
|---|---|---|
| 跟踪误差 | max **1.43°**，p90 **1.23°**（19 段） | 8/16 保持，不需要降速 |
| 中指接触 | `finger_contact [true,true,false,true]`，中指实测 76.6°（cmd 75°） | 下一轮只改一个变量：`--grasp-offset 35,15`（X 再深 5mm），看中指是否接触；不要同时改 Y |
| 松手 | `RELEASE-STUCK-IGNORED` 通道[2]（中指），最终全开 | 可接受，继续观察 |
| P5 平面 | `table.warnings=['倾斜 5.3° >5°']` | 只告警；若下一轮仍 5°+，考虑重新取帧/固定桌面模型 |
| hips | 516.3 mm（>515，无 P4 警告） | 正常 |
| 规划耗时 | fast Python 回退（PC2 无 cpp/build） | 若要更快再编译 C++，不影响计划 |

---

## 1. 这个优化版是什么

目标：在不改变计划语义/安全判定的前提下，压缩感知 + 规划算法耗时。

| 模式 | 感知 | 路径检查/自碰撞 | IK | 候选顺序 | 计划与现网 |
|---|---|---|---|---|---|
| `fast`（默认） | 快（结果逐位相同） | 快（指标逐位相同） | **C++ 热核**；无库回退 Python | 保序（旧版顺序） | **逐位一致** |
| `turbo` | 快 | 快 | C++ 热核 | 惰性 | 可能不同（多解） |
| `cpp` | 同 `fast` | 同 `fast` | C++ | 保序 | 同 `fast`（别名） |
| `legacy` | 旧 | 旧 | 旧 | 旧 | 18:14 现网版（归档） |

加速点：
- FK/雅可比：标量 3x3 递推，约 11×；
- DLS-IK：C ABI 热核，单次约 **0.19 ms vs 20.8 ms（约 111×）**；
- `seg_check` / 自碰撞：n+1 采样一次批量 FK + 向量化，约 22×；
- 感知 RANSAC：保持旧 RNG 顺序、批量内点统计；YOLO 实例缓存；
- 常驻进程：省掉每瓶 Python/torch/YOLO 加载约 5~6 s。

实测（本机离线，2 采集 ×3 次）：

| 跑法 | 每瓶规划 |
|---|---|
| 旧版子进程 | 9.23 s |
| fast 子进程 | 6.70 s（主要是启动） |
| **fast 常驻进程** | **0.34 s 中位 / 0.30 s 最小** |
| turbo 常驻进程 | 0.28 s 中位 / 0.27 s 最小 |

---

## 2. 等价性/安全证据（已完成）

`fast`（C++ 或 Python 回退）与 18:14 现网 `plan_task.py` 对比：

| 场景 | 最大数值差 | 超差字段 |
|---|---|---|
| `scene_125706` 右臂 | 4.3e-14 | 0 |
| `live_capture_121417` 右臂 | 5.7e-14 | 0 |
| `live_capture_121417 --arm left` | 5.7e-14 | 0 |
| `--grasp-offset 30,20` | 1.1e-13 | 0 |
| `--approach-yaw-deg 10` | 3.0e-13 | 0 |

- `fast` 默认 `PLAN_LAZY=0`，候选集合/排序/去重与旧版一致；
- 感知 RANSAC 保留旧版逐次 `rng.choice` 的 RNG 顺序；
- 20 **0 个随机 IK 难例 0 失配**，q 差 4.3e-12（C++ 修复零空间参考 bug 后）；
- `fast` 只是规划器：仍然只读 DDS/相机，**不创建 DataWriter、不下发运动指令**；
- 执行器 `task_run.py` / 保持器 `ctrl_hold.py` 未改、未接。

P4/P5 只加告警（不改轨迹/ok）：
- `hips<515` → 日志 WARN + `state.hips_low_warn`；
- 桌面倾斜>5° / cvol 内点率<0.35 / detect-vs-cvol 瓶轴 z 差>15mm → WARN + `table.warnings`。

---

## 3. 部署到 PC2（建议新目录，不覆盖现网）

### 3.1 复制文件

从本机 `work/opt_perf/`：

```bash
scp -r work/opt_perf/fast \
        work/opt_perf/plan_task_fast.py \
        work/opt_perf/plan_daemon.py \
        work/opt_perf/plan_client.py \
        dobot-pc2:~/atom_ctrl/
```

- **不要**覆盖 `~/atom_ctrl/plan_task.py`、`task_run.py`、`ctrl_hold.py`；
- `fast/` 目录必须与 `plan_task_fast.py` 同级（`plan_task_fast.py` 自带路径推导）；
- 可选：`sort_loop_fast.py` 也一起传（它只是外层循环，执行器仍走 `task_run.py`）。

### 3.2 先跑离线冒烟（不碰相机）

用 PC2 上任意已有采集（`--capture-dir`），对比原版与 fast 的 `task_plan.json`：

```bash
cd ~/atom_ctrl
~/miniforge3/envs/Atom/bin/python plan_task_fast.py \
  --algo fast --offline \
  --capture-dir <某个已有采集目录> \
  --out /tmp/plan_fast_smoke

~/miniforge3/envs/Atom/bin/python plan_task.py \
  --offline --capture-dir <同一采集> --out /tmp/plan_orig_smoke
```

期望：`ok`/段数/航点一致；`fast` 只多 `state.hips_low_warn`、`table.warnings` 两个字段。

### 3.3 真机规划（同一套参数，只多 `--algo fast`）

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task_fast.py \
  --algo fast \
  --out ~/atom_ctrl/plans/hukou_r_$(date +%H%M%S) \
  --target-cls orange_bottle \
  --speed 8 --transit-speed 16 \
  --grasp-offset 10,0
```

- `--algo fast` 是默认；显式写便于日志追溯；
- 输出 `task_plan.json` 字段/执行器/`plan_review.py` 完全兼容；
- 先 `--speed 6 --transit-speed 12` 验证一次，再提 8/16（这轮 8/16 已成功，可按现场决定）。

### 3.4 C++（可选，最快）

不编译也能用（自动回退 Python fast）。要启用 C++：

```bash
# PC2 上（需能 pip；Clash/代理按现场）
~/miniforge3/envs/Atom/bin/python -m pip install ziglang
cd ~/atom_ctrl
~/miniforge3/envs/Atom/bin/python cpp/build.py
# 产物：cpp/build/fast_kernels.so
```

`fast/kinematics_fast.py` 在 `FAST_IK_CPP=1`（默认由 `--algo fast` 设置）时优先调 C++；
库缺失/异常自动回退 Python。**Windows DLL 不能直接拷到 PC2**，必须在 PC2 重编。

可选常驻进程（端到端省启动）：

```bash
# 单次
~/miniforge3/envs/Atom/bin/python plan_client.py --offline --capture-dir <cap> --out /tmp/pd

# 循环（执行器仍走 task_run.py）
ATOM_PLAN_DAEMON=1 ~/miniforge3/envs/Atom/bin/python sort_loop_fast.py \
  --max-bottles 5 --target-cls orange_bottle \
  --plan-python ~/miniforge3/envs/Atom/bin/python \
  --exec-python ~/atom_calib_clean/.venv/bin/python \
  --plan-args "--speed 8 --transit-speed 16 --grasp-offset 30,15" \
  --exec-args "--go"
```

---

## 3b. 一键启动层 `start_task.py`（新增）

目标：一条命令完成 **规划 → 执行器预检 → 全程执行**，**不添加 `--stop-after`/`--from`**，
不在任何相位停下来等人；安全闸门、保持器、手部关卡、`/tmp/atom_task_abort` 全部保留。

### 部署

把 `start_task.py` 复制到 `~/atom_ctrl/`（与 `plan_task_fast.py`、`task_run.py` 同级）：

```bash
scp work/opt_perf/start_task.py dobot-pc2:~/atom_ctrl/
```

可选：`start_task.sh` 只是桌面/快捷方式包装，调用同一个 Python。

### 用法

```bash
# 默认：右臂橙瓶、offset 30,15、fine8/transit16、规划优先 plan_task_fast.py --algo fast
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/start_task.py

# 显式参数
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/start_task.py   --target-cls orange_bottle --arm right   --grasp-offset 10,0 --speed 8 --transit-speed 16

# 只规划
... start_task.py --plan-only
# 规划 + 执行器 dry-run（不 --go）
... start_task.py --dry-run
# 左臂
... start_task.py --arm left --target-cls green_bottle --grasp-offset 0,0
```

### 行为

1. 检查锁 `/tmp/atom_task_launch.lock`，避免两个启动层同时跑；`--force` 可忽略；
2. 调用 `plan_task_fast.py`（存在时）`--algo fast`；不存在则回退 `plan_task.py`；
3. 解析 `task_plan.json`：
   - `ok=False` / 无计划 → 退出码 3；
   - `state.hips_low_warn=True` 默认**预检阶段拒绝**（`--allow-low-hips` 可强制）；
   - `table.warnings` 只打印，不阻断；
4. 调 `task_run.py --plan ...` 做 dry-run 预检（保持器 HOLD/FSM=2/17 轴/推流等由它检查）；
5. 预检通过后 `task_run.py --plan ... --go --auto-retreat`，**没有 `--stop-after`**；
6. 日志：
   - `~/atom_ctrl/logs/launch_<时间>.log`（总）
   - `..._plan.log` / `..._exec.log`（子进程）
7. 退出码：0 成功；2 预检/hips；3 规划；4 执行失败；130 中断。

### 安全边界

- **不启动/不停止保持器、不切 FSM**；要求现场已经是 HOLD + FSM=2。预检不通过就停在“未动”状态。
- 不做任何 `--stop-after`；但 task_run 的安全关卡仍会让异常停止，这是必须的。
- 中止：`touch /tmp/atom_task_abort`；启动前若存在该文件会拒绝启动。

---

## 3c. 双臂一次规划 / 同时抓（原型）

新增：
- `plan_dual.py`：同一帧/同一场景，一次规划右+左；右橙→红、左绿→蓝；
- `task_run_dual.py`：双臂同时执行原型；mode=simultaneous 时用保持器一条 move 同时带
  `left_arm`+`right_arm`，双手用同一个 HandCommander 同时闭合/张开；mode=sequential 时
  直接调两次 `task_run.py --go`（无 `--stop-after`）。

### 规划

```bash
# 现场：抓一帧，规划右橙 + 左绿
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_dual.py   --out ~/atom_ctrl/plans/dual_$(date +%H%M%S)   --right-offset 30,15 --left-offset 0,0   --speed 8 --transit-speed 16 --dual-clearance 35
```

输出：
- `right/task_plan.json`、`left/task_plan.json`、`dual_plan.json`；
- `dual_plan.json.mode`：`simultaneous`（16 段全部成对且双臂净空 ≥35mm）或 `sequential`（碰撞/段不齐回退）；
- 每对段记录 `dual_clearance`（球链最小距离）。

本地离线验证（两个采集）：
- `scene_125706` / `live_capture_121417`：16 段全部成对，最小双臂净空 **201mm**，mode=simultaneous；
- 把 `--dual-clearance` 故意设 500：正确回退 sequential。

### 执行（原型，先离线/低速）

```bash
# 只预检（仍要求保持器 HOLD/FSM=2；不发送运动）
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run_dual.py   --plan <dual_plan.json>

# 真正执行（无 --stop-after；simultaneous 失败/预检不过可回退 sequential）
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run_dual.py   --plan <dual_plan.json> --go
```

重要限制：
- **`task_run_dual.py` 是原型，没有实现 task_run 的重力下垂闭环校正**；路径直接用规划 q0/q1。
  第一次实机务必 `--speed 6 --transit-speed 12`、空载/低速、人在急停旁；
- simultaneous 时任何一段 ABORT/REJECTED、任一手接触不足/滑出，立即停止，不自动回退已运动段；
- 预检失败且**尚未运动**时，默认回退 sequential（`--no-fallback` 关闭）；
- **单侧 IK/检测失败**：`plan_dual` 输出 `mode=single_right/single_left`，只顺序执行有解的那条臂；
- 两侧都有解但任一段碰撞：`mode=sequential`，右、左各跑一次 task_run；
- 双手同时动作使用 `HandCommander.move` 的 12 通道目标；没有任务级手指 keepalive（因为全程连续，不中途停）；
- 仍未做“同时抓时两臂姿态级重力校正/末端闭环”，这是后续工作。

### 3c.1 对侧摆放（跨放）支持情况

先区分：
- **跨放**：每臂抓本侧瓶，放到对侧篮（B 场景：橙左→红、雪碧右→蓝）——**可行**，但生产/本 fast 规划器的同侧投放模板会 BLOCK；
- **跨抓**：右臂去左抓橙、左臂去右抓绿——**不可行**。本地用 cross-shift 复测：右臂 `lift->transit` 自碰 −32mm、左臂 −30mm（danger 11），卡在自身/躯干，不是 workspace，也不是“没有 IK 解”；固定腰/现有投放模板下顺序也不行。

> **腰不是下肢**：上肢 17 轴是 `waist(0) + 左臂(1–7) + 右臂(8–14) + 头(15–16)`；升降/下肢是单独的 `rt/lower` 3 轴。当前 `ctrl_hold.py` 的 `MOVE_GROUPS` 只开 `head/left_arm/right_arm`，**腰是故意不开放的**（不是“下肢未使能”）。所以跨抓做不了是“腰被保持器锁住”，不是下肢问题；要开腰属于上肢改动，仍需安全审查。

跨放用法（B 场景）：

```bash
export HIPS_MM=550 EDGE_MM=220   # 文档最佳点；现场按实测重取帧
python plan_dual.py --cross-place \
  --plan-script work/cross_check/plan_task_cross_shift.py \
  --capture-dir work/cross_check/layoutB_1626 \
  --out /tmp/dual_crossB --offline
```

`--cross-place` 自动做四件事：右臂 `green_bottle`、左臂 `orange_bottle`；offset 改 `40,20,3`；速度改 `6/12`（跨侧规划器上限 12）；优先自动找 `plan_task_cross_shift.py`。也可以用 `--right-cls/--left-cls/--speed` 显式覆盖。

- `plan_task_cross_shift.py` 才有跨侧近沿投放 + VR 种子；生产/fast 规划器没有；PC2 上要把它部署到 `~/atom_ctrl/` 或显式 `--plan-script`；
- 本地 B 实测（H=550/D220）：两侧都 `ok=True`，但 `rise->over#1` 双臂净空 **−29.2mm** → `plan_dual` 回退 `mode=sequential`；不设 HIPS/EDGE（508.4/250）时是 −36.7mm，同样 sequential；
- 所以 **跨放支持“规划 + 顺序执行”**；**不支持“跨放同时运动”**（当前路径会交叉），除非重新设计两臂投放走廊/错时；
- 如果目标只是“左瓶进右篮”，用**左臂跨放**即可，不需要右臂跨抓。
- 顺序执行：`task_run_dual.py --plan dual_plan.json --go` 会走 mode=sequential，右/左各跑一次 task_run（无 stop-after）。

### 3d. 悬停点外移（2026-12-04 20:05/20:16 现场）

20:05/20:16 两轮 `--side-offset` 都是 100，但实际 `pre_approach` 到**真实瓶轴**只有约 **62 mm**：
`--grasp-offset 40,20,3` 和 `Y_w=17` 把抓取 TCP 往机器人方向拉了约 38 mm。悬停下降时拇指投影落在瓶盖附近，
20:05 抓到了但短抬滑出，20:16 直接空手闭合（`GRASP-POSE-ACTUAL` 仍是 205/17，说明手到位、瓶已被碰走）。

改法不是把 `side-offset` 直接加到 145（会改变最后 100 mm 的抓取分支，投放/回程可能失效），而是：

- `--side-offset` 保持 100（最后侧入行程）；
- 新增 `--hover-offset` 默认 145；
- 规划器在 approach 里插入 **pre_hover 绕行**：
  `transit->pre_hover`（高位横移到 145）→ `pre_hover->pre_hover_low`（竖直下降）→ `pre_hover_low->pre_approach`（在 zt 高度横移回原 pre）→ 原 `pre->grasp` 100 mm 侧入。
- **q_pre/q_grasp 保持原 side-offset=100 的解不变**，所以 place/retreat 分支不变。

本地实测（`cap_201442`，右绿跨蓝）：
- 跨放规划器 full plan `ok=True`，新增三段全部通过检查；`pre_hover` TCP y≈−253.1，原 `pre_approach` y≈−208.1；
- `sim_exec`：执行器在模拟保持器上走完全程；
- 20:05/20:16 两个采集的左右臂 approach 也都通过；右绿 `pre->grasp` 桌内净空 11 mm，`pre_hover`/下降/回 pre 均 ≥15 mm。

注意：PC2 现网仍是 18:14 版，`plan_task.py`/`plan_task_fast.py`/`plan_task_cross_shift.py` 本地已改但**未部署**；部署前要跑 `sim_exec` 和现场空载。

**21:27 追加（侧向抓参数）**：`--grasp-offset 40,20` 的真实 `X_w = 205 − 40 = 165`，拇指尖约在 195 mm，已经越过瓶轴；侧向移动时拇指先把瓶推走。现已把 `plan_dual --cross-place` 和 `start_task.py` 默认偏置改为 **`10,0`**（真实 `X_w≈195`，瓶在拇指与四指之间）。不要用 `30,20`/`40,20`；不要开 `--approach-yaw-deg`。10,0 时 `pre_hover` 可能因工作空间不足回退到原 100 mm 侧入，先验证侧向抓再优化悬停。

### 建议顺序

1. PC2 上先 `plan_dual.py --capture-dir <已有采集> --offline`（或现场抓帧）确认 mode；
2. `task_run_dual.py --plan ...` 预检；
3. `--speed 6 --transit-speed 12`、`--go`，先空载；
4. 成功后再试带瓶；同时抓不稳定时改 `--dual-clearance 50` 或让 `plan_dual` 回退 sequential。

---

## 4. 运行时要看什么

### 4.1 规划侧

- `等效手系位置（真实瓶轴相对腕轴）：X_w≈? Y_w≈?`
  - offset 30,15 → 期望 **X_w≈175 / Y_w≈2**
  - offset 40,20 → 期望 **X_w≈165 / Y_w≈−3**
- `抓取位复核` 打印的是**相对补偿后目标**的 205/17，不是真实深度；
- P4/P5 告警：`[WARN] hips...` / `[WARN] 桌面平面一致性...`，只提示，不改 ok。

### 4.2 执行侧

- `GRASP-POSE-ACTUAL`：**相对偏置目标**
  - offset 30,15 且显示 ≈205/17 → 真实 ≈175/2（深推到位）
  - offset 30,15 且显示 ≈235/32 → 真实 ≈205/17（被顶回名义）
- `MOVE-REJECT` / `SPEED-FALLBACK`：保持器拒收/降速；正常应为 0
- `GRASP` 的 `finger_contact` / `trapped`；`gate_holding` 现网 18:09 已是“≥2 指被挡”

---

## 5. 与当前现场问题的关系

| 项 | 本版做法 |
|---|---|
| P1 虎口 | 不改 gate；`fast`/原版都支持 `--grasp-offset`。深推是否到位用 `GRASP-POSE-ACTUAL − offset` 判断 |
| P2 单指误报 | 现网 `task_run.py` 18:09 已自行修复；本版**不再交付 P2 patch** |
| P3 j2 29056 | 未处理；建议另行做码表/增益矩阵 |
| P4 hips 下沉 | `fast` 版加 `<515` 告警；原版没有 |
| P5 平面不稳 | `fast` 版加倾斜/内点率/双拟合一致性告警；原版没有 |
| P6/P7/P8 | 不在本版范围 |

---

## 6. 回退

| 场景 | 做法 |
|---|---|
| 想回原版规划器 | 继续用 `~/atom_ctrl/plan_task.py`（未改） |
| fast 有问题 | `plan_task_fast.py --algo legacy`（跑归档的 18:14 版） |
| C++ 有问题 | `FAST_IK_CPP=0` 强制 Python；或删 `cpp/build/fast_kernels.so` |
| 常驻进程有问题 | `ATOM_PLAN_DAEMON=0`，回到每瓶子进程 |
| 完全移除 | 删除新增的 `plan_task_fast.py`、`fast/`、`plan_daemon.py`、`plan_client.py`、`sort_loop_fast.py` |

---

## 7. 已知边界/注意事项

1. **本版基线是 18:14 `plan_task.py`**。如果现网 `plan_task.py` 再改（md5 变化），
   `fast/plan_task_impl.py` 需要按 `scratch/make_fast_plan_v2.py` 重新生成，并重跑
   `bench/validate_equiv.py`；不要直接混用新旧逻辑。
2. `fast` 的逐位一致依赖 `PLAN_LAZY=0`（`--algo fast` 默认）与 C++/Python 同一套 IK 公式；
   `turbo` 是惰性候选，计划可能落到不同等效解，需按 `SAFETY_REVIEW.md` 复核。
3. 常驻进程/ DDS 实时链路只在离线等价性上验证；真机首次先用子进程 `--algo fast` 跑通。
4. C++ 库是平台相关产物；PC2 上用 `cpp/build.py` 重编，不能拷 Windows DLL。
5. 不要在实机运行期间部署/覆盖 `~/atom_ctrl` 正在用的文件；新增文件也应避开相机/保持器占用时段。
6. `GRASP-POSE-ACTUAL` 的参考系是**偏置目标**，不要再把它当真实瓶轴；否则会误判“没推到位”。

---

## 8. 文件索引

| 路径 | 作用 |
|---|---|
| `README.md` | 整体说明、基准、用法 |
| `SAFETY_REVIEW.md` | 安全审查/等价性/上机条件 |
| `ANALYSIS_success_runs_vs_current.md` | 成功轮 vs 现网、`GRASP-POSE-ACTUAL` 参考系说明 |
| `fast/` | 感知/路径检查/IK 快路径 |
| `cpp/` | C ABI IK 热核、`build.py`、实测 |
| `plan_task_fast.py` | 入口（`--algo fast/turbo/cpp/legacy`） |
| `plan_daemon.py` / `plan_client.py` / `sort_loop_fast.py` | 可选常驻规划 |
| `plan_dual.py` / `task_run_dual.py` | 双臂一次规划 / 同时抓原型（同时优先，碰撞回退顺序） |
| `start_task.py` / `start_task.sh` | **一键启动层**：规划→预检→全程执行，无中途检查点 |
| `plan_dual.py` / `task_run_dual.py` | 双臂一次规划 / 同时抓原型（同时优先，碰撞回退顺序） |
| `legacy/` | 18:14 现网快照 + 15:17/16:56 历史 |
| `bench/validate_equiv.py` / `bench_cycle.py` | 等价性/周期基准 |
| `bench/results/` | 实测报告 |

---

## 9. 一句话

**现网已部署 fast v2 并跑通（18:46 TASK-DONE）；本版与 18:14 原版计划逐位一致，默认 `--algo fast`，
可选 C++/常驻进程。一键启动用 `start_task.py`（规划→预检→全程执行，无中途检查点）；
先离线冒烟、再子进程真机、最后再考虑 daemon；不要覆盖现网 `plan_task.py`/`task_run.py`。**
