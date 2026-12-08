# 碰撞护栏交接文档（几何版，规划时全路径）

| 项目 | 内容 |
|---|---|
| 日期 | 2026-12-03 17:00 |
| 交付物 | `atom_skill/guardrail.py`（新）、`scripts/guardrail_check.py`（新） |
| 改动范围 | **只新增文件，未修改任何现有脚本**（组员正在跑真机，`run_min_loop.py` / `task_planner.py` 一行未动） |
| 依赖 | 已装的 `pinocchio 3.2.0` + `hppfcl 2.4.5` + `trimesh`，不联网、不新增包 |
| 关联文档 | `docs/safety_review.md`（整体安全审查）；本文只讲碰撞护栏 |
| **主任务** | **灵巧手（Linker O6）抓瓶 → 放入篮子**。护栏定位是"不打断抓瓶的前提下，防手/腕/前臂撞桌子和自身"，不是完整安全系统 |
| **默认策略** | **warn：只报不拦**。只有两类硬失败会拦——与桌面 < 10 mm（手和腕上 D405 会撞坏）、与其他连杆 < 0 mm（真穿透） |

---

## 0. 与主任务的关系（先看这个）

**主任务 = 灵巧手（Linker O6）把瓶子抓起来放进篮子。** 碰撞护栏是配角，设计上遵守三条：

1. **只在两种情况下拦**（默认 `policy=warn`）：
   - 手 / 腕 / 前臂与桌面 < 10 mm（会撞坏 O6 或腕上 D405，抓瓶也做不成）
   - 与其他连杆 < 0 mm（真的穿透）
   其余（擦躯干 8 mm、离桌面 12 mm、篮子边 30 mm）只打印 WARN，**不阻断**。
   **紧急开关**：万一桌面盒位置不对导致误拦，加 `--hard-table -999` 即可完全关掉硬拦（退回纯告警）。
2. **接入是渐进的**：先命令行旁路（只贴日志）→ 稳定后 `run_min_loop` 加一行只拦 `blocked` → 最后才进 `task_planner`。任何一步都可以停。
3. **零侵入**：当前只新增 `atom_skill/guardrail.py` 和 `scripts/guardrail_check.py`，**没有改任何现有脚本**。组员跑真机期间可以完全忽略它。

换句话说：**它挡不住抓瓶，只会挡住"手要压进桌子"这种会让抓瓶彻底失败的情况。**

---

## 1. 一句话结论

现有碰撞检测是"TCP 点检查 + 手调球链"，不是几何碰撞；已用 `pinocchio+hppfcl` 做出**规划时全路径**的几何护栏，单构型 0.3 ms（粗筛）/ 1–3 ms（含精查）、200 点路径 0.06–0.2 s，能查出旧计划漏掉的"腕上相机支架离桌面 5.2 mm"。

**它不会挡住抓瓶主任务**：默认 `policy=warn`，正常姿态下余量不足只打印 WARN、退出码 0；只有"要压进桌面"或"真穿透"才返回 BLOCK。接入也是可选的（先命令行旁路，稳定后再加一行门控）。

**MoveIt 在当前 PC2 上不可行**：机器无外网、apt 缓存里 0 个 MoveIt deb、连 `rospy` 都没装、自带 SRDF 不可用（只 6 条且引用了不存在的 `torso_link`）；机器人走自定义 DDS 直推，不是 ros_control。详见 §3。

---

## 2. 现有碰撞检测是什么（事实）

| 层 | 判据 | 覆盖不到 |
|---|---|---|
| 桌面 | `fit_table_plane_ransac` 取最大平面 → 质心 z → `check_workspace` 只查 **TCP 一个点**（+掌厚 20 mm） | 手 177 mm 长、76.5 mm 宽，前臂、肘 |
| 高程图 | `CollisionVolume` 10 mm 格子，`is_blocked` 只查 TCP 周围 ±35/45 mm，且障碍要高于 TCP+10 mm；无数据格/图外一律放行 | 路径中段、手部、矮于 40 mm 的物体 |
| 路径 | `TrajectorySim.check_segment` 每 5 个采样点查一次 TCP；只在 `run_sorting_plan.py` 里跑，**不门控执行** | 中间下坠、手/臂 |
| 自碰撞 | `self_collision_check.py`（15:58 新增）球链 23 球，查臂-臂/臂-躯干/手-前臂 | 手-桌、手-篮、手指 |
| 转腰 | `check_waist_sweep` 只查 TCP 高度 | 非工作臂、双肘 |
| 投放 | `plan_place` 从高往低扫，只受"IK 能不能解"约束 | 篮沿、手姿态 |

### 2.1 球链到底偏了多少

球链半径是为了不误报一路调小的（文件头注释还写着 45/40/35、躯干 165，代码实际是 28/24/22/90）。用 URDF 真实网格量：

| 部位 | 球链半径 | 真实半宽/半径 | 盲区 |
|---|---|---|---|
| 躯干 | 90 | 138（y）/ 141（x） | **48 mm** |
| 上臂 | 28 | 47–52 | 20 mm |
| 前臂 | 24 | 52 | **28 mm** |
| 手 | 22 | 38（半宽）/ 20（半厚） | 16 mm |
| 头 | 90 | 前伸 121、上 227 | 最大 137 mm |

拒绝阈值 20 mm，但躯干附近盲区 48 mm。**贴着躯干 20–48 mm 的碰撞查不出来。**

另外 `_check_self_collision` 里 `except Exception: return True` —— 自碰撞检查自身异常时是**放行**的。

---

## 3. 为什么不用 MoveIt（实测事实）

| 检查项 | 结果 |
|---|---|
| 外网 | `packages.ros.org` / `archive.ubuntu.com` / 清华镜像 **全部超时**，只有 169.254 本地链路和 docker 网桥 |
| apt 缓存 | `/var/cache/apt/archives` 里 **0 个** moveit deb |
| 已装 | `moveit_core` / `moveit_msgs` / `ompl` / `fcl` **全缺**；`rospy` 也没有（`/usr/bin/python3 -c "import rospy"` 失败） |
| SRDF | `py_viewer/.../dobot.srdf` 只有 **6 条** `disable_collisions`，还引用不存在的 `torso_link`，不能当 ACM 用 |
| 控制接口 | 机器人走 `rt/upper/cmd` 等自定义 DDS 直推；MoveIt 要落地还得写硬件接口/控制器桥接 |

结论：**今天装不上，也不该为了护栏上整套 MoveIt**。MoveIt 的价值（FCL 碰撞 + OMPL 规划 + Servo）里，只有碰撞这一项是当前急需的，而它可以用已装的 pinocchio+hppfcl 直接拿到。

### 3.1 其他方案对比

| 方案 | 可行性 | 结论 |
|---|---|---|
| **pinocchio + hppfcl** | 已装；URDF 可加载；0.3 ms/构型 | **采用** |
| MoveIt 1 (noetic) | 无网络、无 deb、无 rospy | 需 U 盘/局域网镜像，3–5 天起 |
| MoveIt 2 | 需 ROS 2，未装 | 不适用 |
| Tesseract / cuRobo / Drake | 依赖重，均需联网安装 | 不适用 |
| PyBullet | 未装，网格碰撞精度一般 | 备选，无优势 |

---

## 4. 交付物设计

### 4.1 几何来源

- **机身**：`~/atom-w-p2-local.urdf` 的网格 → 每连杆一个凸包。
  - 该 URDF 的臂链与项目解析 FK **残差 0.01 mm**（30 个随机构型 Kabsch 拟合），可以放心用。
- **手**：实机是 **Linker Hand O6**（灵心，6 主动 + 5 被动，177 × 76.5 × 40 mm）。
  - 官方 `py_viewer/.../atom.urdf` 有完整手（每手 12 link），但**只有手掌网格**，`Link11..22` 手指网格文件缺失。
  - 今晚用**方盒代理**：177 × 76.5 × 76.5 mm（截面取方，免去手掌滚转方向不确定；比实际 40 mm 厚更保守），挂到两侧 `wrist_yaw`。
  - ⚠️ `robot_config.yaml` 里 `end_effector.type` 仍是 `"oy_rohand"`，`tcp_offset` 注释按傲意 ROH-A001 推的——与实际 O6 不符，建议尽快改。
- **腕上 D405 相机支架**：URDF 里挂在 `wrist_yaw_link` 的 (20, ±20, 40) mm 处，已纳入几何（它就是这次查出的"最先碰桌"的部件）。
- **桌面**：**实心箱体**，从同秒深度图生成（`table_box_from_depth`）：
  RANSAC 平面 → 内点转基座系 → x/y 取 0.5/99.5 分位 + 20 mm 外扩 → **z 从桌面往下 500 mm**。
  12:27 那帧的结果：`x[238, 1255] y[-728, 553] z[-549, -46] mm`。
  桌面样式是**长方形白面 + 金属方管腿**，实测桌面 z=−49.3、近边 x≈258、主桌面 y∈[−706,+330]（约 1.0 m 宽）。
  **为什么必须实心**：只做 30 mm 厚的板，手在桌下（z≈−200）进入桌面范围不会被拦，上升时才撞；
  实心箱体把"桌内下方"整块封死，从任何方向接近都会在进入箱体时被拦。
  `table_z_mm=None` 时仍会拒绝（除非显式给了箱体）。
- **AG95**：URDF 里的 AG95 夹爪网格是**毫米单位**、机身是米，混用会得到 1000 倍几何；已整体跳过（实机也不是它）。

### 4.2 碰撞对（ACM）

- 同关节 / 父子 / 祖孙 / 同手 → 排除
- **肩部装配体**：`body_yaw` 对 `shoulder_pitch/roll/yaw`、`elbow_pitch` → 排除（这几节本来就螺栓固定在躯干壳体内，原网格距离恒为 0.0 mm）
- 其余全查（292 对自碰撞 + 24 对桌面）

### 4.3 两阶段与 fail-closed

1. 凸包粗筛：292+24 对，**0.3 ms/构型**
2. 距离 < 30 mm 的对，用**原网格精查**（每对 1–3 ms，通常 0–3 对）
3. `min_mm < margin(10 mm)` → `ok=False`，并给出首对、采样点、关节角
4. 桌面基准缺失 → `ok=False`（不是跳过）

### 4.4 起点接触规则与拦截策略

手臂自然下垂时手/腕本来贴着大腿，这不是碰撞。规则：

- 第一段前 **15%** 内，允许"非桌面"的接触，记为 `start_contact`
- **桌面接触从不放行**
- 15% 之后任何接触都判失败（几何判定 `ok=False`）

**是否真的拦住，由 `policy` 决定**（"不影响主任务"的关键）：

| policy | 几何上 `ok=False` 时 | 实际拦截 `blocked` |
|---|---|---|
| `warn`（默认，今晚建议） | 照常记录、打印 WARN | 只有 **桌面 < 10 mm** 或 **其他连杆 < 0 mm** 才拦 |
| `block`（严格） | 记录 | 不满足 margin（10 mm）就拦 |

默认模式下，手臂擦到躯干 8 mm、离桌面 12 mm 这类情况只告警，抓瓶流程照常走；只有"手要压进桌子"这种会损坏 O6 或腕上 D405 的情况才真正停下。

---

## 5. 实测结果（2026-12-03，全部离线，`nice -n 19`）

| 用例 | 结果（policy=warn） | 说明 |
|---|---|---|
| 下垂姿态（live2 实测） | **PASS** min 71.0 mm | thigh ↔ left_elbow_pitch |
| 11:53 计划的 grasp | **PASS** min 57.3 mm | 阶段本身不碰 |
| 手压到桌面（TCP z=-45，桌面上方 3.6 mm） | **BLOCK** +0.8 mm | `right_o6_hand ↔ table`，正确拦截 |
| 手在桌面上方 28.6 mm | **PASS** 25.4 mm | 余量足够才放行 |
| 从下垂姿态出发到 pre_approach（右臂） | **BLOCK** 5.2 mm | `right_camera_bracket ↔ table`，摆动 33% 处——**旧计划漏掉的真实风险** |
| 同上（左臂） | **WARN** 8.8 mm | 擦大腿，非桌面、未穿透 → 只告警，不打断主任务 |

性能：

| 方式 | 单构型 | 200 点轨迹 | 备注 |
|---|---|---|---|
| 全网格 | 742 ms | 148 s | 太慢 |
| **凸包 + 精查（本次）** | **0.3 ms（纯粗筛）/ 1–3 ms（含精查）** | **0.06–0.2 s** | 采用 |
| 单胶囊 | 0.05 ms | 0.01 s | 几何失真（机身半径 350 mm），不可用 |

构建一次约 **2.8 s**（加载 25 个网格 + 凸包），之后常驻可用。

---

## 6. 怎么用

### 6.1 命令行（不动任何现有脚本）

```bash
cd ~/atom_sorting
# 检查计划文件里的全部阶段（逐段插值、逐点查；默认 warn，只报不拦）
# 桌面箱体从同秒深度图生成（推荐）；也可以 --box x0,x1,y0,y1,z_top,z_bottom 手给
~/miniforge3/envs/Atom/bin/python scripts/guardrail_check.py \
    --plan ~/pipeline_test/plan.json \
    --depth ~/pipeline_test/live2_depth_m.npy \
    --pose ~/pipeline_test/live2_pose.json

# 额外检查"从当前下垂姿态出发"的过渡段（诊断用）
... scripts/guardrail_check.py --plan ... \
    --depth ~/pipeline_test/live2_depth_m.npy \
    --pose ~/pipeline_test/live2_pose.json \
    --start-q "6.33,-5.24,-7.24,76.63,9.64,-7.66,16.49"

# 严格模式：不满足 10mm 就拦（用于最终验收/比赛前）
... --policy block

# 退出码：0 = 无硬失败（可能有 WARN）/ 1 = BLOCK（桌面<10mm 或真穿透）/ 2 = 无法检查
```

**给主任务留的余地**：`--policy warn` 下，只有桌面 < 10 mm 和真穿透会返回 1；其余都是 0。抓瓶流程可以无脑接这个命令，不会因为"离躯干近了 8 mm"被卡住。

### 6.2 代码里调用

```python
from atom_skill.guardrail import Guardrail

gr = Guardrail(table_z_mm=tz, policy="warn")   # 默认 warn：只报不拦
r = gr.check_stages("right_arm", task["pick"]["stages"], other_q7,
                    waist_deg=st["waist_deg"], head_deg=st["head_deg"])
if r["blocked"]:                 # 只有硬失败才为 True
    task["ok"] = False
    task["reason"] = r["reason"]
elif not r["ok"]:                # 几何上有告警，但不阻断
    task.setdefault("warnings", []).append(r["reason"])
```

### 6.3 建议接入点（等真机不跑的时候再改）

1. 先只接命令行旁路：每次规划完跑一次 `guardrail_check.py`，结果贴日志，**不影响流程**。
2. 稳定几天后，在 `run_min_loop.py` 执行前加 `if r["blocked"]: return 2`（只拦硬失败）。
3. 最后再考虑 `task_planner.build()` 里对每个任务做 `blocked` 判定（能把 `plan_approach_ready` 的两段过渡也覆盖上）。
4. `run_sorting_plan.py`：把 `simulation.ok` 也纳入 `ok`（当前仿真失败不影响任务 ok）。

---

## 7. 已知限制（今晚版，务必看）

1. **桌面包的默认值只对 12:27 站位成立**。现在支持两种给法：`--depth + --pose` 从同秒深度图自动生成（推荐），或 `--box x0,x1,y0,y1,z_top,z_bottom` 手给。
   换位置后必须重新生成。自动生成会偏保守（会把远处/旁边的桌面也算进来），但在"只拦桌下体积"的用法下是安全的；觉得误拦就用 `--box` 收紧。
2. **O6 手是方盒代理**（177×76.5×76.5），比实际 40 mm 厚；手指网格缺失，抓握时手指的包络没有单独建模。
3. **凸包对躯干过度保守**：已用结构规则排掉肩部装配对；其余连杆仍有 0–20 mm 保守量（偏安全）。
4. **只做规划时**，不做运行时。执行中有人/物进入工作区，护栏不会停——这是明确选定的范围。
5. **warn 模式不拦"擦边"**：离桌面 12 mm、离躯干 8 mm 这类只告警。要更严就 `--policy block`，但会更容易卡住主任务。
6. **起点接触窗口 15%** 可能漏掉"出发即压到大腿"的极端情况。
6. 不含动力学/力矩、不含篮子碰撞（篮子目前只在 `CollisionVolume` 高度图里，`plan_place` 把篮子自身以 220 mm 半径排除了）。
7. 桌面高度本身仍受 T1/T7（位姿与图像不同时刻）影响；护栏只能保证"给定 tz 下几何不碰"，保证不了"tz 是对的"。

---

## 8. 验收清单

| # | 命令 | 期望 |
|---|---|---|
| 1 | `guardrail_check.py --plan ~/pipeline_test/plan.json --table-z -48.6` | PASS，min 10.6 mm（右臂，warn 下退出码 0） |
| 2 | 同上加 `--policy block` | 同一结果仍 PASS；若某段 <10 mm 则 BLOCK |
| 3 | 加 `--start-q <下垂角>` | **BLOCK**（相机支架 ↔ 桌面 5.2 mm，退出码 1） |
| 4 | 去掉 `--table-z`（且计划里没有 tz） | 警告"无桌面基准"，warn 下仍退出 0；`--policy block` 退出 2 |
| 5 | 构造手压桌面（TCP 在桌面上方 < 10 mm） | **BLOCK**，`right_o6_hand ↔ table` |

---

## 9. 下一步（如果还有一天）

1. 用当前站位的同秒深度图生成**桌面平面 + 多边形**，替换写死的盒体。
2. 把 O6 手指用胶囊补出来（官方 URDF 有 12 个手 link 的 origin，网格缺），抓握时按 `grasp_q` 摆手指。
3. 篮子做成圆柱/盒体（目前被 220 mm 半径排除，等于不查）。
4. 接入 `task_planner.build()` 与 `run_min_loop` 执行前门控（§6.3）。
5. 运行时 20–50 Hz 凸包监控 + 跟踪误差/力矩阈值停流（需要另一次上机确认）。

---

## 10. 证据文件

| 文件 | 内容 |
|---|---|
| `docs/safety_review_evidence/scripts/audit_i_hppfcl.py` | URDF 加载、FK 一致性、全网格耗时 |
| `.../audit_j_kinematics.py` | 项目链 vs URDF 链、胶囊拟合、ACM |
| `.../audit_k_hull.py` | 凸包精度/速度、桌面包围盒 |
| `.../audit_l_guardrail.py` | 贴实机几何（O6 代理 + 桌面）的净空与速度 |
| `.../outputs/i_hppfcl.txt` / `j_kinematics.txt` / `k_hull.txt` / `l_guardrail.txt` | 上述实验原始输出 |
