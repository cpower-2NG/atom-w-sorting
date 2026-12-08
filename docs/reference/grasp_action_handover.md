# ATOM-W 灵巧手抓取 / 释放动作修复 + 离线容差核查（交接）

| 项目 | 内容 |
|---|---|
| 交接日期 | 2026-12-03 |
| 范围 | 抓取和释放动作：`hand_ctl.py`（灵巧手驱动）、`run_min_loop.py` 手部段；离线 3D 容差（URDF + STL 手 × 实测瓶型）；放置段的高度核查 |
| 不在范围 | 臂的运动规划（另一会话负责）。`task_planner.py`、`guardrail.py`、臂路径一律没动 |
| 机器 | PC2（192.168.8.13），Dobot Atom-W，Linker Hand O6。21:23 检查时 FSM=1、无机器人进程 |
| 状态 | 代码已推到 PC2，离线自测 43 项在本机和 PC2（3.8 / 3.10）全过。**真机一次都没抓过** |
| 改动的文件 | `~/atom_calib_clean/atom_skill/tools/hand_ctl.py`（md5 `f5def6ce`）<br>`~/atom_sorting/scripts/run_min_loop.py`（md5 `c2b6e373`） |
| 原件备份 | 同目录 `*.bak_grasp_20261203_2020`（md5 `fe68ab4e` / `59647add`，与原件一致） |
| 文档位置 | 工作区 `docs/grasp_action_handover.md`；PC2 `~/atom_sorting/docs/grasp_action_handover.md` |
| 图 / 脚本 / 数据 | 工作区 `work/grasp_sim/`（离线模型与结果）、`work/grasp_fix/`（代码与自测） |

---

## 0. 一句话结论

现行抓法（拇指上翘进入、四指先合到 102°）在离线模型里 392 个位姿**一个都夹不住**。已改成 **拇指先全对掌 90° → 侧向叉入 → 四指合到 75° → 拇指下压 38°**，用实测瓶型算夹住 106 / 392，名义位姿可用；代码已推到 PC2。真机未验证。臂侧必须满足：腕轴离桌 65–105 mm（建议 85）、瓶轴沿手指方向 185–235 mm、掌平面前 25–55 mm、手掌正对瓶子沿掌法线侧向推进。

放置按"到篮子上方不高的位置直接张开手掌"是可行的：现行规划器的放置段已经是这个思路，释放时 TCP 不低于桌面上方 150 mm（建议 170）即可；松手顺序不用改，释放序列新增了"张不开"检查（§3.6）。

---

## 1. 范围与分工

| 项 | 归属 | 状态 |
|---|---|---|
| 灵巧手驱动 `hand_ctl.py`：接触判定、抓握序列、profile | 本会话 | 已推 PC2 |
| `run_min_loop.py` 手部段：预置手型、抓握调用、释放调用、日志 | 本会话 | 已推 PC2 |
| 释放序列的"张不开"检查（`release_sequence`） | 本会话 | 已推 PC2 |
| 抓取高度 / 桌面基准（`table_box` 没传给 `TaskPlanner`，`run_min_loop.py:438`） | 臂侧会话 | 未改 |
| 进入方向与手姿态（侧向进入；`approach_side` 现在没执行，`run_min_loop.py:552` 只走 `pre_approach`、`grasp`） | 臂侧会话 | 未改 |
| `ready_transition` 只打印不执行（`run_min_loop.py:452`） | 臂侧会话 | 未改 |
| 抬之前判断有没有夹到（`hand_grasp` 走完就抬） | 臂侧会话 | 未改，见 §7 |
| 投放高度下限、撤退前判断瓶有没有松开（`plan_place` 会自动下探到 90 mm） | 臂侧会话 | 未改，见 §3.6 / §7 |

---

## 2. 依据的事实

### 2.1 真瓶（之前仿真用的是等径圆柱 Ø65×115，不对）

从 18:05 保存的深度图和 RGB 帧量出来的轮廓（`work/last_motion_data/cl_rgb.png`、`cl_depth_m.npy`、`diag_now_*`）：

| 离桌高度 | 直径约 | 部位 |
|---|---|---|
| 0–10 mm | 34 → 40 | 圆角瓶底 |
| 15–35 mm | 50–54 | 下瓶身（细） |
| 50–115 mm | 60–66 | 上瓶身（最粗） |
| 115–160 mm | 60 → 40 | 圆弧收肩 |
| 160–166 mm | 29 | 瓶盖 |

- **总高约 165 mm**，与 `docs/safety_review.md` 里记的"瓶顶 161 mm"一致。之前"Ø65×115"是只拟合到瓶身的部分圆柱拟合；`hand_ctl.py` 原注释写的"O65 x 160 mm"其实是对的。
- **下瓶身比上瓶身细约 10 mm**——这是"不规整"的主要来源，也是 102° 不够的直接原因（§3.4）。
- 测量方法：D455 深度 848×480，内参沿用感知管道（`fx=426.8, fy=426.6, cx=426.0, cy=238.5`）；瓶子附近桌面拟合局部平面（rms 1.5 mm）；取高于桌面 8 mm 以上的连通块为瓶；每行用橙色轮廓宽度配该行边缘点的真实高度。相机光轴下俯约 42°，看瓶子的视线约 65°，竖直方向在图里被压缩得很厉害，**不能从缩略图直接比高宽**。
- 精度：直径 ±2–3 mm。深度只看到朝相机的一半，**横截面是否正圆没有验证**，所以离线里另算了椭圆截面变体（§3.4）。
- 轮廓数据：`work/grasp_sim/bottle_shape.py` 的 `REAL_KNOTS`；原始逐行数据 `work/grasp_sim/out/bottle_rows.json`、`bottle_profile.json`。

### 2.2 真手（Linker Hand O6）

| 项 | 值 | 来源 |
|---|---|---|
| 通道顺序 | `[小指, 无名指, 中指, 食指, 拇指弯曲, 拇指旋转]`，`hands[0..5]` 右手，`[6..11]` 左手 | 之前的 wiggle 实测 |
| DDS 限位（deg） | 手指 19–176.7；拇指弯曲 −13–53.6；拇指旋转 90–165。**数值越小越闭合** | 官方 DDS 文档 |
| 指令参数 | `mode=1, kp=50, kd=2, tau=0`（官方 SDK 示例 `API.cpp::setHandPosition`） | `hand_ctl.py` 头注释 |
| 结构最大转角 | 四指一关节 80°、二关节 90°；拇指弯曲 60° + 30°；拇指侧摆 80°（设计值，实际控制留裕量） | O6 产品手册 §1.5 |
| 速度 | 四指弯曲 1.30 rad/s（74.75°/s）；拇指弯曲 0.66 rad/s（38°/s）；拇指侧摆 1.36 rad/s（78.1°/s） | 产品页 / 手册 |
| 力 | 四指指尖力 25 N；拇指 20 N；五指抓握力 70 N | 手册 §1.6.2 |
| 控制方式 | 位置、速度；**力控要选配触觉传感器**（本机没确认有没有） | 手册 §1.1 |
| 温升 | 手册唯一提示：长时间大功率运行会升温，过热要停 | 手册 安全须知 3 |
| 状态里的力矩字段 | 脏数据，不能用 | `hand_ctl.py` | 

### 2.3 上一轮为什么没抓住

1. **拇指上翘进入，四指先合**：四指闭合时拇指还没转过来，瓶被四指推走。离线 392 个位姿夹住 0 个（§3.3）。
2. **手放在收肩上**：16:25 的规划把腕放在桌面上方约 120 mm，手指和拇指落在 115–160 mm 的收肩段（直径从 60 收到 40），受力面小且是斜面。当时判断"在瓶顶以上"是按错误的 115 mm 瓶高算的。
3. **接触判断符号反了**：原版 `contact_report` 用 `target - measured > thr`，闭合时角度减小、被挡住的手指实测值偏大，这个式子永远不成立，所以日志里一直是"无接触"，没法判断到底夹没夹到。
4. **闭合不够**：真瓶下瓶身细，合到 102° 时下面两根手指从空处合过去（§3.4）。

---

## 3. 离线 3D 模型与结果

### 3.1 模型是什么、不是什么

- **手**：官方 URDF `R_` 手部链做正运动 + STL 表面点云（2.5 mm 体素）。拇指弯曲 21 个格子、侧摆 41 个格子预计算。
- **瓶**：竖直放在桌上的旋转体（半径随高度分段线性），可选椭圆截面；也可以是等径圆柱。
- **过程**：手沿进入方向平移 100 mm（2 mm 一步），再按序列闭合（手指 1° 一步、拇指一格 2°）。每一步，穿进瓶体的手点把瓶心推开；两边推力抵消、残余穿透 > 2.5 mm 时该关节"停住"。
- **指标**：`抓住` = 拇指接触且至少两指或掌接触且所需摩擦系数 μ ≤ 0.8；`夹住` = 瓶不再滑动；`全四指` = 四根手指都贴着瓶。
- **没有建模的**：力、摩擦滑移、被动关节顺应、瓶倾倒、真手位置环的刚度。"夹住"只是几何结论，不是力的结论。
- 每个策略 392 个位姿：X_w 175–235（步长 10）× Y_w 25–95 × zt 45–105。

### 3.2 角度映射假设（最大的不确定项）

DDS 角度到 URDF 关节角的换算比例**没有实测**。手指用 `θ = kf × (176.7 − q)`，拇指弯曲用 `β = kb × (53.6 − q)`，拇指旋转按 1:1。

| 假设 | kf | kb | 依据 |
|---|---|---|---|
| M1（基准） | 0.587 | 0.5166 | 产品页"四指弯曲角度 1.61 rad (92.59°)" |
| M2 | 0.587 | 1.0 | 拇指比例取大 |
| M3 | 0.75 | 0.5166 | 手指比例取大 |
| M4 | 0.587 | 0.35 | 拇指比例取小 |
| M5 | 0.50 | 0.5166 | 四指一关节结构最大 80° 对应 DDS 全程 |

下文的结论都注明了在哪些假设下成立。**上机第一件事就是把这个比例量出来**（§6 第 3 步）。

### 3.3 抓法对比（等径圆柱 Ø65×115，M1，每策略 392 个位姿）

| 策略 | 夹住 | 说明 |
|---|---|---|
| 现行：拇指上翘进入 → 四指合到 102° → 拇指转 90° → 下压 38° | 0 | 四指先把瓶推走。M1–M4 都是 0 |
| 拇指上翘进入后、四指之前先转 90° | 0 | 转拇指时已经晚了 |
| 前向叉入（瓶从指尖方向进来），各种预置 | 0 | Ø65 过不了四指尖 |
| 侧入，拇指预转 150° / 135° / 110° / 100° | 15 / 23 / 55 / 62 | 越对掌越好 |
| **侧入，拇指预转 90°（全对掌），四指 102°，下压 38°** | **88** | M1–M4 都是 85–88 |
| 同上，四指只合到 112° | 9 | 必须合到 102 左右 |
| 同上，四指合到 95° / 下压 30° | 89 / 88 | 与 102° / 38° 相当 |
| 同上，下压 20° | 0 | 不要压太深 |
| 同上，进入时手指更直（160° / 150° / 172°） | 72 / 77 / 68 | 进入碰撞少一点，窗口小一点 |

### 3.4 四指闭合深度 × 瓶型（拇指预转 90°、下压 38°）

| 四指目标（DDS °） | 真瓶轮廓 M1 | 真瓶 M3 | 真瓶 M5 | 等径圆柱 |
|---|---|---|---|---|
| 102° | 44 | 101 | **0** | 108 |
| 95° | 90 | 101 | 40 | 108 |
| 90° | 106 | 101 | 54 | 108 |
| 80° | 106 | 101 | 93 | 108 |
| **75°** | **106** | **101** | **107** | 108 |
| 70° | 106 | 101 | 107 | 108 |

- 真瓶、102°：名义位姿 (205, 35, 75) 只有两根手指碰到瓶，下两指合空，没夹住。
- 真瓶、≤90°：90 / 85 / 80 / 75 / 70 结果完全相同——模型里手指碰到瓶就停，目标再深只是多压，**几何上没有代价**。
- **75° 是唯一在 M1 / M3 / M5 下都 ≥ 101 的档位**，所以取它。按 M3 折算真实弯曲 76°，没超过结构上限 80°。
- 其它瓶型（M1）：椭圆截面长轴沿掌法线 102° → 45、≤90° → 135；长轴沿手指方向 39 → 82；整体放大 1.07 倍（Ø70）各档都约 101。**更深在所有变体下都不更差**。
- 位置控制下夹持力来自"目标压过接触点"的角度差，所以合得深在实际出力上也有好处，这是模型之外的理由。
- 拇指预转 95° 对比 90°：M1 106 → 110、M3 101 → 103、M5 54 → 37，没有一致的好处，保持 90°。
- 图：`work/grasp_sim/out/shape_depth_maps.png`（闭合深度 × 腕高 × 瓶型）。报告：`work/grasp_sim/out/shapes_report.txt`。

### 3.5 容差窗口（给臂侧）

| 项 | 等径圆柱（旧结论） | 实测真瓶（用这个） |
|---|---|---|
| 腕轴离桌 zt | 55–95 mm | **65–105 mm，建议 85** |
| 瓶轴沿手指方向 X_w | 175–225 mm | **185–235 mm，建议 205** |
| 瓶轴在掌平面前 Y_w | 25–55 mm | **25–55 mm**（最宽可到 65） |
| 夹住数 / 392 | 88 | 106 |
| 进入和合拢过程瓶被推 | 中位 20–30 mm | 中位 33 mm，最大 74 mm |

**坐标系**（都在 `R_hand_base_link`，记作 H，原点是手基座原点）：

- Z_h 竖直向下；手指沿 −y_h；掌面朝 −x_h。
- 瓶轴相对手基座原点：`x_h = −Y_w`，`y_h = 52 − X_w`；桌面在 `z_h = +zt`。
- 名义位姿 (205, 35, 85)：瓶轴 `(x_h, y_h) = (−35, −153)`，桌面在 `z_h = +85`。
- 窗口：`x_h` −25…−55，`y_h` −133…−183，桌面 `z_h` +65…+105。

**手姿态要求**：Z_h 竖直向下（食指在上、小指在下），掌面法线水平指向瓶子，手指水平且**垂直于进入方向**。进入 = 手沿 −x_h 平移（瓶从拇指和四指之间侧向滑入）。

**为什么建议 85**：上瓶身最粗的 60–115 mm 那段，手指整体落在 zt−37…zt+32；zt = 85 时是 48–117 mm，四指都贴在最粗处。热图里 zt = 55、65 两格是 13/24，75 以上是 14–15/24；zt = 55 时小指离桌面不到 20 mm。

**推瓶**：进入和合拢时瓶会朝腕一侧滑 20–70 mm，这一侧不能有阻挡物，臂不需要跟。

### 3.6 放置：到篮子上方张开手掌

**结论：这个思路可行，松手顺序不用改。** 需要臂侧注意的只有释放高度的下限，以及撤退前看一下释放检查的结果。

**现行规划器（`task_planner.py` 18:35 版）的放置段**：`transit_high`（桌面上方 ≥ 300）→ `hover_basket`（释放点上方 90）→ `drop` → 原姿态不翻腕 → `retreat` 回悬停高度。释放高度从 240 往下每次 10 mm 试 IK，**取能解出的最低值（最低可到 90）**；注释里的默认值是 150（"篮沿约 100，留 50 余量"）。这里的高度指的是 **TCP（掌心，腕偏航轴前方 170 mm）**，不是瓶底。

**捏握下各部分相对 TCP 的高度**（抓取时腕轴离桌 85 mm）：

| 部位 | 相对 TCP | 说明 |
|---|---|---|
| 瓶底 | −85 mm | 瓶挂在手指里，竖直 |
| 瓶顶 | +80 mm | 瓶高 165 |
| 手最低点（小指侧） | −38 mm | 规划器的 `HAND_DROP_MM`，离线量到 36–38 |
| 拇指（全对掌） | +10…+28 mm | 在 TCP 前方 79 mm，朝上，不会碰篮沿 |
| 篮沿 | 桌面上方约 100 mm | 规划器实测；篮约 420 × 250（长边沿 y），深 250 |

| TCP 离桌 | 瓶底离桌 | 手最低点离桌 | 评价 |
|---|---|---|---|
| 150（规划器默认） | 65（篮沿下 35） | 112（篮沿上 12） | 可行，是下限；瓶落 ~60 mm |
| **170（建议）** | 85（篮沿下 15） | 132（篮沿上 32） | 余量舒服，瓶落 ~80 mm |
| 185 | 100（与篮沿平） | 147 | 纯投放，瓶落 ~95 mm |
| < 138 | — | 低于篮沿 | 手基座后端在 TCP 后方 118 mm，正好压在近侧篮沿上方，会撞 |

- **释放高度不要低于 150，建议 170**。`plan_place` 的自动下探要加下限，否则可能选到 90–140。
- **手在篮子上方沿 x 方向长约 240 mm**（腕在 TCP 后 170，弯着的手指在前 ~70），篮深 250：只要 TCP 高度 ≥ 150，手是从篮沿上方掠过的，不要求整只手在开口内。
- **瓶在手里比 TCP 靠前 0–65 mm，通常 7–35 mm**（沿手指方向；规划器按 25 mm 对准，抓取时瓶会被朝腕一侧推近一点，名义位姿离线算是 7 mm）。投放点按 TCP 给即可，篮子前后余量 ±90 mm。
- **全程保持抓取时的姿态**（规划器已经这么做）：只约束位置的话，手的偏航和翻滚是任意的，瓶会偏离投放点几十毫米，也可能被翻成横着。

**松手顺序（离线，实测瓶型，3 个位姿）**：

| 顺序 | 拇指动作时瓶位移 | 四指张开时瓶位移 |
|---|---|---|
| 现行：拇指上摆 → 拇指伸开 → 四指张开 | 0.0 mm | ~3 mm |
| 拇指先伸开 → 上摆 → 四指张开 | 0.0 mm | ~3 mm |
| 四指先张开 → 拇指伸开 → 上摆 | — | ~3 mm |

拇指上摆和伸开都不会蹭到瓶，瓶只在四指张开时被手指带 ~3 mm。**保持现行顺序**（官方时序，释放时拇指领先）。注意这是瓶在桌上的几何仿真；真机上拇指先离开后，瓶靠四指包着（~2.5 s）再张开。

**释放序列新增的检查**（`release_sequence`）：张开过程中如果有通道实测落后指令（四指 > 8°、拇指 > 4°，连续 3 帧）或结束时没张到位，就判为"张不开"——瓶还钩在手指上，或手蹭到了篮沿。结果在 `cmder.last_release["stuck"]`（通道列表，空表示正常），同时打印警告并写日志（`event=release_done`）。返回值仍只表示两步有没有发完，**撤退前要看 `stuck`**。拇指在释放时也限速 30°/s（否则指令每帧跳得比阈值快，空手也会误报）。

### 3.7 复现

```bash
# 在工作区根目录（Windows 上加 -X utf8；读下载的 URDF/STL 必须 -I）
python -I -X utf8 work/grasp_sim/run_grid.py work/o6_model_data work/grasp_sim/out grid2_results.json   # 策略 × 映射 × 位姿，约 4 分钟
ONLY=J_pre160,J_pre150,D_full90_p30,D_full90_f112,D_full90_f95 python -I -X utf8 work/grasp_sim/run_grid.py work/o6_model_data work/grasp_sim/out grid3_results.json
python -I -X utf8 work/grasp_sim/grid_report2.py work/grasp_sim/out work/grasp_sim/out/grid2_results.json work/grasp_sim/out/grid3_results.json
python -I -X utf8 work/grasp_sim/run_shapes.py work/o6_model_data work/grasp_sim/out      # 瓶型 × 闭合深度，约 15 分钟
python -I -X utf8 work/grasp_sim/shapes_report.py work/grasp_sim/out
```

```bash
# 早期自检脚本：用的是第一代向量化模型，数值别和网格结果混用；只用它出的手的构型图
python -I -X utf8 work/grasp_sim/selfcheck.py work/o6_model_data work/grasp_sim/out
```

改瓶型：`bottle_shape.py` 里 `Bottle(knots, ell=..., ell_phi_deg=...)`，`knots` 是 `[(离桌高度 mm, 半径 mm), ...]`。改抓法：`run_grid.py` 的 `GRID_STRATS`，`seq=[("fingers", q), ("rot", q5), ("press", q4)]`。

---

## 4. 代码改动

### 4.1 `hand_ctl.py`（只加不破，旧调用方式都保留）

**修掉的 bug**

| 问题 | 位置 | 后果 |
|---|---|---|
| 原版接触判断 `target - measured > thr` 符号反了 | `contact_report` | 永远报"无接触" |
| 新写的运动中触停，闭合方向的落后量符号也反了 | `move()` | 永远不触发 |
| 每步用实测值重建整只手指令，手指压住瓶时实测停在 121°，拇指一动手指目标就从 102° 退回 121° | `grasp_sequence` | 夹持力被放掉。现在每步只改本步要动的通道 |
| 触停后其余手指停在中途 | `move()` | 现在碰到的通道保持，其余走完原轨迹 |
| 拇指下压全程 15.6°，被挡在 44° 只差 6°，8° 阈值漏掉 | `grasp_sequence` | 拇指阈值 4°，另加"实测停住不走"判据 |

**新增**

- `PRESETS["pinch_ready"] = [140, 140, 140, 140, 53.6, 90]`：拇指在手臂移动前先转到全对掌。
- `GRASP = dict(finger_q=75.0, thumb_rot=90.0, thumb_press=38.0)`。
- `GRASP_PROFILES`：`pinch`（预置 `pinch_ready`，四指 → 75°，拇指下压 → 38°）和 `official`（预置 `preshape` 拇指上翘，对照用；四指目标同样跟着 `GRASP["finger_q"]` 变成 75°）。CLI 默认 profile 仍是 `official`，**要抓瓶必须显式 `--profile pinch`**。
- `HandCommander.grasp_sequence(hand, profile, speed_deg_s=40, hold_s=0.5)`，返回：
  ```python
  {"ok", "profile", "hand",
   "steps": [{"name", "cmd6", "measured6", "moved", "rows": [{"ch", "cmd_deg", "measured_deg", "err_deg", "contact", "why", "hit_moving"}]}],
   "finger_contact": [bool] * 4, "thumb_contact": bool, "trapped": bool}
  ```
  `trapped` = 有通道提前停住（有东西在手里），只是几何证据，不是力。
- `move(..., contact_stop=...)`：运动中检测。判据两条，满足任一连续 3 帧即接触：实测落后指令超过阈值；或实测 10 帧内净位移 < 0.5° 而指令走了 ≥ 2°。`squeeze_deg=None`（默认）只检测不提前停，手指仍走到目标；设成数字则碰到的通道保持在"实测 − squeeze"。
- `move6`、`measured6`、`latest_hands_q_deg`、`release_sequence`；`HandCommander(..., layout=...)`、`.last`（最近一次 move 的指令 / 实测 / 触停记录）。
- 拇指两步限速 30°/s（拇指弯曲最高约 38°/s，指令快了会因速度不够误判接触）。
- `release_sequence` 检查"张不开"：见 §3.6；结果在 `cmder.last_release`。
- 日志：带 `log_path` 时每帧记 `{"t", "cmd":[12]}`，每次 move 结束记 `event=move_done`（含 `target_deg`、`measured_deg`、`contact_stop`），抓握结束记 `event=grasp_done`（每步每通道的 `contact`）。

### 4.2 `run_min_loop.py`（只动手部段）

- `open_hand_control()`（`:227`）：默认 profile 改为 `pinch`，`ATOM_GRASP_PROFILE=official` 切回对照；`HAND_PRE` 原地替换成 profile 的预置手型；日志写到 `~/calib_runs/hand_ctl_logs/hand_<时间>.jsonl`。
- `hand_grasp()`（`:300`）：改调 `grasp_sequence`，结果存在 `_hand_commander["last_grasp"]`；没夹到时打印提示。
- `hand_release()`：改调 `release_sequence`（原来是自带的两步、不检查），结果存在 `_hand_commander["last_release"]`。
- 计划打印处 `q6_rad` 改成兼容 `q6_deg`（原来会 KeyError）。
- 启动时打印 pinch 需要的臂侧窗口。
- 没碰：`TaskPlanner` 调用、阶段循环、`ready_transition`、lift 之后的流程。

### 4.3 兼容与回滚

- `move(target12, speed, hold, what)`、`contact_report(...)`、`pose` / `wiggle` / `release` 子命令的用法都没变。`grasp` 多了 `--profile`，覆盖参数 `--finger-q` / `--thumb-rot` / `--thumb-press` / `--contact-threshold` 默认 `None`（取 profile）。
- `run_min_loop.py` 是 CRLF 换行，编辑时保持。
- 回滚要**两个文件一起**（新版 `run_min_loop.py` 依赖新版 `hand_ctl.py` 的接口）：
  ```bash
  cd ~/atom_calib_clean/atom_skill/tools && cp -p hand_ctl.py.bak_grasp_20261203_2020 hand_ctl.py
  cd ~/atom_sorting/scripts && cp -p run_min_loop.py.bak_grasp_20261203_2020 run_min_loop.py
  ```

### 4.4 接触判定的局限

- 只检测不提前停：手指照常压到 75°，靠位置误差出力。这是有意的（要的是夹得紧），对怕压的物体请在 profile 里设 `squeeze_deg`。
- 被挡位置离目标不到阈值（四指 8°、拇指 4°）且剩余行程不够 13 帧时判不出来。
- 真手位置环如果很硬，被挡住时位置误差可能很小，这时靠"实测停住不走"那条判据。
- 真手状态里的力矩字段不可用，实际夹持力读不到。

---

## 5. 运行手册

### 5.1 环境

```bash
ssh dobot-pc2
cd ~/atom_calib_clean && export CYCLONEDDS_URI=file://$PWD/config/cyclonedds.xml
PY=~/atom_calib_clean/.venv/bin/python          # 3.10；系统 python3 是 3.8，只用来编译检查
```

手部指令要 FSM=2：遥控器 LB+A（阻尼）→ LT+RT（调试）。

### 5.2 只读检查（任何时候都能跑）

```bash
$PY -m atom_skill.tools.hand_ctl status           # 状态机 + 12 个通道角度
$PY -m atom_skill.tools.hand_ctl watch --seconds 30   # 看哪些通道在动
```

### 5.3 单独测手部序列（不动臂）

```bash
# 1) 预置：四指 140°，拇指转到全对掌 90°（手前面留 12 cm 空间）
$PY -m atom_skill.tools.hand_ctl pose --hand right --preset pinch_ready --apply --log ~/calib_runs/hand_ctl_logs
# 2) 抓（手已被臂送到位之后）
$PY -m atom_skill.tools.hand_ctl grasp --hand right --profile pinch --apply --log ~/calib_runs/hand_ctl_logs
# 3) 松（张开时如果有通道张不开会打印警告）
$PY -m atom_skill.tools.hand_ctl release --hand right --apply
```

`grasp` 不带 `--apply` 是 dry-run，只打印序列。整套 pinch 序列约 3.5 s（四指 140 → 75° 约 1.6 s，下压约 0.5 s）。

抓对时终端大致是：

```
[四指合拢] 触停：有通道碰到物体（实测落后指令 > 8° 或实测停住不走），仍走到目标（只检测）
  ch0 小指  : 指令   75.0° 实测  121.0° 差 +46.0°  提前停住（碰到物体）
  ...
抓握结果：四指接触 [True, True, True, True]  拇指接触 False  -> 有通道提前停住，瓶/物被挡在手里
```

拇指那一步没报接触不代表没压到（行程只有 15.6°）；四指里下面两根应该比 75° 早停 30° 以上。

### 5.4 跑闭环

```bash
cd ~/atom_sorting
~/atom_calib_clean/.venv/bin/python scripts/run_min_loop.py                 # 只看计划
# 真跑：先把源码里 ALLOW_MOTION 改 True，再加 --go --i-have-authorization
ATOM_GRASP_PROFILE=official ~/atom_calib_clean/.venv/bin/python scripts/run_min_loop.py   # 对照
```

### 5.5 自测（不连 DDS，不发指令）

```bash
# 工作区
python -I -X utf8 work/grasp_fix/test_hand_ctl_logic.py .
# PC2
~/atom_calib_clean/.venv/bin/python -I ~/calib_runs/grasp_fix_test/test_hand_ctl_logic.py ~/atom_calib_clean
```

43 项，覆盖：接触符号、空手不误报、四指被挡、拇指被挡、拇指动作期间手指指令保持、预置不符只告警、分级合手、触停（含"被挡点离目标近"和"张开方向不触发"）、释放（空手不误报、食指被钩住、拇指蹭到篮沿、已张开的手）。假手的挡点角度写在测试里，可以按真机实测改。

---

## 6. 上机检查清单（按顺序）

1. **FSM=2，手能动**：`status` 看状态机；`pose --preset open --apply` 看手有没有反应。
2. **空手摆 pinch_ready**：`pose --preset pinch_ready --apply`。确认拇指转到掌前方、没有蹭到东西。
3. **量角度比例**（§3.2 的缺口，10 分钟）：空手 `pose --q6 "102,102,102,102,53.6,90" --apply` 再 `--q6 "75,75,75,75,53.6,90"`，从侧面拍照，和 URDF 预测对比（近端关节弯曲 M1：44° / 60°，M5：37° / 51°）。或者跳过，直接看第 5 步的早停量。
4. **臂把手送到名义位姿**：腕轴离桌 85 mm，掌正对瓶，手指水平垂直于进入方向，沿掌法线侧向进入（§3.5）。
5. **抓**：`grasp --profile pinch --apply --log ...`，看输出。四指都到位、没有早停 = 瓶不在手里，不要抬。
6. **先抬 3–5 cm** 看掉不掉，再跑完整流程。抬之前目视确认。
7. **打滑**：先把拇指下压从 38° 往 30° 试（`--thumb-press 30`，模型里两者等效），不要继续加深四指。
8. **进入时瓶被推倒或推远**：调 X_w / Y_w（各 ±10 mm 一档），窗口见 §3.5。
9. **放置**：释放点 TCP 离桌不低于 150（建议 170），全程不翻腕。第一次只做"抬到悬停高度 → 到篮子上方 → 松手"，不做完整闭环。
10. **松手后看终端**：出现"释放时通道 … 张不开"就不要撤退，目视确认瓶在篮里、没挂在手指上。
11. **瓶落在篮沿上或篮外**：先量瓶在手里相对 TCP 的实际偏移（松手前拍一张），再调投放点；一次只调一个方向。

---

## 7. 未完成与优先级

| 优先级 | 项 | 归属 |
|---|---|---|
| P0 | 真机按 §6 跑一遍，把结果（早停角度、有没有夹住、有没有掉）记下来 | 本会话 / 现场 |
| P0 | 臂侧：传 `table_box`，抓取高度按"腕轴离桌 85 mm"；执行侧向进入；手姿态按 §3.5 | 臂侧会话 |
| P0 | 臂侧：lift 之前判断 `_hand_commander["last_grasp"]["trapped"]`，没夹到就不抬 | 臂侧会话 |
| P0 | 臂侧：`plan_place` 释放高度加下限 150（建议 170）；retreat 之前判断 `_hand_commander["last_release"]["stuck"]` 为空 | 臂侧会话 |
| P1 | 实测 DDS→真实角度比例，收紧 §3.2 的假设 | 现场 |
| P1 | 确认触觉传感器有没有；有的话用力控替代位置误差出力 | 现场 |
| P1 | `hand_ctl status` 里左右手 12 个读数完全相同（169.5, 172.8, 169.7, 169.4, 53.6, 164.2），原因没查。可能是镜像数据，也可能是上电同姿势；不影响右手抓取 | — |
| P2 | `~/wiggle_prep.py` 的 COMMON 没有 `--log`，点测不留证据 | — |
| P2 | 模型没算瓶倾倒、摩擦滑移、被动手指张开；瓶里装多少也没量 | — |
| P2 | 篮沿高度 100、篮尺寸 420 × 250 都是投影估算；释放高度下限 150 依赖这两个数，上机用深度图核一次 | 现场 |

---

## 8. 已知坑

- **前向叉入不行**：Ø65 的瓶过不了四指尖，各种预置都是 0。只能侧向。
- **拇指必须在上臂移动前转好**：进入后再转已经晚了；预转越接近全对掌越好（150 → 15，90 → 88，等径圆柱）。
- **别从缩略图判断瓶高**：相机光轴下俯 42°、看瓶视线约 65°，竖直方向压缩得厉害；"Ø65×115"就是这么来的。
- **拇指旋转 90° 是 DDS 下限**：结构侧摆只用了 75°（上限 80°），有余量；95° 没有一致的好处。
- **备份是替换之后补建的**：第一次推送时备份命令写坏，文件先被替换。备份从本地原件副本上传，md5 与原件一致，但中间有几分钟线上没有备份。之后每次替换都先校验线上 md5。
- **PC2 上 `py_compile` 会顺手写 `__pycache__`**，无害。
- **PC2 无外网**；下载的 URDF / STL 放在 `work/o6_model_data/`，按不可信数据处理，脚本放 `work/grasp_sim/`，用 `python -I` 跑。
- Windows 控制台打印 ✓ 要 `python -X utf8`；某张输出 png 正被占用时再写会报 `Invalid argument`，换个输出目录即可。
- 离线扫描时每个位姿约 0.2 s；轮廓瓶的 SDF 只算瓶子包围盒内的点，否则慢 10 倍。

---

## 9. 文件与证据索引

**PC2**

| 路径 | 说明 |
|---|---|
| `~/atom_calib_clean/atom_skill/tools/hand_ctl.py` | 新版，md5 `f5def6ce` |
| `~/atom_sorting/scripts/run_min_loop.py` | 新版，md5 `c2b6e373` |
| 同目录 `*.bak_grasp_20261203_2020` | 原件，md5 `fe68ab4e` / `59647add` |
| `~/calib_runs/grasp_fix_test/` | 自测脚本与输出（`test_310.txt`、`test_38.txt`） |
| `~/calib_runs/hand_ctl_logs/` | 手部指令 / 实测日志（目前只有 15:22 那次 wiggle 的） |

**工作区**

| 路径 | 说明 |
|---|---|
| `atom_skill/tools/hand_ctl.py` | 与 PC2 新版一致 |
| `work/grasp_fix/run_min_loop.py` | 与 PC2 新版一致 |
| `work/grasp_fix/test_hand_ctl_logic.py`、`test_output.txt` | 自测与最近一次输出 |
| `work/grasp_fix/hand_ctl.pc2_before.py`、`work/last_motion_src/run_min_loop.py` | 原件副本（md5 `fe68ab4e` / `59647add`） |
| `work/grasp_sim/bottle_shape.py` | 瓶型：实测轮廓 `REAL_KNOTS`、椭圆 / 放大变体 |
| `work/grasp_sim/o6grasp.py` | URDF 正运动 + STL 点云 |
| `work/grasp_sim/pose_sim.py` | 逐姿态推进（进入 + 闭合序列）与指标 |
| `work/grasp_sim/strategy_scan.py`、`run_grid.py`、`grid_report2.py` | 策略定义、网格扫描、报告（里面的第一代 `GraspSim` 已弃用，现用 `pose_sim`） |
| `work/grasp_sim/selfcheck.py`、`work/grasp_sim/out/selfcheck_v3.png` | 早期名义位姿自检与手的构型图（第一代模型） |
| `work/grasp_sim/run_shapes.py`、`shapes_report.py` | 瓶型 × 闭合深度扫描与报告 |
| `work/grasp_sim/out/grid2_report.txt`、`tolerance_maps2.png` | §3.3 的表和容差图 |
| `work/grasp_sim/out/shapes_report.txt`、`shape_depth_maps.png` | §3.4 的表和热图 |
| `work/grasp_sim/out/bottle_rows.json`、`bottle_profile.json`、`bottle_zoom_*.png` | §2.1 的测量数据和放大图 |
| `work/last_motion_data/` | 18:05 的 RGB / 深度帧和 `cl_measure.json` |
| `work/o6_model_data/` | 官方 URDF 与 STL（下载件） |

**外部资料**

- Linker Hand O6 产品手册 V1.3：https://iqr-robot.com/files/linker-hand-o6-manual-20260611.pdf（结构转角、力指标、控制方式、温升提示）
- Linker Hand O6 产品页：https://www.linkerbot.cn/details/LinkerHandO6（速度、四指弯曲角度 1.61 rad）

---

## 10. 交接一句话

抓法已经换成"拇指先全对掌、侧向叉入、四指合到 75°"，代码在 PC2 上，离线算下来名义位姿能夹住；接下来轮到臂侧把手送到"腕轴离桌 85 mm、掌正对瓶、沿掌法线侧向进入"，投放置于 TCP 离桌 170 mm 左右，然后上机抓一次、把早停角度记回来。
