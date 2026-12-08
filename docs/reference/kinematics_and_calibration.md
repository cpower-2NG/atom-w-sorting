# Dobot Atom-W 机械结构、运动学建模与手眼/TCP 标定规范

> 本文档结合官方 URDF（`Dobot-Arm/dobot_atom_urdf`、`Dobot-Arm/dobot_atom_ros2`）与真机 PC2/PC1（`192.168.8.13` / `192.168.8.234`）实时 DDS 反馈（`rt/posctl/state`、`rt/upper/state`、`rt/lower/state`、`rt/hands/state`）交叉验证得出。

---

## 1. 机械结构总览（22 DOF 轮式人形 + 双 6-DOF 灵巧手）

实机为 **Dobot Atom-W（轮式双臂人形机器人）**：
- **底盘与升降腿（`hips_q[3]`）**：2 驱差分轮底盘 + 3 自由度串联俯仰升降机构（`calf_pitch` → `thigh_pitch` → `waist_pitch`，全部绕 `+Y` 轴旋转，通过三轴耦合实现竖直升降并保持上身直立）。
- **躯干旋转（`waist_q[1]`）**：1 自由度偏航（`torso_yaw`，绕 `+Z` 轴）。
- **双 7-DOF 机械臂（`left_q[7]` / `right_q[7]`）**：`shoulder_pitch(Y) → shoulder_roll(X) → shoulder_yaw(Z) → elbow_pitch(Y) → elbow_roll(X) → wrist_pitch(Y) → wrist_yaw(Z)`，为标准 **S-R-S（7-DOF 冗余臂）** 构型。
- **头部云台（`head_q[2]`）**：`head_yaw(Z) → head_pitch(Y)`，挂载 **RealSense D455（RGB-D）** 与 **DECXIN 双目 RGB** 相机。
- **末端执行器（`rt/hands/*`）**：双侧 6-DOF 灵巧手。对照《ATOM-W 用户手册 V1.0》p.19 实物图与腕部 D405 实拍外观，**本机实际安装为灵心灵巧手 `Linker Hand O6`**（6 主动 + 5 被动自由度，全长 177 mm / 掌宽 76.5 mm / 掌厚 40 mm；PC1 统一映射到 `rt/hands/*` 6 轴：`pinky, ring, middle, index, thumb_bend, thumb_rotation`，单位 `rad`），双腕另各挂载 1 颗 **RealSense D405** 近距 RGB-D 相机。
- **升降抱闸安全机制（⚠️ 实机踩坑警示）**：《ATOM-W 用户手册》p.35/38 与《DobotEX App 用户手册》p.16（2.2.4 节）确认，ATOM-W 仅下肢升降 3 轴带失电机械抱闸——在阻尼态（`LB+A`）/ 下使能 / 急停时自动抱闸锁死，上半身不会下塌；**但一旦对升降 3 轴（索引 `0..2`）上使能，电磁抱闸会立即松开！在 1120 RC 固件下，若此时处于零力矩（`FSM=0`）、阻尼（`FSM=1`）或未持续以高刚度（`kp=800, kd=40`）推流 `rt/lower/cmd` 的调试态（`FSM=2`），躯干会在重力下瞬间塌落并触发 `8752` 硬件过流保护。** 详细操作规范见 [operation_and_safety_sop.md](operation_and_safety_sop.md)。位控模式下 `hips_height` 官方安全行程为 **`240 ~ 690 mm`**（DobotEX App 手册 p.27）。

---

## 2. 精确运动学链参数（已与真机 `rt/posctl/state` 误差 ≤ 0.009 mm 验证）

### 2.1 升降链（`chassis` → `waist_pitch_Link`）

| 关节名 | DDS 索引 | 父连杆 → 子连杆 | Origin `xyz (m)` | 轴向 | 限位 `(rad / deg)` |
|---|---|---|---|---|---|
| `calf_pitch_joint` | `hips_q[0]` / `lo[0]` | `chassis` → `calf_pitch_link` | `[-0.025, 0, 0.3117]` | `+Y` | `[-0.9076, +1.0996]` (`-52.0° ~ +63.0°`) |
| `thigh_pitch_joint` | `hips_q[1]` / `lo[1]` | `calf_pitch_link` → `thigh_pitch_Link` | `[0, 0.0015, 0.3000]` | `+Y` | `[-0.7156, +2.3213]` (`-41.0° ~ +133.0°`) |
| `waist_pitch_joint` | `hips_q[2]` / `lo[2]` | `thigh_pitch_Link` → `waist_pitch_Link` | `[0, 0, 0.4000]` | `+Y` | `[-2.3038, +0.9075]` (`-132.0° ~ +52.0°`) |

- **软件限位口径说明**：上表采用 URDF / 位控侧较严格限位；官方《SDK 开发指南 V2.1》p.10 给出的 1120 底层限位为 `J0 ∈ [-2.5656, +3.0194]`, `J1 ∈ [-0.71, +2.338]`（`+133.96°`）, `J2 ∈ [-2.338, +0.9075]`（`-133.96°`）。若升降轴意外塌落到底（`hips_height ≈ 100 mm`），`J1` 会压到约 `+135.2°`（略超软上限 `1.3°`），需严格按 [operation_and_safety_sop.md](operation_and_safety_sop.md) 恢复。
- **`hips_height` 精确定义**：`waist_pitch_Link` 相对 `calf_pitch_joint` 原点的垂直高度差（mm）：
  $$\text{hips\_height} = \big(0.300 \cos q_0 + 0.400 \cos(q_0 + q_1)\big) \times 1000\text{ mm}$$
  已与真机 `rt/posctl/state`（1200 固件旧机）实测验证误差 **`0.003 mm`**。
  示例工作站姿（`[-25.14°, 69.64°, -44.26°]`）对应实际 `hips_height ≈ 556.9 mm`，且三轴之和 `q0 + q1 + q2 ≈ 0°` 保持腰部水平。

### 2.2 躯干与头部链（`waist_pitch_Link` → `head_pitch_link`）

| 关节名 | DDS 索引 | 父连杆 → 子连杆 | Origin `xyz (m)` | 轴向 | 限位 `(rad / deg)` |
|---|---|---|---|---|---|
| `torso_yaw_joint` | `waist_q[0]` / `up[0]` | `waist_pitch_Link` → `torso_yaw_Link` | `[0, 0, 0.1833]` | `+Z` | `[-2.97, +2.97]` (`±170.2°`) |
| `head_yaw_joint` | `head_q[0]` / `up[15]` | `torso_yaw_Link` → `head_yaw_link` | `[0, 0, 0.3092]` | `+Z` | `[-1.57, +1.57]` (`±90.0°`) |
| `head_pitch_joint` | `head_q[1]` / `up[16]` | `head_yaw_link` → `head_pitch_link` | `[0, 0, 0.0410]` | `+Y` | `[-0.87, +0.61]` (`-49.9° ~ +35.0°`) |

> 实机当前头部处于 `head_yaw = -5.72°`, `head_pitch = +34.21°`（正向为低头俯视桌面）。

### 2.3 双臂 7-DOF 运动学链（`torso_yaw_Link` → `wrist_yaw_Link`）

> 经与真机 `rt/posctl/state` 数值比对，PC1 运控内部采用对称肩宽参数（与 `atom-w-p2.urdf` 一致，`x=0, y=±0.1285 / ±0.078`），FK 位置误差 **`≤ 0.009 mm`**，姿态误差 **`≤ 0.001°`**。

| # | 关节名（`side`=`left`/`right`） | DDS 索引（左 / 右） | Origin `xyz (m)`（左 / 右） | 轴向 | 限位 `(rad)`（左 / 右） |
|---|---|---|---|---|---|
| 1 | `{side}_shoulder_pitch_joint` | `up[1]` / `up[8]` | `[0, +0.1285, 0.2395]` / `[0, -0.1285, 0.2395]` | `+Y` | `[-2.97, +2.97]` |
| 2 | `{side}_shoulder_roll_joint` | `up[2]` / `up[9]` | `[0, +0.0780, 0]` / `[0, -0.0780, 0]` | `+X` | `[-0.43, +3.14]` / `[-3.14, +0.43]` |
| 3 | `{side}_shoulder_yaw_joint` | `up[3]` / `up[10]` | `[0, 0, -0.1340]` | `+Z` | `[-2.97, +2.97]` |
| 4 | `{side}_elbow_pitch_joint` | `up[4]` / `up[11]` | `[0, 0, -0.1310]` | `+Y` | `[-0.87, +3.14]` |
| 5 | `{side}_elbow_roll_joint` | `up[5]` / `up[12]` | `[+0.1453, 0, 0]` | `+X` | `[-2.97, +2.97]` |
| 6 | `{side}_wrist_pitch_joint` | `up[6]` / `up[13]` | `[+0.05345, 0, 0]` | `+Y` | `[-1.57, +1.57]` |
| 7 | `{side}_wrist_yaw_joint` | `up[7]` / `up[14]` | `[+0.0850, 0, 0]` | `+Z` | `[-1.57, +1.57]` |

**关键几何特征（对 IK 非常重要）**：
- **零位构型（全关节 = 0°）为标准「前伸 L 型」**：
  - 大臂竖直向下：`-Z` 方向总长 `134.0 + 131.0 = 265.0 mm`；
  - 小臂水平向前伸出：`+X` 方向总长 `145.3 + 53.45 + 85.0 = 283.75 mm`；
  - 零位时 `wrist_yaw_Link` 在 `waist_pitch_Link` 坐标系下的精确坐标为：`[+283.75, ±206.50, +157.80] mm`，姿态 `[0°, 0°, 0°]`（完全吻合官方示例中的 `[400, ±206, 158, 0, 0, 0]`）。
- **实机自然下垂姿态**：实机当前 `elbow_pitch ≈ +82°~84°`（说明 `elbow_pitch` 正向绕 `+Y` 使前臂向下垂落；前臂平伸作业区间在 `elbow_pitch ≈ -30° ~ +30°`）。
- **单臂最大伸展半径**：大臂 `265.0 mm` + 小臂（至腕偏航轴心）`283.75 mm` ≈ **`548.75 mm`**（叠加灵巧手掌心约 `160 mm` 后，肩关节至掌心最大可达半径约 **`708 mm`**）。

---

## 3. 真机 `rt/posctl/cmd`（`MoveL` / `posctl_state`）坐标与欧拉角约定

> **固件区分提醒**：`rt/posctl/*` 仅存在于 **1200 位控固件**（旧机）；**当前新机为 1120 RC 固件，无 `rt/posctl/*` 话题**，所有实时关节角一律直接读取 `rt/upper/state` + `rt/lower/state`（单位 `rad`），运动学公式与坐标系约定在两套固件上完全一致。

经实机数值验证（误差 ≤ 0.009 mm / 0.001°）：
1. **参考基坐标系**：**`waist_pitch_Link`**（原点在 `torso_yaw_joint` 下方 `183.3 mm` 处，`+X` 朝正前桌方向，`+Y` 朝机器人左侧，`+Z` 朝正上方）。`left_pose` / `right_pose` 包含 `torso_yaw_joint`（`waist_q[0]`）旋转，不含升降高度。官方 App 界面（p.26–27）给出的工作空间范围：左臂 `X ∈ [-540, +540] mm, Y ∈ [-150, +750] mm, Z ∈ [-170, +950] mm`（右臂 Y 对称 `[-750, +150] mm`，双臂中线重叠宽 `300 mm`），`hips_height ∈ [240, 690] mm`。
2. **末端原点（TCP）**：**严格位于 `{side}_wrist_yaw_Link` 腕部偏航轴心（`dx = 0 mm`）**，**不含法兰（`+50.75 mm`）、不含转接板（附录 C.1/C.2/C.3：`ROH-A001` 转接法兰 14.0 mm、`Linker Hand O6` 适配器 15.2 mm）、不含灵巧手掌心偏移**。结合 `Linker Hand O6` URDF（手底座至四指 MCP 根部 `92.7 ~ 102.7 mm`），`wrist_yaw_Link` 到抓 Ø65mm 饮料瓶掌心 TCP 的理论初值约为 `dx ≈ 155 ~ 170 mm`、掌心法向 `dy ≈ ±35 ~ 45 mm`。
3. **姿态欧拉角约定**：`[rx, ry, rz]`（单位 `deg`）为 **外旋 XYZ / 内旋 ZYX**：
   $$R = R_z(r_z)\,R_y(r_y)\,R_x(r_x)$$
4. **未切位控模式的坑（已发现）**：当 `control_mode == 0`（MIT 模式）且全轴下使能时，`rt/posctl/state` 汇报的 `joint_q` 处于限位默认值，**不是当前真实物理关节角**；真实关节角在任意模式下均需以 `rt/upper/state` + `rt/lower/state`（单位 `rad`）为准，或先切入 `control_mode == 1`（位控）后再读 `posctl_state`。

---

## 4. 手眼外参 & 手部 TCP 现状调查结论

| 标定项 | 官方文档 & URDF 核查结果 | PC2 本地文件系统 | 结论 |
|---|---|---|---|
| **头部 D455 外参**（`T_head_cam` / `T_base_cam`） | ✅ **已从《用户手册》p.20 视野图确认精确固定下倾角 `25.0°`**（垂直 FOV 58°：上 4° / 下 54°；双目 57°：上 3.5° / 下 53.5°）<br>❌ 4 份官方 PDF 与公开 URDF **均未给出光心相对 `head_pitch_link` 的精确 XYZ 平移（mm）** | ❌ 无标定文件（仅有语音用 `camera.ini` 写 `index=12`） | **以 `pitch=+25.0°` 为先验，实机 5~6 点标定解出精确平移与角微调** |
| **双腕 D405 外参** | ⚠️ `atom-w-p2.urdf` 仅有支架估计 `[+20, ±20, +40] mm`、偏航 `±210°`，无光心精确外参 | ❌ 无标定文件 | 主感知用头部 D455，腕部 D405 作可选近距微调 |
| **双灵巧手 TCP**（`T_wrist_tcp`） | ✅ 已从附录 C.1–C.3 拿到腕法兰 `+50.75 mm`、`Linker Hand O6` 适配器 `15.2 mm` 及 O6 掌指尺寸（理论抓瓶 TCP `dx ≈ 155~170 mm, dy ≈ ±35~45 mm`） | ❌ 无标定文件 | **实机单瓶试抓 5 分钟精校 `T_wrist_tcp`** |

---

## 5. 手部 TCP 与手眼外参标定方案（面向 12.4 交付的最快最稳方案）

### 5.1 第一步：手部掌心抓瓶 TCP 标定（`T_wrist_palm`）
灵巧手抓饮料瓶采用**水平侧向包络握持**（手掌朝向内侧，五指环抱瓶身中部）：
1. **初始几何测量（卷尺/卡尺，2 分钟）**：
   - 测量从 `wrist_yaw_joint` 轴心（腕部最末端左右摆动轴）沿腕部 `+X` 方向到「灵巧手握紧标准饮料瓶时瓶身中心轴」的距离 `tcp_x`（典型值约 **`150 ~ 175 mm`**）；
   - 测量沿掌心法向的偏移 `tcp_y`（左手朝 `-Y` 约 `-25 ~ -35 mm`，右手朝 `+Y` 约 `+25 ~ +35 mm`）以及上下偏移 `tcp_z`（通常 `≈ 0 ~ -10 mm`）。
2. **实机验证与精校（5 分钟）**：
   - 固定一个饮料瓶在桌面已知标记点，用 `UI_Control` / 点动脚本将灵巧手移动到最佳抓瓶姿态（闭合手指恰好稳定抱住瓶身而不推倒）；
   - 记录此时 `wrist_pose = [x, y, z, rx, ry, rz]`；随后仅绕腕部旋转 `±20°`（或换另一侧手抓同一标记点），用最小二乘反解 `p_wrist_to_tcp` 使两种姿态下算出的瓶中心重合（精度可达 `±2~3 mm`）。

### 5.2 第二步：头部 D455 手眼外参标定（`T_base_cam` 与 `T_head_cam`）
**核心思路：固定标准站姿与头部俯仰角 → 桌面 5~6 点 3D-3D 刚体配准（Kabsch / SVD）**（比传统棋盘格 Eye-to-Hand 快 3 倍，且直接消除 URDF 头部装配误差与 D455 深度系统偏置！）：
1. 锁死赛事标准机位：`hips_height` 固定（如当前 `557 mm` 或统一 `560 mm`）、`waist_q = [0°]`、`head_q = [0°, 34°]`；
2. 在白桌抓取区内贴 **6 个清晰标记点**（或依次在 6 个位置直立摆放 1 个标准饮料瓶，覆盖桌面前/后/左/中/右，并尽量包含 1~2 个垫高点以提供 Z 轴变化）；
3. **相机侧采集**：头部 D455 拍图并读取每个标记点（或瓶盖中心）的对齐深度反投影 3D 坐标 $P_{\text{cam},i} \in \mathbb{R}^3$；
4. **机械臂侧采集**：用机械臂把已标定好 TCP 的灵巧手（或手腕前端固定一根指向针）依次轻触这 6 个点，记录对应的基坐标点 $P_{\text{base},i} = T_{\text{base},\text{wrist},i} \cdot p_{\text{tcp}}$（1200 固件可直读 `rt/posctl/state`，**当前 1120 RC 新机读 `rt/upper/state` 并经本节解析 FK 计算**）；
5. **SVD 刚体求解**：计算最优 $(R, t) = T_{\text{base},\text{cam}}$ 并校验全部点残差 **RMSE < 5 mm**；
6. **解耦到头部连杆（兼容抬头/转头）**：同步计算并保存
   $$T_{\text{head\_pitch},\text{cam}} = T_{\text{base},\text{head\_pitch}}(q_{\text{calib}})^{-1} \cdot T_{\text{base},\text{cam}}$$
   后续运行时无论 `head_q` 或 `waist_q` 是否微调，均可通过解析 FK 实时算出准确的 $T_{\text{base},\text{cam}}(q)$。
