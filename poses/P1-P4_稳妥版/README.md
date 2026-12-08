# Atom-W 拍照姿态（P1–P4）· 程序 / 离线验证 / 预期图

> **2026-12-05 追加**：如果觉得这版偏“端盘子”，请看最新 **H1/H2 合掌大盘**（双掌合托 Ø30 cm 大盘、腰 −15°、双手间距 28–29 cm）：
> `../H1-H2_合掌大盘/`；动态版 D1–D4 在 `../D1-D4_动态版/`。本目录保留为“稳妥版”，单臂为主、最容易放取。

> 日期：2026-12-05  
> 机器人：Dobot Atom-W（1120 RC 固件）  
> 代码位置：`runtime/atom_ctrl/pose_show.py`（执行）、`runtime/atom_ctrl/render_pose_show.py`（离线出图）  
> 本目录：方案说明 + 规划 JSON + 离线日志 + 150 dpi 预期图  
> 状态：**仅离线验证**。运动学、官方关节限位、`ctrl_hold.validate_move` 对拍、假保持器全状态机仿真均通过；**未上真机**。

---

## 1. 四个姿态

| | 姿态 | 一句话 | 纪念品位置 | 右 TCP / 左 TCP（mm，基座系） | 关键特征 |
|---|---|---|---|---|---|
| **P1** | 托盘献宝 | 右臂前举，掌心朝上；四指上翘、拇指侧挡 | 右掌心 | (430, −195, 270) / 左臂不动 | 最稳、最容易放取；离桌 +305 |
| **P2** | 高擎火炬 | 右臂向右侧上方举起过肩、接近头高，肘微屈 | 右掌心 | (403, −350, 463) / 左臂不动 | 单臂上举，剪影最醒目；离桌 +498 |
| **P3** | 双臂呈献 | 左右臂向两侧展开、双掌朝上，像“献宝/谢幕” | 左右掌心各一件 | 右 (450, −250, 304)；左 (451, 254, 300) | 对称、适合合影；两件纪念品 |
| **P4** | 招手迎宾 | 右手在头侧张开手掌打招呼；左手胸前托盘 | 左掌心 | 右 (402, −261, 427)；左 (430, 195, 270) | 最像“接待/合影”动作；右手挥手、左手托宝 |

![总览](figs/overview.png)

单姿态六视图（与仓库里“导航点抓取位”图同一画风：右侧视 / 俯视 / 斜视 + 三张手部近景）：

| P1 托盘献宝 | P2 高擎火炬 |
|---|---|
| ![P1](figs/tray.png) | ![P2](figs/torch.png) |
| **P3 双臂呈献** | **P4 招手迎宾** |
| ![P3](figs/dual.png) | ![P4](figs/wave.png) |

### 1.1 关节解（度，右/左臂顺序：肩俯/肩滚/肩偏/肘/前臂滚/腕俯/腕偏）

| 姿态 | 右臂 q | 左臂 q | 右手型（小指/无名/中/食/拇指弯/拇指转） | 左手型 |
|---|---|---|---|---|
| P1 tray | `3.4, -0.9, 3.7, -19.1, 89.4, -4.5, -15.7` | 保持起始 | `120,120,120,120,20,130` | 不动 |
| P2 torch | `-57, 17, -21, 32, -7, -68, -71` | 保持起始 | `135,135,135,135,25,125` | 不动 |
| P3 dual | `-4, -2, -12, -18, 95, 10, -22` | `-8, 30, -21, -19, -115, -27, 15` | `120,120,120,120,20,130` | 同右 |
| P4 wave | `-25, 8, -29, 4, -101, -27, -73` | `-6.4, -0.6, -29.6, -7.6, -77.6, -47.5, 20.2` | `176.7×4, 53.6, 165`（张开） | `120,120,120,120,20,130` |

> 头部：P1 `[0, 6]°`、P2 `[-18, 2]°`、P3 `[0, 5]°`、P4 `[0, 4]°`（yaw, pitch；由保持器 head 组线性过渡，≤10°/s）。  
> 腰部不动，腿/升降不动；所有臂段都是关节空间直线，单段单关节 ≤60°。

---

## 2. 和现有动作层的关系

复用方式与 `display_pose.py` 完全一致，没有改保持器/执行器：

| 层 | 文件 | 本程序怎么用 |
|---|---|---|
| 保持器 | `ctrl_hold.py` | 只经 `/tmp/atom_ctrl_hold.cmd` 发 `move`；臂段 `motion_class=fine`、`expect_now_deg`；头段 `profile=linear`。100 Hz 保持、关节限位、跟踪中止、重力下垂闭环都在保持器里 |
| 执行器 | `task_run.py` | 复用 `TR.Arm`（规划器同款运动学）、`TR.gate_segment`（段关卡）、`TR.gate_preshape`（手型关卡）、`TR.ALLOWED_ALARMS / REF_CHAIN_TOL_DEG / POSE_TOL_DEG` |
| 指令客户端 | `hold_cmd.py` | 复用 `write_cmd / wait_result / read_state` |
| 规划器 | `plan_task.py` / `display_pose.py` | 没有直接调用计划文件；在 `pose_show.py` 内用同一套 `AtomKinematics`、同一套球链自碰/桌面/软限位盒检查，生成同格式的 `segments` |
| 灵巧手 | `hand_ctl.HandCommander` | 一个 DDS 同时控 12 通道；只改指定手的 6 个通道，另一手保持当前值；20 Hz keepalive |

**没有**：切状态机、写 `rt/lower/cmd`、动升降/腰/腿、自动抓取。纪念品由人放/取。

---

## 3. 怎么运行

### 3.1 PC2 上（真机）

前提与 `display_pose.py` 相同：保持器已 HOLD、FSM=2、右手前方留空、桌面高度与规划一致。

```bash
PY=~/atom_calib_clean/.venv/bin/python
$PY ~/atom_ctrl/pose_show.py --list
$PY ~/atom_ctrl/pose_show.py --pose tray              # 干跑：只规划+检查+写 plan
$PY ~/atom_ctrl/pose_show.py --pose tray --go         # 真机执行
$PY ~/atom_ctrl/pose_show.py --pose dual --go --hold-s 60
$PY ~/atom_ctrl/pose_show.py --pose wave --go --no-head   # 头不动
```

- 默认 `--speed 6`（保持器 fine 上限 8）；赶时间可 `--speed 8`。
- 展示位保持：按 Enter 或 `touch /tmp/atom_pose_reset`；也可 `--hold-s N` 定时。
- **一次只执行一个姿态**（`--go` 与 `--pose all` 互斥）。换姿态重新跑一遍即可；每次都会从当前实测重新规划。
- 预检会核对：HOLD / FSM=2 / 上肢 17/17 / 推流 ≥90 Hz / 仅 lift 告警 / 升降高度差 ≤5 mm / 各臂参考与首段起点 ≤3° / 头部参考与规划起点 ≤3°。

### 3.2 离线（不连 DDS）

本目录的 `logs/final_dry_all.log`、`logs/final_sim_all.log` 是下面两条命令的原样输出（在开发机 Windows + Python 3.12 上跑）：

```bash
# 干跑：4 个姿态全部规划 + 路径检查 + validate_move 对拍
python -X utf8 work/pose_show/pose_show.py --pose all --out work/pose_show/out

# 仿真：用 out/sim_hold_state.json 假保持器把整条执行状态机跑完（每个姿态前重置）
python -X utf8 work/pose_show/pose_show.py --pose all --sim --out work/pose_show/out
```

离线跑需要把路径指到工作区镜像（PC2 上不设这些环境变量）：

```bash
export POSE_SORTING=<workspace>/work/offline_pc2/atom_sorting
export POSE_CALIB=<仓库根>/runtime/atom_calib_clean
export POSE_CTRL_DIR=<仓库根>/runtime/atom_ctrl
export POSE_STATE_FILE=<workspace>/work/display_pose/testdata/hold_state.json
export POSE_CMD_FILE=<workspace>/work/pose_show/out/cmd.json
export POSE_JOINT_LIMITS=<仓库根>/config/jointLimit.json
export POSE_JOINT_LIMIT=<仓库根>/config/jointLimit.json
```

### 3.3 出图

```bash
# 先干跑生成 plan JSON，再出图（需要工作区的 work/ 资产：URDF 网格 + 离线采集 pose）
POSE_ASSETS=<workspace>/work \
python -X utf8 poses/P1-P4_稳妥版/code/render_pose_show.py \
  --plan-dir <workspace>/work/pose_show/out --out <workspace>/work/pose_show/figs --dpi 150 --overview
```

`render_pose_show.py` 只读本地 URDF/网格/plan JSON，不连 DDS；它不在 PC2 上运行，只用于出“预期图”。出图资产默认取 `<仓库>/work`，不在该布局时用 `POSE_ASSETS` 指过去。

---

## 4. 离线验证结果

### 4.1 干跑（`final_dry_all.log`）

- 4/4 规划成功；每个子段都过：桌面净空、自碰球链、软限位盒、SDK 关节限位、单段 ≤60°。
- `ctrl_hold.validate_move` 对拍：**全部 OK**（4 姿态共 48 段）。
- 目标位自碰（球链最小面距）：

| 姿态 | 段数 | 臂运动合计* | 桌内净空最小 | 自碰最小 | 目标位自碰 |
|---|---:|---:|---:|---:|---:|
| P1 tray | 8 | 88.3 s | 148.6 mm | 56.5 mm | 56.5 mm |
| P2 torch | 8 | 91.2 s | 262.4 mm | 47.5 mm | 49.0 mm |
| P3 dual | 16 | 182.3 s | 165.1 mm | 59.1 mm | 59.1 mm |
| P4 wave | 16 | 199.9 s | 149.7 mm | 47.6 mm | 47.6 mm |

\* 臂运动合计 = 抬起 + 到展示位 + 原路返回 + 回起始；不含展示位保持、手型动作与关卡。`--speed 8` 约可再省 25%。

### 4.2 仿真（`final_sim_all.log`）

- 4/4 完整状态机跑通：`head_set → raise_* → hand_* → display_* → hold → return_* → hand_restore_* → park_* → head_rest`。
- 每个姿态开始前把 `out/sim_hold_state.json` 重置到 12-04 采集的起始状态，避免上一姿态的回位夹限位影响下一姿态。
- 手部在仿真中跳过（无 DDS），臂段全部 `ARM-DONE`，实测偏差 0.00°。

### 4.3 尚未验证（必须如实看待）

- **没有上真机**。真机的重力下垂、TCP 误差、手部实际姿态、纪念品放取稳定性都未测。
- 左臂起始实测 `q4=88.2°`，比官方 `jointLimit.json` 的 `84.8°` 大 3.4°（12-04 采集就是这样）。程序允许“从限位外往限位内走”，但**回位目标会被夹到 83.8°**（限位内 1°），所以左臂不会完全回到起始角，差约 4.4°。上机时请先看 `ctrl_hold.py status` 的左臂实测：若你的机器人左臂本来就在限位内，这个夹取不会发生。
- P3/P4 的左臂肘滚 `−115°`、P2 的右臂肩俯 `−57°` 等是离线 IK 解；真机在极限附近可能因重力/摩擦到不了位，段关卡会拦住（实测偏差 >7° 即停），不会硬闯。
- 纪念品只是示意尺度（Ø30–40 mm、金色球/小奖杯/红礼盒），**没有做碰撞/抓取建模**；实物必须很轻（建议 <50 g）、底面平整，放取时人手不要碰手臂。
- 头部在 P2/P4 有小角度 yaw/pitch 过渡；如果现场头姿/相机线缆不适合转，加 `--no-head`（保持起始头姿，臂段规划也按起始头姿复核）。

---

## 5. 安全注意事项

1. **上机前先空手手测**：`task_run.py --hand-check`（左右各一次），确认手型通道方向与限位。
2. **展示位保持时人手不要离开急停/手柄**；纪念品放好后先退开，再按 Enter/复位。
3. **复位前必须取走纪念品**——复位会移动手臂，未取走可能掉落。
4. 只在保持器 HOLD、FSM=2、上肢 17/17、推流正常时执行；任何一段失败程序立即停住，保持器继续 HOLD，不自动继续。
5. 桌面高度/升降高度/腰部姿态一变，必须重新干跑规划；`offline=true` 的旧计划不要直接重放。
6. 头部过渡是保持器 head 组线性运动；若现场头部有机械/线缆限制，先小角度试。

---

## 6. 参考与灵感（上网查的资料）

这些是“姿态剪影”的参考，不是把图片直接贴进图里：

- **宇树 G1 展厅手势**（挥手、击掌、双手平举、飞吻等）——人形机器人拍照姿态的真实案例：  
  <https://english.news.cn/20250423/4e59c993828945c796d67303045412ac/c.html>
- **自由女神像举火炬**——P2“单臂上举、掌心托物”的经典剪影：  
  <https://en.wikipedia.org/wiki/Statue_of_Liberty>
- **罗丹《思想者》**——托腮/近距离互动姿态的参考（本版未实现，作为备选）：  
  <https://en.wikipedia.org/wiki/The_Thinker>
- **服务机器人托盘/迎宾**——P1 的“前举托盘 + 四指护栏”沿用仓库里 `display_pose.py` 的已验证思路。
- **图面风格**——沿用仓库 `render_waypoints.py` / `render_display_pose.py` 的“三全视 + 三近景 + 尺寸/坐标标注”版式（也就是你给的“导航点 5/9 抓取位”那张图的画风）。

---

## 7. 文件清单

```
../P1-P4_稳妥版/
├── README.md                       # 本文件
├── code/
│   ├── pose_show.py                # 规划 + 执行（与 runtime/atom_ctrl 里的同一份）
│   └── render_pose_show.py         # 离线六视图出图
├── plans/
│   ├── P1_tray_plan.json           # 干跑生成的计划（含 segments/检查/手型/纪念品/出图参数）
│   ├── P2_torch_plan.json
│   ├── P3_dual_plan.json
│   └── P4_wave_plan.json
├── figs/
│   ├── tray.png  torch.png  dual.png  wave.png   # 150 dpi 六视图
│   └── overview.png                              # 四姿态总览
└── logs/
    ├── final_dry_all.log           # 4 姿态干跑 + validate_move 对拍
    └── final_sim_all.log           # 4 姿态假保持器全状态机
```

运行时文件在仓库 `runtime/atom_ctrl/`（本目录 `code/` 保留同一份副本，便于单独取用）。`render_pose_show.py` 只用于开发机出图，PC2 上不需要。
