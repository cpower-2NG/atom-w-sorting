# 分析交接：2026-12-04 晚间（左臂成功 / 右臂高刚度两轮失败 / 现状与代码）

> 目的：把这一晚的实跑情况、当前问题、实际在用的代码完整交给另一个会话分析。
> 机器人现在已交还：FSM=1 阻尼、升降抱闸锁死、双手张开、双臂初始位、无本项目进程、增益已恢复厂商默认。
> 代码现状：本地源与 PC2 `~/atom_ctrl` **md5 完全一致**（见 §2）。

---

## 1. 结论先行

| 项 | 结果 |
|---|---|
| 左臂完整控制（镜像层） | **成功**。左手抓雪碧→蓝篮一次跑通；拍照核验 `in_basket=blue_basket`；右手橙→红也已在篮内（`in_basket=red_basket`） |
| 右臂抓取（指腹捏） | 抓取位闭环与接触都很好，但**运输/短抬阶段两次失败**，原因不同（见 §4） |
| 右臂高刚度（kp=800） | 跟踪确实变好（进近 0.2–0.8°，短抬 0.77°，原来 3–5°），但出现过 **j2 伺服报警 `error_code=29056`**，已回滚增益 |
| 保持闸门 | 发现**单指判据误报**：3 指仍被挡（100–109°）、仅第 0 指回闭，就判“瓶已滑出”。这是本次 17:00 中止的直接原因，修复很小（§5 P2） |
| 虎口抓 | **仍未实现**，目前是指腹捏取（四指被挡 102–112° 但接触点在指腹），虎口差约 2 cm |
| 升降高度 | 发现隐藏变量：多次回阻尼累计下沉 ~19 mm，会把肘角/桌沿余量全部顶到边界（§5 P4） |

---

## 2. 实际在用的代码（唯一可信源 = 本地工作区）

部署路径 PC2 `~/atom_ctrl`，与本地 md5 一致：

| 文件 | 本地源 | md5 |
|---|---|---|
| `plan_task.py` | `work/grasp_integration/plan_task.py` | `973b461c6a8c5c912c8637d7c23562f9` |
| `task_run.py` | `work/grasp_integration/task_run.py` | `7aacba352bbae882f8222c0e6d802e1d` |
| `ctrl_hold.py` | `work/ctrl_1920/ctrl_hold.py` | `d8ba0f27413d561fbe0492ab62c44506` |
| `test_task_run_pure.py` | 同目录 | `c6d530e4300571f00388be8bbda6b03e`（89 项） |
| `test_left_arm_pure.py` | 同目录 | `b361ff58a3568d3873de46f168b3002f`（10–14 项） |
| `sim_exec.py` | 同目录 | `22dbb49fddd5c7fb445d2f434b5722eb`（支持 `arm=left`） |
| `plan_review.py` | 同目录 | `1cb4a81e61a41387b44a189996616727`（打印 arm） |
| `hand_ctl.py` | `atom_skill/tools/hand_ctl.py`（PC2 `~/atom_calib_clean/...`） | `9b66f984e454581220c1aa25085c1163` |

架构（不变）：
- **保持器** `ctrl_hold.py`：唯一写 `rt/upper/cmd`，100 Hz；读 `jointLimit.json`/`atomW_controlParams.json`（启动时读增益）；执行 `/tmp/atom_ctrl_hold.cmd` 的 move 指令并校验（速度档位、限位、settle、expect、跟踪中止）。
- **规划器** `plan_task.py`（Atom 环境）：YOLO→3D→桌面平面→IK/路径检查→`task_plan.json`。`--arm left` 时内部镜像（见 §3）。
- **执行器** `task_run.py`（calib venv）：预检→手型闸→进场闭环校正→侧入→抓取位二次校正→闭手→短抬→过篮→松手→回位；臂段写 cmd 文件交保持器，手经 `HandCommander`。
- **手** `hand_ctl.py`：`HandCommander`，`rt/hands/cmd` 50 Hz，`Gains sdk kp=50/kd=2`，profile `pinch`。

### 2.1 关键常量（当前值）

**保持器**（`ctrl_hold.py`）：
```
MOVE_PEAK_DEG_S=6.0  MOVE_PEAK_TRANSIT_DEG_S=12.0  MOVE_PEAK_ABS_DEG_S=15.0
MOVE_SETTLE_DEG=8.0  MOVE_EXPECT_TOL_DEG=5.0  MOVE_TRACK_ABORT_DEG=8.0  MOVE_STILL_ABORT_DEG=3.0
MOVE_MAX_STEP_DEG=100
```

**规划器**（`plan_task.py`）：
```
X_W=205（窗口 185~235）  Y_W CLI 默认 17（目标窗口 8~55）  ZT CLI 默认 85（窗口 65~105）
HAND_DROP_MM=42（真实 36~38，留 4 余量）  TABLE_MARGIN=25（--table-margin 现已真正生效）
BOTTLE_R=33  BOTTLE_LIFT_TOL_MM=-10（仅瓶、抓取瞬间）  LIFT_SIDE_MM=50
ELBOW_OK=(15,110) 拾取段   ELBOW_PLACE=(0,110) 投放/短抬
UPRIGHT 10/15（拾取）  35/40（投放）   速度 6/12（CLI 上限 12）
```

**执行器**（`task_run.py`）：
```
POSE_TOL_DEG=7  HOLD_STALL_DEG=8（“仍夹着”：每个接触手指实测 ≥ 指令+8）
GRASP_ALIGN_MAX_DEG=10  SAG_MAX 60mm/10°  KEEPALIVE 20 Hz
PINCH_READY=[140]*4+[53.6,90]  HAND_OPEN=[176.7]*4+[53.6,165]
```

**手**（`hand_ctl.py`）：
```
GRASP = finger_q=75, thumb_rot=90, thumb_press=38（preset pinch_ready 先行）
contact_threshold 8°/拇指 4°；松手顺序 = 先张四指（≥140°）再收拇指（165°）
```

### 2.2 左臂镜像层（已完成并验证）

- 关节：`q_left = S∘q_right`，`S=[1,−1,−1,1,−1,1,−1]`；腰 `waist_left=−waist_right`；
- 位姿：`(x,y,z)→(x,−y,z)`，rpy `(rx,ry,rz)→(−rx,ry,−rz)`；
- 规划器：真实场景镜像进“右臂世界”，原右臂规划器跑完再镜像回；相机/点云/桌面用**真实**腰头位姿，仅查询与结果处 `y→−y`；
- 左臂限位：`jointLimit.json` 下标 13..19（左臂）按 S 镜像成规划帧限位；当前姿态小幅越界时**回位点夹回限位内**（本次 89.6→84.0）；
- 执行器：`IDX0=1`、段组 `left_arm`、`HandCommander(side="left")`、抓取位 `Y_w` 乘 `ysign=−1` 回右臂约定；计划 `arm` 与 `--arm` 不一致时预检拒绝；
- 验证：FK/IK 镜像恒等 0.0；`test_left_arm_pure` 全过；`sim_exec` 全程；PC2 部署自检自动跑。

---

## 3. 这几轮实跑的时间线

### 3.1 左臂（成功，16:03–16:07）

- `--hand-check --arm left`：左右手状态**独立**（最大差 32.7°），左手预置 pinch_ready、停流 10 s 保持正常；
- 规划（12:14 真实采集离线复核 + 现场 live）：绿瓶（真值轴心约 379,147）→ 蓝篮（约 679,222）；
- 实跑 `left_run_160318.out`：
  - 进近各段实测偏差 0.8–3.4°；transit 12°/s 接受；
  - 抓取位闭环残余 1.0 mm/0.5°；`X_w=205.8 Y_w=17.4 zt=96.7`；
  - 闭手：**四指全部接触**（96.9/92.6/89.5/97.8）+ 拇指 50.7；
  - 短抬/过篮/下放每段“仍夹着”；跟踪 ≤5.6°；
  - 松手：先四指（51.3°）再拇指（90→165°），无卡滞；回位全过；
  - 拍照核验：绿瓶 `in_basket=blue_basket`，橙瓶 `in_basket=red_basket`。
- 附带修复：抓取位对准后重建短抬段的起点改用最后一条对准段终点 `q_after`（原 `chain_ok=False`，现链完整）。

### 3.2 右臂高刚度第一轮（16:13–16:31，kp=800/kd=20、腕 12；速度 8/16）

- 改动：`atomW_controlParams.json` 两臂 kp 200→800，kd 肩/肘 20、腕 12；保持器 caps 8/16/20；规划器上限 16；
- 现场：橙瓶先摆在 x≈350（离身体太近）→ 肘角只有 13–14°，低于验证下限 15° → `[BLOCK]`；请用户前移 6cm 到 x≈400 后规划通过；
- 实跑 `fast2_r_163131.out`（8/16）：
  - 进近跟踪 **0.23–0.79°**（非常好）；
  - `GRASP-POSE-ACTUAL X_w=205.1 Y_w=17.0 zt=95.5`；
  - 闭手接触 `[True, True, False, True]`（通道顺序 [小指,无名,中,食]：中指 77.0 未接触；无名指 83.7 仅高出阈值 0.7°）；
  - 短抬段跟踪 3.45°，随后**食指回闭到 82.0** → 保持闸门判“瓶已滑出”中止；
  - 状态查出 **`right_arm[1] error_code=29056`（0x7180），servo_state=1**，j2 实测 4.23 vs 参考 12.41（**8.18°**）；
  - 结论：j2 伺服保护→关节卸力→手臂下垂→瓶滑出；`clear-errors` 后 7/7 恢复，但在伸展位持瓶时**再次**报警。
- 算术：该段最大跟踪误差 3.45°，kp=800 时指令力矩 ≈ 800×0.06 = **48 N·m**（j2 额定 56），kp=400 ≈24，kp=200 ≈12。手部捏力是手内内力，传到肩只有几 N·m，**不是 j2 过载的原因**。

### 3.3 回滚与拆分增益（16:37–16:47）

- 速度回滚 6/12（保持器 + 规划器 caps）；
- 先恢复 kp=200；用户选择“肩/肘 800、腕恢复 200/1”的拆分档；
- `robot_ctl.py enable --confirm` 重新使能上肢（j2 恢复 7/7）；保持器重启（日志确认 `肩 800/20.0 肘pitch 800/20.0 腕 200/1.0`）。

### 3.4 升降高度发现与修正（16:47–17:00）

- 规划连续卡在 `transit->pre_approach`（肘角 9–14°）与 `pre->grasp`（桌沿净空 −2.4 mm，桌面倾斜 6.4°）；
- 根因：**hips 从 521.8 累计下沉到 502.9**（每次回阻尼 3–5 mm）。基座系随躯干下沉 → 桌/瓶相对肩膀变高 → 腕轴目标抬高 → 肘角被压到 13° 以下、桌沿余量变负；
- 用户按 SOP 调高回 **523.0 mm**；头在阻尼中低垂触发 `head[1] pos` 限位标志，托平后恢复；
- 重新规划（标准 zt=85、6/12）：**14 段、臂运动 71 s、ok=True**；抓取位复核 `X_w=205.2 Y_w=17.0 zt=97.2`；dry-run 通过。

### 3.5 右臂高刚度第二轮（17:00–17:05，拆分增益、6/12）

- 实跑 `k800_r_170052.out`：
  - 进近/对准跟踪 0.2–0.9°；
  - `GRASP-POSE-ACTUAL X_w=204.5 Y_w=17.0 zt=97.4`；
  - 闭手：**四指全部接触，被挡在 107.8/111.2/102.5/109.9°，拇指 53.0**（非常扎实）；
  - 短抬段跟踪 **0.77°**；
  - 随后保持闸门报 `第 0 指已合到 74.7°（目标 75°+8°）：瓶已滑出` 并中止；
  - 事后读手：第 0 指 74.9，其余三指仍 **108.6/100.9/109.3** —— **瓶子很可能还在手里**，是单指判据误报；
  - 我 touch 退出并张开右手（瓶子落地），右臂沿原路反向 8 段回到初始位（跟踪 0.3–0.9°）。

---

## 4. 当前问题（按优先级）

### P1 虎口抓未实现（指腹捏取）
- 现象：四指被挡在 102–112°（很深的包角），但接触点仍在**指腹**；虎口（拇指与食指之间的掌根开口）距瓶身还差约 2 cm；
- 已试：`--grasp-offset 30,20`（等效 X_w≈175）在远瓶位能规划、抓取后在运输中滑瓶；`40,20`/`50,20` 侧入路径被挡；`--xw 185/195` 可规划但未实跑；
- 需要：重新设计“手斜向插 + 掌根贴瓶”的进近几何（`--approach-yaw-deg` 10° 验证过、15° 擦边、≥20° 手压桌），或离线重新做 URDF 抓取搜索（现有结论：X_w 185–235 / Y_w 25–55 时 106/392 位姿夹住，但那是“捏住”而不是“虎口咬住”）。

### P2 保持闸门单指误报（本次 17:00 中止的直接原因）
- 现逻辑（`task_run.gate_holding`）：对 `contact_idx` 里**每一根**手指，实测必须 ≥ `finger_q+8`；任一低于即判“瓶已滑出”；
- 证据：17:00 轮，第 0 指 74.7°、其余三指 100–109°，瓶子仍在手里；
- 建议：改为“**至少 2 根接触手指仍被挡**”（与 `gate_grasp` 的 `min_finger_contact=2` 一致），并记录被挡根数；只有全部松脱才中止。注意与 16:31 轮的区别：那轮是 j2 卸力导致的真实下垂，单指判据只是“结果”，不是原因。

### P3 j2 伺服报警 29056（kp=800 下的风险）
- 现象：16:31 轮 8/16、kp=800/kd=20（腕 12）时，右臂 j2（肩俯仰）`error_code=29056`、servo_state=1；清错后伸展位持瓶再次触发；拆成“腕 200/1”后 17:00 轮未再报警（但只跑了一个短抬）；
- 未知：29056 = 0x7180 的位定义（过流/过压/编码器/跟随误差？）。SDK 文档/头文件里没找到码表；
- 建议：先拿到码表；再用“空手 vs 持瓶、6/12 vs 8/16、kp 400/600/800”做一个小矩阵（每次只看 j2 的逐关节跟踪误差与 dq，不要只看 max）；
- 现有判据：kp=800 时 3.45° 误差 ≈48 N·m（额定 56）；kp=400 ≈24 N·m。若要保留 800，至少把 j2 单独降档或限制持瓶段的加速度。

### P4 升降高度漂移（隐藏变量，影响所有几何）
- 每次 LB+A 回阻尼，hips 下沉 3–5 mm；本次从 521.8 累计到 502.9，直接把肘角/桌沿余量顶穿；
- 建议流程：**每轮开始先看 `hips_height`，<520 mm 就用手柄调高**（SOP：LB+A → RB+B → 底盘确认键+RB+A → RB+UP → LB+A）；规划器应把 hips 写进日志并在 <515 时告警。

### P5 桌面平面拟合不稳
- 同一场景不同帧：倾斜 3.7–6.9°、瓶处桌面 z 在 −36 → +1.4 mm 之间跳；RANSAC 可能被篮壁/箱体影响；
- 影响：zt 目标、桌沿余量、抓取高度都会跟着漂（本次因此出现 zt=104.9 贴闸门、−2.4 mm 穿桌等一连串边缘失败）；
- 建议：平面健全性检查加“与瓶底/篮底点云高度的一致性”；或改用固定桌面模型（每次只标定一次）。

### P6 肘角 15° 下限与近瓶位
- 右臂在瓶 x≤380、y≈−150 附近时，进近位需要肘 9–14°，低于真机验证区间 15–110°；当前只能靠挪瓶；
- 备选：把拾取段下限降到 10–12°（风险：接近直臂奇异）；或改抓取几何（X_w/ψ）；或坚持挪瓶到 x≥410。

### P7 手部捏力与闭合角
- 指令 finger_q=75°，实际被挡在 90–112°（过闭合 15–37°）；手部 kp=50/kd=2 时电机大概率已到扭矩限幅，**单纯降 kp 效果有限**；
- 若放宽闭合角（如 80°），保持闸门阈值（指令+8°）会立刻把“弱接触指”（曾出现 83.7°）判成滑出——需要同步改闸门余量，或先把抓取做深让所有手指都挡在 90° 以上。

### P8 速度
- 8/16 已实现并实测（进近 0.2–0.8°），但因 P3 回滚到 6/12；P2/P3 解决后可重试 8/12（先只提 transit 更稳）。

---

## 5. 给分析会话的建议顺序

1. **先修 P2**（10 行以内）：`gate_holding` 改为 ≥2 指仍被挡；补一条单测（4 指接触、1 指回闭 → 仍通过；3 指回闭 → 失败）。
2. **再做 P3 的码表与矩阵**（决定刚度档位能否保留 800/20；若不能，退回 400/10 或只降 j2）。
3. **P4/P5 工程化**（hips 门槛、平面一致性检查），否则每次“边缘失败”都会换一个症状。
4. **最后攻 P1 虎口**（离线 URDF 搜索 + 小步实跑），这是产品目标，不是稳定性问题。

---

## 6. 复现命令（PC2）

```bash
# 部署（含保持器时 WITH_HOLD=1 只复制、不重启）
bash work/grasp_integration/deploy_to_pc2.sh
WITH_HOLD=1 bash work/grasp_integration/deploy_to_pc2.sh

# 保持器（FSM=1 下起，然后手柄 LT+RT）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/ctrl_hold.py start \
  --wait-timeout 1800 --max-drop-mm 8.0 --allow-fsm2 --accept-lift-servo --head-move-s 3.0

# 手测
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --hand-check [--arm left]

# 规划（右 / 左）
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py --out ~/atom_ctrl/plans/r_$(date +%H%M%S) \
  --target-cls orange_bottle --speed 6 --transit-speed 12
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py --out ~/atom_ctrl/plans/l_$(date +%H%M%S) \
  --arm left --target-cls green_bottle --speed 6 --transit-speed 12

# dry-run / 执行
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --plan <plan.json> [--arm left]
~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --plan <plan.json> [--arm left] --go [--stop-after approach]

# 离线自检
python -I -X utf8 ~/atom_ctrl/test_task_run_pure.py          # 89/89
python -I -X utf8 ~/atom_ctrl/test_left_arm_pure.py          # 10（带 --plan 14）
python -I -X utf8 ~/atom_ctrl/test_new_features.py           # 53/53
python -I -X utf8 ~/atom_ctrl/sort_loop.py --selftest        # 7/7
python -I -X utf8 ~/atom_ctrl/sim_exec.py <plan.json>        # 含 arm=left 支持
```

---

## 7. 现场/环境现状（供接手）

- 机器人：FSM=1 阻尼；升降 0/3、机械抱闸 LOCKED；上肢 17/17；**无报码**；双手张开；双臂初始位；hips 517.8（最后一次回阻尼又掉了 5 mm）；
- 增益：已恢复厂商默认（两臂 kp=200；kd 肩 3 / 肘 4（左肘 8）/ 腕 1），备份 `~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json.bak_kp200_20261204_161331`；本次试过的 800 档没有留在配置里，需要时重新写入；
- 进程：无 `task_run/plan_task/ctrl_hold` 在跑；`/tmp/atom_task_*`、`/tmp/atom_ctrl_hold.*`、临时探针脚本已清理；
- 记录：`~/atom_ctrl/logs/left_run_160318.out`（左臂成功）、`fast2_r_163131.out`（j2 报警轮）、`k800_r_170052.out`（单指误报轮）；对应计划和运行时计划都在 `~/atom_ctrl/plans` 与 `~/atom_ctrl/logs`；
- 文档：`docs/handover_local_verified_2026-12-04.md` §15（左臂）、`docs/runbook_pick_place.md`（运行/SOP）。
