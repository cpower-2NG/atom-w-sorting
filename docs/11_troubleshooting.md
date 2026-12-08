# 11 · 故障字典

> 先保人/保机，再查日志。任何“手臂异常、报码、下沉、压桌”第一动作都是手柄 `LB+A`（或物理急停），不是继续发指令。

## 1. 臂/保持器

### j2 `error_code=29056`（伺服过载/保护）

- **现象**：右臂 j2 报码、`servo_state=1`、卸力下垂；常发生在持瓶短抬/转运。
- **根因（实测）**：肩/肘 kp=800 + 腕 kp=800/12 + 持瓶 + 8/16 + 可能卡阻；短抬跟踪 3.45° → 指令力矩 ≈48 N·m（额定 56）。
- **处理**：
  1. `LB+A` 回阻尼；手托住臂/瓶；
  2. 确认 `config/atomW_controlParams.json` 腕是 **200/1**（不是 800/12）；
  3. `robot_ctl.py status` 看 j2 是否 7/7；必要时 `clear-errors --confirm`；
  4. 降速到 6/12 复跑；
  5. 仍复现 → 查该轴机械/线缆，不要继续加 kp。

### `REJECTED`：实测与参考差 >8°

- **现象**：保持器拒绝任何新动作；`hold_cmd stop` 也无效。
- **原因**：伸展位重力稳态下垂/长段后误差；参考没回到实测。
- **处理**：`LB+A` 回阻尼 → 手托住 → `LT+RT` 回调试 → 重起保持器（参考锁到当前实测）。不要硬发。

### `SPEED-FALLBACK`

- 旧保持器不认 `motion_class` 或峰值超限，自动从 16 降到 8/6/3。不是故障，但没提速。
- 处理：确认 `ctrl_hold.py` 是 `9fb809ab`（8/16/20），按 `LB+A → 起新 → LT+RT` 重启。

### `MOVE-REJECT`：峰值 11.76 > 6.0

- 手动 `hold_cmd.py move --plan/--seg` 没传 `motion_class`，被按 fine 6°/s 拒。
- 处理：显式 `--dur-s`，或走 `task_run.py`（它会传档位）。

### 升降下沉告警 / 高度漂移

- 调试态 PC1 托举，HOLD 只告警；动作段下沉 >5 mm 自动中止。
- 回阻尼会掉 3–4 mm；多次进出累积。
- 处理：`hips` 与计划差 >5 mm 时执行器拒绝；用手柄 SOP §3.3 调回 510–560，重新取帧规划。

### 头低垂 / 红灯慢闪

- 阻尼态头无抱闸，1–2 分钟垂到 39.9°；`head[1] pos_err=1`。
- 处理：零力矩/阻尼态用手托平 → `status` 看标志归零 → 仍红 `clear-errors --confirm`；下次开机先托平。

## 2. 抓取

### 抓握闸门 <2 指，不抬

- **现象**：`gate_grasp` 失败，臂停在瓶旁/短抬前。
- **原因**：瓶被推走、手型没到位、手指被挡位置不对。
- **处理**：不要强抬；看 `GRASP-POSE-ACTUAL` 与现场照片；重新规划/把瓶摆正；必要时换 `--grasp-offset 30,15` 或 `10,0`。

### 单指回闭误报“瓶已滑出”

- 旧逻辑要求每一指都被挡；现网已改成 **≥2 指被挡**（`need=min(2,len)`）。
- 若仍报：看最终手型；≥2 指被挡就继续；只有 0–1 指才是真滑。

### 拇指压瓶盖 / 横推把瓶挤走

- **原因**：`pre_approach` 距真实瓶轴只有 ~62 mm，拇指投影在瓶盖上方；或悬停点偏右。
- **处理**：
  - 自然侧：确认 `--hover-offset 145` 生效（日志 `[hover] 已插入 pre_hover`）；
  - 跨放：`--hover-offset 100 --hover-shift-y 40 --hover-shift-x -20 --approach-yaw-deg -10`；
  - 仍压：加大 shift y（一次 10 mm），不要先加 `--grasp-offset dx`。

### 抓取位关卡拒绝（`|Y_w−规划|>5 mm`）

- 执行器在闭手前做闭环校正；偏差大就停在瓶旁、不闭手。
- 处理：重新规划；确认瓶直立、没被推走；不要用 `--yw` 硬调。

### 深推 `40,20,3` 滑瓶/抓空

- 跨放实测两次表现不一致：一次短抬滑出、一次直接抓空。
- 处理：回到 `30,15,0`；不要用 `40,20,3`/`50,20`。

### 松手 `stuck` 非空

- 先看最终手型：四指 ≥125°、拇指旋 ≥150° → 视为已松手（`RELEASE-STUCK-IGNORED`）。
- 最终手型没张开才是真卡滞：**禁止撤退**，停在篮上方，人工取下后 `touch /tmp/atom_task_exit`。

## 3. 规划

### `[BLOCK] 没有可达的 ...` / `ok=False`

- 目标太近/太远、肘角不在 15–110°、软限位盒外、路径自碰/障碍。
- 处理：换目标（`--target-xy`）、把瓶挪到好抓区（x 400–440、y ∓120–160 附近）、重拍；不要用 `--xw/--yw` 硬顶。

### `pre_hover 插入失败，保留原 pre_approach`

- 该场景 145 绕行不可达；退化为 100 直降，拇指压盖风险升高。
- 处理：先跑一次看现场；必要时改用跨放 shift 方案，或把瓶/桌距调整后重拍。
- 2026-12-05 起规划器优先取"transit 同高横移 + 允许下降途中倾斜 + 三级兜底"，
  右臂原来在近身高位无解的场景也能插入；若仍失败，日志会打 `pre_hover 插入失败`。

### 左臂限位/回位

- 左肘自然位 89.6° > 标称 84.8°；规划器会把回位点夹到 84.0°。
- 若当前姿态越界 >10°，规划器拒绝：先用手柄/遥操作把左臂收回，再规划。
- 执行器运行时校正（`task_run.py` 的 `sdk_limits_bad`）2026-12-05 起按 `--arm` 查对应 7 轴：
  左臂 13–19、右臂 20–26。以前固定查右臂，左肘会被右肘 206.3° 放行、左肩会被右肩 ±90° 误拒。

### `[WARN] 倾斜 >5°` / `hips_low_warn`

- 只告警，不阻断；但说明桌面/外参/高度在边缘。
- 处理：先调高度/重拍；不要只看 `ok=True` 就上机。

### 规划检测不到瓶/篮

- 模型路径错、相机被占用、瓶子被遮挡/截断、头姿不对。
- 处理：确认 `~/vision_test/models/best_atomw_v3.pt`；退出 EmbodyLink；把瓶子往桌里挪；头回正前方。

## 4. 执行/通信

### 预检失败：保持器未 HOLD / FSM 不是 2 / 推流 <90 Hz

- 按 [01_quickstart.md](01_quickstart.md) 重起保持器；不要绕过预检。

### `chain_ok=False` / 起点不接

- 旧执行器历史产物；当前 `task_run.py` 已修 `q_after`。
- 处理：用当前版本重新规划/执行；旧 `task_plan_rt_*.json` 只作记录。

### `InvalidSample` / DDS 读不到

- cyclonedds 0.10.5 在 writer 退出时会返回 `InvalidSample`；代码已过滤。
- 处理：确认 `CYCLONEDDS_URI` 指向正确网卡（`enp111s0`）；`robot_ctl.py status` 能否读到；PC1 是否在线。

### SSH 断/PC2 卡

- 保持器在 PC2 独立运行（nohup/setsid），SSH 断不影响保持；但不要反复重连写流。
- 处理：现场手柄处理；恢复后 `ctrl_hold.py status` 只读核对。

### 低电量/要关机

- 红灯 3 s 间隔闪 = 低电量；先收尾。
- 关机：托头 → `LB+A` → 确认 lift 0/3 → 电源按钮。见 [02_safety.md](02_safety.md)。

## 5. 现场快速诊断命令

```bash
PYA=~/miniforge3/envs/Atom/bin/python
# 只读状态
$PYA ~/atom_sorting/scripts/robot_ctl.py status
# 保持器状态
$PYA ~/atom_ctrl/ctrl_hold.py status
# 看谁在写 rt/upper/cmd
$PYA ~/atom_ctrl/ctrl_hold.py status   # 含 writer/频率
# 计划速览
$PYA ~/atom_ctrl/plan_review.py <task_plan.json>
# 最近日志
ls -lt ~/atom_ctrl/logs | head
```

日志关键词：`TASK-DONE`、`GATE-FAIL`、`GRASP-POSE-ACTUAL`、`MOVE-REJECT`、`SPEED-FALLBACK`、`RELEASE-STUCK-IGNORED`、`HAND-PREGATE`、`chain_ok`。
