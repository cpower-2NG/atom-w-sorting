# 06 · 保持器：100 Hz、8/16 速度、拆分刚度

## 1. 保持器是什么

`runtime/atom_ctrl/ctrl_hold.py` 是**唯一**写 `rt/upper/cmd` 的进程。它把 17 轴上肢（腰 1 + 双臂 7+7 + 头 2）按官方 `moveArm/moveHead` 的格式持续推流：

```
MotorCmd_(mode=0, q=目标弧度, dq=0, tau=0, kp=官方值, kd=官方值) × 17，100 Hz
```

- 启动时读取 `~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json` 的 kp/kd（数组下标 12..28）。
- 在 FSM=1 就起流：目标=实时实测，位置误差恒 0，不产生运动。
- 看到 FSM=2 的首帧，锁定当时实测位姿为固定参考，之后持续保持。
- FSM 离开 2（手柄 `LB+A`）→ 自动停推退出；**不发送任何 `SetFsmId`**。
- 升降：从不写 `rt/lower/cmd`、从不给使能；只监视高度（HOLD 下沉 >8 mm 告警，动作段 >5 mm 中止）。

## 2. 速度档（2026-12-04 定版）

| 常量 | 值 | 含义 |
|---|---|---|
| `MOVE_PEAK_DEG_S` | **8.0 °/s** | 精动作段（进近/侧入/持瓶/投放）峰值 |
| `MOVE_PEAK_TRANSIT_DEG_S` | **16.0 °/s** | 仅 `motion_class="transit"`（空手高位过渡、回程） |
| `MOVE_PEAK_CARRY_DEG_S` | **12.0 °/s**（默认不用） | 仅 `motion_class="carry"`（持瓶高位搬运 `rise->over`）；规划器 `--carry-speed 10/12` 才启用 |
| `MOVE_PEAK_ABS_DEG_S` | **20.0 °/s** | 任何档位都不得越过的硬上限 |
| `MOVE_SETTLE_DEG` | **8.0°** | 接受新指令前，实测与当前参考的最大允许偏差 |

规划器侧：

- `--speed 8 --transit-speed 16`（口语“16/8”）；
- `--speed 6 --transit-speed 12`（保守/跨放/双臂原型）；
- `--speed 8 --transit-speed 16 --carry-speed 12`（持瓶搬运提速；先 10 再 12，见 `docs/14` §4c）；
- 规划器硬上限 16；`plan_task_cross_shift.py` 仍上限 12。

**实测：**

| 配置 | 单瓶总时长 | 臂运动 | 跟踪误差 |
|---|---|---|---|
| 6/12，offset 0 | 107.7 s | 75 s | 0.79–1.09° |
| 8/16，offset 0 | 87.1 s（−19%） | 56 s（−25%） | 0.27–1.45°（p90 ≈1°） |
| 8/16，offset 30,15，fast | **84.2 s** | — | max 1.43°，0 拒收 |

判据：`GATE-PASS` 实测偏差 p90 <3° 且远离 8° 中止线。8/16 满足；j2 在拆分刚度下未再报 29056。

### 2.1 离线速度扫描（2026-12-05）

`bench/speed_sweep.py` 对一份计划逐段算 8/10/12/16/20°/s 下的关节峰值、TCP 线速度/加速度、手角速度：

| 统一 cap | 全段总时长 | 最大 TCP 速度 | 最大 TCP 加速度 | 最大手角速度 |
|---|---|---|---|---|
| 8 | 35.9 s | 0.10 m/s | 0.18 m/s²（0.02 g） | 19 °/s |
| 10 | 28.9 s | 0.13 m/s | 0.27 m/s² | 23 °/s |
| 12 | 24.5 s | 0.16 m/s | 0.39 m/s² | 28 °/s |
| 16 | 19.1 s | 0.21 m/s | 0.67 m/s²（0.07 g） | 37 °/s |
| 20 | 16.6 s | 0.21 m/s | 0.67 m/s² | 37 °/s |

结论：**惯性/动力学不是瓶颈**（全段 <0.1 g，厂商 `max_joint_vel_deg_s=45` 也远未到）。真正的限制是：
贴瓶/贴桌段的跟踪误差会变成抓取位偏差（`Y_w` 闸门 ±5 mm），以及肩滚 j2 的过载风险。
因此不建议“所有段统一 20”：按段分层——

| 层 | 段 | 建议上限 | 依据 |
|---|---|---|---|
| 贴瓶/贴桌 fine | `pre->grasp`、`pre_hover_low->pre_approach`、`grasp->lift_short`、`over->hover`、`short->rise` | **8**（真机试 10） | 跟踪滞后→抓取位偏差；瓶/桌接触 |
| 空手高位 transit | `ready->transit`、`transit->pre_hover`、`hover->retreat`、`retreat->ready`、`lift_vert` | **16**（真机试 18/20） | 空手、离瓶/桌远 |
| 持瓶高位 carry | `rise->over` | **12**（真机试 12） | 瓶在手里；先 10 再 12 |
| 硬上限 | 全部 | 20 | `MOVE_PEAK_ABS_DEG_S` |

真机分级：保持器用 `ATOM_PEAK_FINE/TRANSIT/CARRY/ABS` 环境变量临时抬高（默认不变），规划器 `--speed/--transit-speed/--carry-speed` 配套；
不一致时执行器会 `SPEED-FALLBACK` 自动降速（不会超速）。

**20 s/轮配方（2026-12-05 离线）**：

```bash
ATOM_PEAK_FINE=12 ATOM_PEAK_TRANSIT=20 ATOM_PEAK_CARRY=16 ATOM_PEAK_ABS=20   $PYA ~/atom_ctrl/ctrl_hold.py start ...
# 规划
... --speed 12 --transit-speed 20 --carry-speed 16
```

稳态轮 11 段、臂运动 **20.8 s**（fast 与慢规划逐位一致；保持器 `validate_move` 全接受）。逐段：

| 段 | cap | 时长 |
|---|---|---|
| ready->transit | 20 | 1.23 |
| pre->grasp（侧入） | 12 | 1.70 |
| grasp->lift_short | 12 | 2.49 |
| short->rise | 12 | 1.61 |
| rise->over（carry） | 16 | 3.60 |
| over->hover | 12 | 2.31 |
| hover->retreat | 20 | 1.39 |
| retreat->ready | 20 | 2.12 |
| transit->pre_hover | 20 | 1.23 |
| pre_hover->pre_hover_low | 12 | 1.84 |
| pre_hover_low->pre_approach | 12 | 1.23 |
| **合计** | | **20.8 s** |

> 若要更保守，抓取相关 fine 用 10（总 ~21.4 s）；空手 18（总 ~21.5 s）。

### 2.2 `MOVE_PEAK_ABS_DEG_S=20` 的依据

不是机构极限，是**常量自检线**：早期绝对上限 15，而 transit 16 会被它拒收（`docs/12` 记录），
所以抬到 20 给 transit 16 留 4°/s 余量，防止以后有人把档位常量配到离谱值。厂商
`robot_config.yaml` 的 `max_joint_vel_deg_s=45` 是另一套后端的护栏；执行器真正的安全边界是：
保持器跟踪中止 8°、接受指令前 settle 8°、关节限位、以及 j2 过载历史（2026-12-04 16:31 是腕刚度
800/12 引起，不是速度）。离线扫描显示全段 TCP 加速度 ≤0.07 g、手角速度 ≤37°/s，**20°/s 在动力学上很轻**；
剩余风险是贴瓶段的跟踪误差变成抓取位偏差，所以按上表分层、贴瓶段保持 12（先试 10）。
需要时可用 `ATOM_PEAK_ABS` 再抬，但建议不要超过厂商 45°/s 的一半（22.5）。

## 3. 拆分刚度（腕/臂不同）

PC2 现行 `atomW_controlParams.json`：

| 部位 | kp | kd | 说明 |
|---|---|---|---|
| 肩/肘（左 13–17、右 20–24） | **800** | **20** | 压重力下垂 |
| 腕（左 18–19、右 25–26） | **200** | **1** | 小惯量，避免自激/过载 |
| 腰/头 | 200 | 5 / 0.25 | 厂商值 |
| 手（`hand_ctl.GAINS["sdk"]`） | 50 | 2 | 厂商值，未改 |

### 3.1 为什么不是全 800

2026-12-04 16:31 一次 `j2` 报警 `error_code=29056`：

- 当时是 **肩/肘 800/20 + 腕 800/12 + 持瓶 + 8/16 + 可能卡阻**；
- 短抬跟踪误差 3.45° → `800 × 3.45° ≈ 48 N·m`（j2 额定 56）；
- 同样误差在 kp=200 下 ≈12 N·m。

改成 **腕 200/1** 后：

- 空手伸展位刚度探针：进近 4 段跟踪 **0.33–0.92°**；瓶旁静态保持 5 s 逐关节最大 **0.38°**（kp=200 时 4.3–5.2°）；`max|dq|=0.017 rad/s`；j2 全程 7/7 无报码。
- 持瓶 8/16 全流程：跟踪 0.27–1.45°，j2 无报码。

### 3.2 下垂数据（为什么 settle 放到 8°）

- kp=200：伸展持瓶位稳态下垂 **31–48 mm / 4.3–5.2°**；曾把 `MOVE_SETTLE_DEG` 从 5° 放到 8°。
- kp=800/20 + 腕 200/1：空手伸展位静态 **≤0.38°**；持瓶短抬/转运 **0.27–1.45°**。
- 执行器仍保留“重力下垂闭环校正”：到瓶旁用实测关节 FK 求偏差，原地对准（≤2 次），再重解侧入终点。**刚度提高不替代校正**。

### 3.3 手部

- 手 kp=50/kd=2 是官方 SDK 值，从未改；闭合力由手自己的控制决定，臂 kp 不影响捏力。
- 闭合角：四指 75°、拇指弯 38°、pinch_ready 四指 140°、拇指旋 90°。
- 松手顺序：**先张四指（140°）→ 再收拇指（165°）**；拇指旋转滞后会误报 `RELEASE-STUCK-IGNORED`，最终手型全开即按已松手处理。

## 4. 动作段（保持器内执行）

执行器 `task_run.py` 不直接发臂指令，只写 `/tmp/atom_ctrl_hold.cmd`；保持器每 0.1 s 查一次，校验通过才改参考：

- 单关节行程 ≤100°；峰值 ≤档位上限；臂运动必须带规划起点且与实测偏差 ≤2–3°；
- 同一条 100 Hz 流里 smoothstep 插值；运动轴跟踪误差 >8°、非运动轴漂移 >3°、报码/使能不全/升降下沉 >5 mm → **中止并原地保持**（不弹回、不停流）。
- 腰不开放；线性插值只允许头部（官方 moveHead 方式）。

## 5. 热接管（不掉臂换保持器进程）

需要换参数（速度/刚度/版本）时：

1. 新保持器 `start --takeover --lock-ref`：按旧保持器状态文件的参考锁定，两路指令完全相同；
2. 确认新进程 100 Hz、参考一致；
3. 停旧进程；实测最大间隔 13 ms，实测关节角无扰动。

> 普通升级仍推荐 `LB+A → 改文件 → 重起 → LT+RT`，热接管用于“抬着臂不想掉”的场景。

## 6. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `REJECTED`：实测与参考差 >8° | 伸展位下垂/长段后稳态误差 | 不要硬发；`LB+A` → `LT+RT` 重锁参考 |
| `hold_cmd stop` 后仍拒绝 | stop 只停当前动作段，不改参考 | 同上 |
| `SPEED-FALLBACK` | 旧保持器不认 `motion_class` 或峰值超限 | 自动降速；不是故障，但没提速 |
| `MOVE-REJECT` 峰值 11.76 > 6.0 | 手动 `hold_cmd --plan/--seg` 没传 `motion_class` | 显式 `--dur-s`，或走 `task_run` |
| j2 29056 | 高刚度+腕高刚度+持瓶+高速+卡阻组合 | 腕降 200/1；降速；查卡阻 |
| 升降下沉告警 | 回阻尼前/调试态长时间 | HOLD 告警只看；动作段 >5 mm 自动中止 |

## 7. 启动/停止命令

```bash
PYA=~/miniforge3/envs/Atom/bin/python
# 启动（FSM=1 先起流）
$PYA ~/atom_ctrl/ctrl_hold.py start --wait-timeout 1800 --max-drop-mm 8.0 \
  --allow-fsm2 --accept-lift-servo --head-move-s 3.0
# 状态
$PYA ~/atom_ctrl/ctrl_hold.py status
# 主动退出（必须先 LB+A 回阻尼；FSM=2 下会拒绝/掉臂）
$PYA ~/atom_ctrl/ctrl_hold.py exit --confirm
```

## 8. 相关文档

- 动作段协议/关卡：[04_planning.md](04_planning.md)、`runtime/atom_ctrl/ctrl_hold.py` 头部注释。
- 增益文件与安装：[08_config_calibration.md](08_config_calibration.md)、`scripts/apply_arm_gains.sh`。
- 实测时间线：[12_changelog.md](12_changelog.md)。
