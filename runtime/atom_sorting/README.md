# Dobot Atom-W 桌面饮料瓶分拣赛事接口包 (`atom_sorting`)

面向 **YOLO + 传统数值 IK** 赛题路线的统一封装骨架，具备以下特性：
1. **双固件无缝兼容**：自动探测当前机台固件——新机 **1120 RC (`rt/upper/cmd + rt/lower/cmd`)** 与 **1200 beta5+ (`rt/posctl/cmd`)** 共用同一套上层 API；
2. **末端执行器解耦**：灵巧手（傲意 `ROH-A001` / 灵心 `Linker Hand O6`）与大寰二指夹爪（`AG-160-95`）统一走 `open/pregrasp/grasp/release`，换手只需改 `config/robot_config.yaml` 中的 `type` 与 `tcp_offset`；
3. **透明传统 7-DOF 数值 IK**：`atom_skill/kinematics.py` 仅依赖 `numpy`，实现已真机校验（误差 `≤0.009 mm`）的 20 轴正运动学 + 解析雅可比 + 阻尼最小二乘 (DLS-IK) + 零空间姿态正则 + 多初值重启；
4. **固定头姿 3D 标定（与手型和升降解耦）**：`scripts/calibrate_handeye.py` 仅需 5~6 个腕部/ArUco 3D 点即可通过 Kabsch/SVD 求解 `T_base_cam` 与 `T_head_pitch_cam`，对升降高度 `hips_height` 严格不变；
5. **稳健 3D 感知**：`atom_skill/perception.py` 自动枚举 D455（不硬编码序列号），同时兼容非侵入式读取 `web_studio6`，内置 RANSAC 桌面拟合 + 内缩 ROI 分位深度 + 深度空洞射线求交兜底（消除 `xyz: null`）+ 篮内瓶过滤；
6. **硬安全护栏**：默认 `dry_run=True, allow_motion=False`（零写通道），所有动作执行前强制校验工作空间包络盒、动态桌面高度下限、升降行程、未标定锁和限速裁剪。

## 快速运行（全离线 / 纯只读，不驱动电机）

> 在 PC2 上运行含 DDS/相机的命令时，请用 `~/miniforge3/envs/Atom/bin/python` 代替 `python3`。

```bash
# 1. 运行全套离线单元测试（FK / DLS-IK / 升降不变性 / SVD标定 / 空洞兜底感知 / 安全护栏）
python3 tests/verify_offline_and_readonly.py

# 2. 在 PC2 上追加纯只读真机检查（固件自动识别 + DDS 只读状态 + web_studio6 实时场景）
~/miniforge3/envs/Atom/bin/python tests/verify_offline_and_readonly.py --live-readonly

# 3. 固定头姿 6 点标定离线仿真
python3 scripts/calibrate_handeye.py --dry-run-sim

# 4. 赛事 Baseline 分拣示例（默认 dry_run=True 安全仿真）
python3 examples/baseline_sorting_demo.py --source web_studio
```

## 上电、上使能与调高安全速查（1120 RC 新机必读）

> 完整 SOP、异常排查与状态机说明见 **[docs/operation_and_safety_sop.md](docs/operation_and_safety_sop.md)**。

1. **严禁对升降 3 轴盲目上使能**：1120 RC 固件下升降轴（索引 `0..2`）靠下使能机械抱闸锁死，**日常上使能一律只执行默认上肢 17 轴命令，绝不加 `--include-lift`**（脚本现已内置防塌互锁，非 `FSM=2` 会硬拦截）！
2. **无手机 App 标准开机流程（已实机验证）**：
   - **开机前先人工把头部托平并扶住**（断电/阻尼态时头部会下垂，低垂上电会触发头部俯仰限位报警、红灯慢闪；`status` 会给出 `[ALARM] head_pitch ...` 提示）；
   - 开机自检完成（`FSM=0`）→ 手柄 **`LB+A`** 进阻尼态（`FSM=1`，下肢锁抱闸）；
   - PC2 执行 `~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py enable --confirm`（仅上肢 17 轴，升降保持 `0/3 | mech_brake=LOCKED`）；
   - 若需调高：手柄 **`RB+B`**（准备态，PC1 自动安全托举下肢）→ 按**底盘确认键 + `RB+A`**（运动态）→ **`RB+UP/DOWN`** 调至目标高度 → **`LB+A`** 锁抱闸；
   - 进入底层控制：在阻尼锁抱闸态按 **`LT+RT`** 进 `FSM=2`（调试态）；
   - 关机前务必先停程序并按 **`LB+A`** 进阻尼锁抱闸，再按底盘电源键关机。
3. **仓库文档索引**：
   - [开机、上使能、状态切换与安全作业手册（SOP）](docs/operation_and_safety_sop.md)
   - [EmbodyLink 实机使用与对接文档](docs/embodylink_guide.md)
   - [机械结构、运动学建模与手眼/TCP 标定规范](docs/kinematics_and_calibration.md)
   - [PC2 SSH 通道规范文档](docs/ssh_setup.md)
