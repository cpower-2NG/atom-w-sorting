# 08 · 标定与配置

## 1. 配置文件地图

| 文件（仓库） | PC2 路径 | 作用 |
|---|---|---|
| `runtime/atom_sorting/config/calibration.yaml` | `~/atom_sorting/config/calibration.yaml` | 手眼外参、观察位姿、TCP 名义值 |
| `runtime/atom_sorting/config/robot_config.yaml` | `~/atom_sorting/config/robot_config.yaml` | 工作空间盒、TCP 偏置、分拣规则、手预设 |
| `config/atomW_controlParams.json` | `~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json` | 臂/腰/头增益（拆分刚度） |
| `config/atomW_controlParams.vendor.json` | 同上（备份） | 厂商默认 200 |
| `config/jointLimit.json` | `~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json` | 厂商标称关节限位 |
| `runtime/atom_calib_clean/config/cyclonedds.xml` | `~/atom_calib_clean/config/cyclonedds.xml` | 手侧 DDS 网卡/域 |
| `runtime/atom_calib_clean/atom_skill/config/robot_calibration.yaml` | 同名 | calib 工具的标定结果 |

## 2. 手眼标定（头部 D455）

实测（`calibration.yaml`）：

| 项 | 值 |
|---|---|
| 方法 | ArUco eye-in-hand（`calibrate_handeye.py`） |
| 重投影 | 2.355 px |
| 平移一致性 | 7.30 mm RMS |
| 旋转一致性 | 2.791° RMS |
| 标定观察位姿 | waist 1.385°，head yaw −1.239°，head pitch 28.218°，hips 508.7 mm |
| 动态补偿 | 用 `T_head_pitch_cam` + 当前腰/头角，转头/转腰可跟随 |

> 平面“倾斜 2–3°”主要是外参俯仰残差（2.791°）的镜像，不一定是桌子真的斜；`robust_table_z` 优先用同帧深度箱体顶，不要按平面外推。

## 3. TCP

```yaml
tcp_nominal:
  right_xyz_mm: [170.0, 35.0, 0.0]
  left_xyz_mm:  [170.0, -35.0, 0.0]
  calibrated: false
  note: "solve-tcp FAIL(rmse 30.0mm)；用理论值 170mm，需实测校核"
```

- 规划/执行都按 170/35 名义值；真机误差靠执行器“重力下垂闭环校正 + 抓取位关卡”兜底。
- 换手/换腕/撞过手腕后必须重新标定 TCP；否则抓取位会系统性偏。
- `measure_grasp_offset.py` 可在现场用一次抓取反推偏置，写入 `calibration.yaml`（可选）。

## 4. 增益文件（重点）

`atomW_controlParams.json` 是一个 30 元素数组；保持器读 **下标 12..28** 作为 17 轴上肢：

| 下标 | 关节 | 现行 kp/kd |
|---|---|---|
| 12 | torso | 200 / 5 |
| 13–17 | 左肩 pitch/roll/yaw、左肘 pitch/roll | **800 / 20** |
| 18–19 | 左腕 pitch/roll | **200 / 1** |
| 20–24 | 右肩 pitch/roll/yaw、右肘 pitch/roll | **800 / 20** |
| 25–26 | 右腕 pitch/roll | **200 / 1** |
| 27–28 | 头 yaw/pitch | 200 / 0.25 |

注意：

- 文件里 `index` 字段有一个厂商遗留的重复（22 同时出现在 `right_shoulder_yaw` 和 `right_elbow_pitch`）；**保持器按数组顺序读，不按 `index` 字段**，所以只要顺序正确就没事。不要用脚本按 `index` 建字典。
- 改增益后必须**重启保持器**才生效；FSM=2 下不能直接重启，走 `LB+A → 起新保持器 → LT+RT`。
- 安装/恢复用 `scripts/apply_arm_gains.sh` / `scripts/restore_arm_gains.sh`（会备份原文件）。

## 5. 关节限位（左臂的坑）

- 官方 `jointLimit.json` 左右**不镜像**：左肘标称 `[−90°, 84.8°]`，右肘 `[−25.2°, 206.3°]`；左臂自然下垂肘就是 **89.6°**（固件 `pos_err=0`）。
- 保持器会拒绝把目标发到 84.8° 以上；规划器已按左臂限位镜像检查，并把**回位点夹到 84.0°**。首段起点仍用真实姿态（预检允许 ≤5° 偏差）。
- **不要直接改厂商 `jointLimit.json`**：改宽了会让规划器发到固件未必允许的范围。左臂问题已在规划器侧解决。

## 6. 工作空间与桌高

```yaml
workspace_limits_mm:
  right_arm: {x: [180, 620], y: [-520, 140], z: [-140, 550]}
  left_arm:  {x: [180, 620], y: [-140, 520], z: [-140, 550]}
table_z_margin_mm: 25
```

- 右臂只能到 `y ≤ 140`（中线以左 14 cm）；所以右篮心常在盒外，只能投到近沿（落点偏离篮心 50–80 mm 属正常）。
- 左臂镜像 `y ≥ −140`。
- `TABLE_MARGIN=25 mm` 是手最低点离桌硬线；持瓶瓶底允许 −10 mm（倾斜桌面）。

## 7. 高度

| 项 | 值 |
|---|---|
| SOP 推荐工作高度 | **510–560 mm** |
| 标定观察位姿 | 508.7 mm |
| 实测运行 | 493.6–527.2 mm |
| 规划告警 | `hips < 515` → `hips_low_warn` |
| 执行器预检 | 实测 hips 与计划差 **≤5 mm**，否则拒绝 |

- 进/出调试态会掉 3–4 mm（回阻尼重新抱闸）；多次进出会累积。
- 高度一变，桌面在基座系里的 z 就变；**旧计划必须作废，现场重新取帧规划**。
- 低于 510 不要用 `--zt` 硬顶；用手柄 SOP §3.3 调回。

## 8. 改配置的检查清单

1. 改哪个文件？先确认 PC2 上实际读取路径（见上表），不要改到副本。
2. 备份：`cp file file.bak_$(date +%Y%m%d_%H%M%S)`。
3. 改完先跑 `py_compile`/`test_task_run_pure.py`/`test_left_arm_pure.py`。
4. 增益/限位改动需要重启保持器（先 `LB+A`）。
5. 标定/TCP 改动必须现场重新取帧规划，不能跑旧计划。
6. 记录 md5 与改动原因到 `docs/12_changelog.md`。

## 9. 相关命令

```bash
# 只读状态（不写）
$PYA ~/atom_sorting/scripts/robot_ctl.py status
# 安装拆分增益（开发机执行）
bash scripts/apply_arm_gains.sh
# 恢复厂商默认
bash scripts/restore_arm_gains.sh
```
