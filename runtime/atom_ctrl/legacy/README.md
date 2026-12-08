# legacy —— 现网 18:14 版的归档（退化基线）

本目录现在是 **2026-12-04 18:14 现网版**的完整快照，用于：
1. **退化/回退**：`plan_task_fast.py --algo legacy` 直接运行这里的 `plan_task.py`；
2. **等价性对照**：`bench/validate_equiv.py` 的 baseline；
3. **历史留痕**：15:17 旧版在 `archive_1517/`。

## 内容

```
legacy/
  atom_sorting/
    atom_skill/      kinematics / collision_volume / perception / end_effector / skill / calibration / motion_backend
    scripts/         plan_task.py（18:14 现网版） / pipeline.py / self_collision_check.py / ik_multiseed.py
                     task_run_reference.py（18:09 现网执行器 c459a49f，含 P2 修复；仅参考，不参与规划）
    config/          robot_config.yaml / calibration.yaml
    models/          best_atomw_v3.pt（22 MB，便于离线复现）
  archive_1517/      plan_task.py（15:17 旧版）
  archive_1656/      plan_task.py（16:56 版，速度上限仍 12）
  sdk_config/        jointLimit.json / atomW_controlParams.json
  manifest.md5       所有 .py / .yaml 的 md5
```

来源：
- `plan_task.py` ← `work/grasp_integration/plan_task.py`（18:14 版，md5 `11662f82337aef65c41e201d0437f663`；相对 16:56 只改速度上限 12→16）；
- `task_run_reference.py` ← `work/grasp_integration/task_run.py`（18:09 版，md5 `c459a49fc74720caa60fade660f6716e`，已含 P2 闸门修复）；
- 其余 ← `work/offline_pc2/atom_sorting/`（PC2 镜像）；
- SDK 配置 ← `work/ctrl_1920/official/`。

## 18:14 版相对 15:17 的关键变化

- 新增 `--arm left` 左臂镜像层（关节 `S=[1,−1,−1,1,−1,1,−1]`、位姿 `y→−y`、腰/头取反）；
- `TABLE_MARGIN` 改为 `--table-margin` 真正生效（`TM`）；
- `BOTTLE_LIFT_TOL_MM` 从 `-6` 放宽到 `-10`（只放松瓶，手仍 `TM`）；
- 起始姿态限位检查 `tol_out=10°`，回位点 `q_home` 夹回限位内；
- 短抬段临时放开肘角到 `ELBOW_PLACE`（0~110°）；
- 左臂限位 `_LIM_PLAN`、左臂抓取偏置回退到右臂配置、输出镜像回左臂世界；
- 18:14 把速度上限 12→16（保持器 fine 8 / transit 16 / abs 20）。

## 用法

```bash
# 本地离线（不需要设 ATOM_ROOT：入口会自动指向本目录）
python ../plan_task_fast.py --algo legacy --offline \
  --capture-dir <capture> --out /tmp/legacy_plan

# 左臂
python ../plan_task_fast.py --algo legacy --offline \
  --capture-dir <capture> --out /tmp/legacy_left --arm left --target-cls green_bottle
```

`--algo legacy` 时入口会自动设置：
- `ATOM_ROOT` → `legacy/atom_sorting`（若未显式设置）
- `ATOM_SDK_CFG` → `legacy/sdk_config`（若未显式设置）
- `ATOM_YOLO` → `legacy/atom_sorting/models/best_atomw_v3.pt`（若未显式设置）

## 校验

```bash
cd legacy && md5sum -c manifest.md5
```
