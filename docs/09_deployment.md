# 09 · 部署 / 回滚 / 现场交接

## 1. 路径映射

| 仓库 | PC2 | 说明 |
|---|---|---|
| `runtime/atom_ctrl/` | `~/atom_ctrl/` | 规划/执行/保持器/双臂/自检/日志/计划 |
| `runtime/atom_sorting/` | `~/atom_sorting/` | `atom_skill` 基础库、pipeline、robot_ctl、配置、DDS IDL |
| `runtime/atom_calib_clean/` | `~/atom_calib_clean/` | `hand_ctl` + `calibrate_a2` + IDL + calib 配置 |
| `runtime/vision_test/` | `~/vision_test/` | YOLO v3 权重 + 检测脚本 |
| `runtime/atom-w-p2/` + `atom-w-p2*.urdf` | `~/atom-w-p2/`、`~/atom-w-p2-local.urdf` | guardrail 网格/整机 URDF |
| `config/atomW_controlParams.json` | `~/sdk_1120_rc/1120_rc/sdk/config/` | 拆分增益；安装前备份 |

PC2 用户 `dobotpc2`，SSH 别名 `dobot-pc2`（`192.168.8.13:22`）。详见 `docs/reference/operation_and_safety_sop.md` 与 `docs/reference/ssh_setup.md`。

## 2. 部署脚本

```bash
cd <本仓库>
bash scripts/deploy_to_pc2.sh
```

默认只传代码（atom_ctrl / atom_sorting / atom_calib_clean），不传 60 MB 模型和 31 MB 网格。

| 环境变量 | 作用 |
|---|---|
| `WITH_MODELS=1` | 传 `vision_test/`（含 v3 权重） |
| `WITH_MESHES=1` | 传 `atom-w-p2/` + URDF |
| `WITH_GAINS=1` | 安装拆分增益到 SDK 配置（自动备份） |
| `HOST=dobot-pc2` | SSH 别名 |

脚本做的事：

1. `tar | ssh` 传目录到 `~`（覆盖同名文件；不删除远端多余文件）；
2. 逐项 md5 校验（本地 vs 远端）；
3. 远程双环境 `py_compile`；
4. 远程离线自检：`test_task_run_pure.py`（91/91）、`test_left_arm_pure.py`（10/10）、`test_new_features.py`（53/53）、`sort_loop.py --selftest`（7/7）；
5. 写 `~/atom_ctrl/deploy_ok.txt`（时间 + 核心文件 md5）。

**不做**：不连 DDS、不碰机器人、不切 FSM、不重启保持器。

## 3. 首次/换机 bootstrap

```bash
# 1) 确认 SSH
ssh dobot-pc2 'hostname; uname -a; python -V'

# 2) 部署全套 + 增益 + 模型 + 网格
WITH_MODELS=1 WITH_MESHES=1 WITH_GAINS=1 bash scripts/deploy_to_pc2.sh

# 3) 确认模型路径
ssh dobot-pc2 'ls -lh ~/vision_test/models/best_atomw_v3.pt'

# 4) 确认环境（不需要 pip install；PC2 已有 Atom / calib venv）
ssh dobot-pc2 '~/miniforge3/envs/Atom/bin/python -c "import numpy,yaml,cv2,torch,ultralytics,pyrealsense2,cyclonedds; print(\"Atom OK\")"'
ssh dobot-pc2 '~/atom_calib_clean/.venv/bin/python -c "import numpy,yaml,cyclonedds; print(\"calib OK\")"'

# 5) C++ 热核（可选）
ssh dobot-pc2 '~/miniforge3/envs/Atom/bin/python -m pip install ziglang && cd ~/atom_ctrl && ~/miniforge3/envs/Atom/bin/python cpp/build.py'
```

若 PC2 上没有 `~/atom_calib_clean/.venv`，需要先按 `runtime/atom_calib_clean/run_calib.sh` 或原厂 calib 包重建；本仓库不带 venv（体积大）。

## 4. 部署后核对

```bash
ssh dobot-pc2 'cat ~/atom_ctrl/deploy_ok.txt'
ssh dobot-pc2 'cd ~/atom_ctrl && md5sum plan_task.py task_run.py ctrl_hold.py plan_dual.py task_run_dual.py hand_ctl.py 2>/dev/null'
```

对照 README §8 的 md5。任一不一致就不要上机。

## 5. 回滚

| 场景 | 做法 |
|---|---|
| 代码回滚 | 从 git/旧快照恢复 `runtime/`，重跑 `deploy_to_pc2.sh` |
| 保持器回滚 | `scripts/restore_arm_gains.sh` 恢复厂商增益；`ctrl_hold.py` 用旧版本覆盖；按 `LB+A → 起新 → LT+RT` 重启 |
| fast 回滚 | 用 `plan_task.py` 或 `--algo legacy` |
| 增益回滚 | `restore_arm_gains.sh`（恢复 `.bak` 或 vendor 文件），重启保持器 |
| 标定回滚 | 恢复 `calibration.yaml` 备份；重新取帧规划 |

## 6. 从 PC2 拉回（现场收尾/换机）

现场电池低、要关机时，先拉代码/日志/模型：

```bash
# 开发机
ssh dobot-pc2 'cd ~ && tar czf /tmp/atom_pull.tgz \
  --exclude=atom_ctrl/plans --exclude=atom_ctrl/logs --exclude=__pycache__ \
  atom_ctrl atom_sorting atom_calib_clean vision_test atom-w-p2 atom-w-p2*.urdf'
scp dobot-pc2:/tmp/atom_pull.tgz .
# 计划/日志（证据）
ssh dobot-pc2 'cd ~/atom_ctrl && tar czf /tmp/atom_logs.tgz logs && find plans -type f \( -name "*.json" -o -name "*.log" \) | tar czf /tmp/atom_plans.tgz -T -'
scp dobot-pc2:/tmp/atom_logs.tgz dobot-pc2:/tmp/atom_plans.tgz .
```

本仓库的 `_pc2_pull2/`（工作区）就是 2026-12-04 23:35 的完整拉取：主包 98 MB、home 脚本、计划 JSON/log、日志、模型、网格。

## 7. 现场交接清单

- [ ] `deploy_ok.txt` 存在且 md5 与 README 一致；
- [ ] `~/vision_test/models/best_atomw_v3.pt` md5 正确；
- [ ] 增益文件是拆分版（肩肘 800/20、腕 200/1）或明确要回厂商版；
- [ ] `~/atom_ctrl/cpp/build/fast_kernels.so` 是否存在（决定 fast 是否走 C++）；
- [ ] 无残留进程：`pgrep -af 'ctrl_hold|task_run|plan_task|plan_dual'`；
- [ ] 无残留 `/tmp/atom_ctrl_hold.*`、`/tmp/atom_task_*`；
- [ ] 机器人 FSM=1、lift 0/3 LOCKED、零报码；
- [ ] 下次开机先托平头部，再按 SOP 上电。

## 8. 安全注意

- 部署脚本会覆盖 PC2 上的同名文件；如果现场有未提交的临时改动，先 `scp` 回来或 `git diff`。
- 不要覆盖 `atom_sorting/config/calibration.yaml` 而不备份：手眼外参是这台机器特有的。
- 不要用 `rsync --delete` 清空 PC2 的 `plans/logs`（证据要保留）。
- 部署本身不会让机器人动；但**部署后第一次起保持器/切 FSM 仍要按 SOP 由人操作**。
