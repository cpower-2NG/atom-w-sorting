# tests

实际的离线测试文件在 `runtime/atom_ctrl/`（与 PC2 部署位置一致，测试脚本用相对路径找 `task_run.py`/`ctrl_hold.py`）：

| 文件 | 项数 | 内容 |
|---|---|---|
| `test_task_run_pure.py` | 91 | 执行器关卡、计划链、保持器校验、FK/IK、重力校正、offline 防线 |
| `test_left_arm_pure.py` | 10 | 左臂镜像公式、FK/IK 镜像恒等、限位 |
| `test_new_features.py` | 53 | 偏置、抓握闸门、transit 降级、手型前提 |
| `sort_loop.py --selftest` | 7 | 多瓶循环状态机 |

运行（仓库根目录，开发机）：

```bash
bash scripts/selfcheck.sh
```

运行（PC2）：

```bash
bash ~/atom_ctrl/selfcheck.sh
```

手动指定路径：

```bash
export HOLDER_DIR=$PWD/runtime/atom_ctrl
export ATOM_ROOT=$PWD/runtime/atom_sorting
python -I -X utf8 runtime/atom_ctrl/test_task_run_pure.py
```

这些测试**不碰 DDS、相机、机器人**；它们只验证纯函数/计划/运动学。
