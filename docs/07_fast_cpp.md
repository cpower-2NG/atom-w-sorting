# 07 · fast / C++ 热核 / 常驻规划

## 1. 目录与入口

| 文件 | 作用 |
|---|---|
| `runtime/atom_ctrl/plan_task_fast.py` | 入口；参数与 `plan_task.py` 完全一致，多 `--algo fast|turbo|cpp|legacy` |
| `runtime/atom_ctrl/fast/kinematics_fast.py` | 标量 FK/Jacobian/DLS-IK，可选 C++ 热核 |
| `runtime/atom_ctrl/fast/collision_fast.py` | 批量 FK、包络点云、桌/障/自碰检查 |
| `runtime/atom_ctrl/fast/pipeline_fast.py` | 感知前后处理：RANSAC 向量化、YOLO 实例缓存、PoseReader 复用 |
| `runtime/atom_ctrl/fast/plan_task_impl.py` | 由 `plan_task.py` 生成的快路径实现（与 `plan_task.py` 同源） |
| `runtime/atom_ctrl/fast/cpp_ik.py` | ctypes 调 `fast_kernels` C ABI；库缺失自动回退 Python |
| `runtime/atom_ctrl/cpp/` | `fast_kernels.cpp`、`build.py`、Windows DLL、编译说明 |
| `plan_daemon.py` / `plan_client.py` | 常驻规划进程/客户端（省 torch/YOLO 加载） |
| `sort_loop_fast.py` | 多瓶循环 + 常驻规划 |
| `start_task.py` | 规划→预检→全程执行（无中途检查点） |

## 2. 三档模式

| 模式 | 行为 | 计划与旧版 | 用途 |
|---|---|---|---|
| `--algo fast`（默认） | C++ IK + 保序候选 + 快速路径检查 | **逐位一致**（JSON 相同） | 推荐上机 |
| `--algo turbo` | C++ IK + 惰性候选 | 可能落到不同等效解 | 最快；必须重新做净空复核 |
| `--algo cpp` | `fast` 的别名 | 逐位一致 | 显式要求 C++ |
| `--algo legacy` | 16:56 现网快照 | 基线 | 回退/对照 |

C++ 缺失/异常 → 自动回退纯 Python；`FAST_IK_CPP=0` 强制 Python；`ATOM_FAST_KERNELS=/path/to/lib` 覆盖库路径。

## 3. 实测性能（离线同采集）

| 口径 | 旧版 | fast 常驻 | 备注 |
|---|---|---|---|
| 单次 IK | 20.8 ms（Python fast） | **0.19 ms（C++）** | 约 111× |
| 单瓶稳态感知+规划 | 9.23 s（子进程） | **0.34 s** | fast 保序 |
| 冷启动（含 torch/YOLO） | 9.23 s | 5.38 s | 子进程 |
| 单瓶总周期（规划+臂运动） | ~121 s | ~82–84 s | 按 81 s 臂运动估算 |

计划等价性（2026-12-05 基线）：`plan_task.py` 与 `plan_task_fast.py --algo fast` 在右臂、左臂、
准备位起步（`--park ready` 第二轮）三组离线场景上段名与 q1 逐位一致（最大差 0）。
冻结的 `--algo legacy`（12-04 16:56 快照）不含 12-05 的分臂偏置/准备位/pre_hover 修复，只用于回归对照，
**不再作为 fast 的等价基线**。

> 本仓库已在 PC2 部署 `plan_task_fast.py + fast/`，但 **PC2 上没有 `cpp/build/fast_kernels.so`**，所以当前 fast 走 Python 回退（仍然比旧版快，RANSAC/路径检查向量化生效）。

## 4. 在 PC2 编译 C++ 热核（可选，提升 IK）

```bash
# PC2，Atom 环境
~/miniforge3/envs/Atom/bin/python -m pip install ziglang
cd ~/atom_ctrl
~/miniforge3/envs/Atom/bin/python cpp/build.py
# 产物：~/atom_ctrl/cpp/build/fast_kernels.so

# 验证
cd ~/atom_ctrl
ATOM_ROOT=~/atom_sorting ~/miniforge3/envs/Atom/bin/python - <<'PY'
from fast.cpp_ik import cpp_available, benchmark
print("cpp_available:", cpp_available())
print(benchmark())
PY
```

也可以用系统 g++：

```bash
g++ -O3 -shared -fPIC ~/atom_ctrl/cpp/fast_kernels.cpp -o ~/atom_ctrl/cpp/build/fast_kernels.so
```

编译后先跑 `bench/validate_equiv.py` 的 cpp 档，确认 `ok` 状态一致、每段净空不恶化；再上机。Windows DLL 不能拷到 PC2 用（平台不同）。

## 5. 常驻规划（未上机验证）

```bash
# 单次请求
python ~/atom_ctrl/plan_client.py --offline --capture-dir <cap> --out /tmp/plan_daemon

# 多瓶循环（执行器仍是 task_run.py，未改）
ATOM_PLAN_DAEMON=1 ~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/sort_loop_fast.py \
  --max-bottles 5 --target-cls orange_bottle \
  --plan-python ~/miniforge3/envs/Atom/bin/python \
  --exec-python ~/atom_calib_clean/.venv/bin/python \
  --plan-args "--speed 8 --transit-speed 16 --grasp-offset 30,15" \
  --exec-args "--go"
```

- daemon 崩溃会回退子进程；`ATOM_PLAN_DAEMON=0` 恢复原行为。
- 常驻进程的 DDS/相机链路只在离线等价性上验证过；首次真机先用 `--algo fast` 子进程跑通，再切 daemon。
- `plan_daemon` 的 YOLO 实例缓存只对同进程多次规划有效。

## 6. 一键启动（未上机验证，默认勿用）

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/start_task.py \
  --target-cls orange_bottle --arm right \
  --grasp-offset 30,15 --speed 8 --transit-speed 16
```

- 只做“规划 → task_run 预检 → task_run --go”，不加 `--stop-after`；
- 不启动/停止保持器、不切 FSM；要求现场已是 HOLD + FSM=2；
- 预检发现 `hips_low_warn` 默认拒绝（`--allow-low-hips` 才继续）；
- 首次真抓不要用；先按 [01_quickstart.md](01_quickstart.md) 分段跑。

## 7. 回退

| 场景 | 做法 |
|---|---|
| fast 出问题 | 用 `plan_task.py`（原版）或 `--algo legacy` |
| 不想用 C++ | `FAST_IK_CPP=0` / 删除 `cpp/build` |
| 不想用 daemon | `ATOM_PLAN_DAEMON=0`；用 `sort_loop.py` |
| 想回到 16:56 基线 | `runtime/atom_ctrl/legacy/atom_sorting/scripts/plan_task.py`（`--algo legacy` 使用） |

## 8. 已知边界

- `fast` 的“逐位一致”依赖 IK 候选**保序**（`PLAN_LAZY=0`）与同一套 `ik_arm` 公式；上游 `plan_task.py` 改动后要重跑等价性测试。
- `turbo` 会换等效解，默认不上机。
- `fast/plan_task_impl.py` 是分叉副本，不是 import；改 `plan_task.py` 后需重新生成/合并。
- C++ 库是平台相关产物；换 PC2/重装系统要重编。
- YOLO 推理仍在 Python/ultralytics，C++ 只做数值热核。
