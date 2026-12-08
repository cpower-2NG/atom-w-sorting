# C++ IK 热核（已本地编译/实测）

## 结论

- 本机已用 **zig 0.17.1**（pip 安装，无需系统编译器）把 `fast_kernels.cpp` 编译成 C ABI DLL；
- 单次 IK：**0.19 ms（C++） vs 20.8 ms（Python fast），约 111×**；
- 规划进程内 IK 总耗时 0.9 s → **~0.015 s**；
- **修复零空间参考 bug 后**：200 个随机难例 **0 失配**，q 差 **4.3e-12**；
- `fast` 用 C++ + 保序候选，计划与旧版**逐位一致**；
- 常驻进程稳态：`fast` **0.34 s/瓶**、`turbo` **0.30 s/瓶**（offline 采集），旧版子进程 8.68 s。

## 文件

| 文件 | 作用 |
|---|---|
| `fast_kernels.cpp` | C ABI：`atom_ik_solve`、`atom_fk`、`atom_rot_err` |
| `build.py` | 编译脚本（zig 优先，回退 g++/clang++） |
| `build/fast_kernels.dll` | 本机 Windows 产物（230 KB） |
| `fast/cpp_ik.py` | ctypes 封装 + 独立基准 |
| `PLAN.md` | 最初的 C++ 落地计划（设计说明） |

## 编译

```bash
# 本机（Windows）
python -m pip install ziglang        # 若未装；Clash 下可设 HTTP(S)_PROXY
python cpp/build.py

# PC2（Linux，Atom 环境 py3.8）
~/miniforge3/envs/Atom/bin/python -m pip install ziglang
cd ~/atom_ctrl
~/miniforge3/envs/Atom/bin/python cpp/build.py
# 产物：cpp/build/fast_kernels.so
```

也可以用系统 g++：
```bash
g++ -O3 -shared -fPIC cpp/fast_kernels.cpp -o cpp/build/fast_kernels.so
```

## 接入

`fast/kinematics_fast.py` 在 `FAST_IK_CPP=1` 时优先调 C++；库缺失/异常自动回退 Python。

```bash
# 最快（非保真）
python plan_task_fast.py --algo cpp ...

# 强制不用 C++
FAST_IK_CPP=0 python plan_task_fast.py --algo cpp ...

# 库路径覆盖
ATOM_FAST_KERNELS=/path/to/fast_kernels.so python plan_task_fast.py --algo cpp ...
```

## 实测

### 单次 IK（200 个随机可达位姿）

| 实现 | ms/次 |
|---|---|
| Python fast | 20.87 |
| C++ | **0.188** |
| 加速 | **111×** |

### 规划层面（offline 采集）

`--algo fast`（C++ 保序）vs `legacy`：

| 采集 | legacy | cpp | 判定 |
|---|---|---|---|
| `scene_125706` 右臂 | ok=True，16 段 | ok=True，16 段 | **JSON 逐位一致**（最大差 4e-14） |
| `live_capture_121417 --arm left` | ok=True，16 段 | ok=True，16 段 | **JSON 逐位一致**（最大差 6e-14） |
| `live_capture_121417` | ok=False，`short->rise` 穿障 1 | ok=False，同段穿障 1 | **JSON 逐位一致**（最大差 6e-14） |
| `scene_125706 --grasp-offset 30,20` | ok=True | ok=True | **逐位一致**（1e-13） |
| `scene_125706 --approach-yaw-deg 10` | ok=True | ok=True | **逐位一致**（3e-13） |

### 常驻进程（同一采集，4 次）

| 次 | 耗时 |
|---|---|
| 第 1 次（含 torch/YOLO 加载） | 5.18 s |
| 第 2~4 次稳态 | **0.29~0.34 s** |

## 为什么不做全量 C++

- 感知 YOLO 推理仍由 Python/ultralytics 承担，C++ 重写收益低、风险高；
- 规划的安全编排、日志、计划 JSON、护栏留在 Python，便于审查；
- C++ 只做纯数值热核，失败自动回退，符合“可退化”原则。

## 验收建议

1. PC2 上先 `python cpp/build.py` 编译，再 `FAST_IK_CPP=1 python -c "from fast.cpp_ik import benchmark; print(benchmark())"`
   （需设 `ATOM_ROOT`）；
2. 跑 `bench/validate_equiv.py` 的 `cpp` 档，确认 `ok` 状态一致、每段净空不恶化；
3. 按 `SAFETY_REVIEW.md` §4.3 上机复核。
