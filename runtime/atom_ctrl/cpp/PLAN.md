# C++ 热核评估与落地计划（设计稿；实现与实测见 cpp/README.md）

> **更新（2026-12-04 17:00）**：本机已通过 Clash 安装 ziglang 并完成 C ABI 编译，
> 实测单次 IK 0.188 ms（111×）、fast 常驻稳态 0.34 s/瓶；实现与验收见 `cpp/README.md`。
> 本文保留为最初的设计说明。

---

## 1. 为什么只做热核，不做全量重写

Python 侧现在的耗时分布（fast 模式，单次规划）：

| 部分 | 耗时 |
|---|---|
| IK（137 次 `ik_arm`，含全部候选） | ~0.90 s |
| 感知（YOLO + 平面/瓶轴 RANSAC） | ~0.10 s |
| 路径检查 / 自碰撞（29 次） | ~0.07 s |
| 其余编排、DDS/取帧、JSON | ~0.1~1.5 s（取决于真机取帧） |

全量 C++ 重写会把安全编排、日志、护栏一起搬过去，风险远大于收益。
建议只替换 **IK 迭代** 与 **RANSAC 内点统计** 两个纯数值内核，Python 仍负责
安全检查、航点编排、计划 JSON 与所有打印。

---

## 2. 热核 A：`ik_arm`

输入：`target_pose6d`、`q_seed_deg`、`waist_deg`、`use_tcp`、`position_only`、`max_iters`
输出：`success`、`q_deg[7]`、`pos_err_mm`、`rot_err_deg`、`iterations`

实现要点：
- 7 轴链常量（xyz、axis）编译期/初始化期固化；
- 标量 3x3 FK + 6x7 Jacobian（与 `kinematics_fast._chain_fk_jac` 同公式）；
- DLS：3x3/6x6 用 LDLT 或手写高斯消元（不要用通用 SVD）；
- 零空间投影保留原公式 `dq = Jp*e + (I - Jp*J)*k*(q_ref-q)`；
- 多初值顺序、阻尼、单步限幅、关节限位与 Python 版逐行一致；
- 返回前把 `q` 转成 `double[7]`，Python 侧只做一次 `np.asarray`。

预期：单次 IK 从 ~6.5 ms 降到 ~0.3~0.8 ms；137 次 → 0.05~0.11 s。

## 3. 热核 B：RANSAC 内点统计

### 平面（`fit_table_plane_ransac`）
- 输入点云 `float64[N,3]`、候选法向 `float64[M,3]`、d[M]、阈值；
- 对每个候选统计 `|P·n + d| < thresh`；
- 输出每个候选的内点数（int32[M]）。

### 瓶轴圆（`fit_bottle_axis`）
- 输入 `float64[N,2]`、候选圆心/半径 `float64[M,2]/[M]`、tol；
- 统计 `abs(||P-c|| - r) < tol`；
- 输出 int32[M]。

预期：感知 RANSAC 从 ~80 ms 降到 ~5~10 ms（YOLO 推理仍是主要项）。

## 4. 构建与集成

### 4.1 PC2 构建（Atom 环境 py3.8）
```bash
~/miniforge3/envs/Atom/bin/python -m pip install pybind11
# 需要 g++（或 conda install -c conda-forge gxx_linux-64）
cd ~/atom_ctrl/cpp
c++ -O3 -shared -std=c++17 -fPIC $(python -m pybind11 --includes) \
    fast_kernels.cpp -o fast_kernels$(python-config --extension-suffix)
```

### 4.2 Python 回退
`fast/cpp_kernels.py`（待写）：
```python
try:
    from .fast_kernels import ik_arm as _cpp_ik
except Exception:
    _cpp_ik = None
```
`kinematics_fast.FastAtomKinematics.ik_arm` 里：
```python
if _cpp_ik is not None and not os.environ.get("FAST_IK_NO_CPP"):
    r = _cpp_ik(...)
    if r is not None: return r
return self._ik_py(...)   # 现有纯 Python 实现
```

### 4.3 开关
- `FAST_IK_CPP=1` 启用 C++（默认 0，保持 Python）；
- `FAST_IK_NO_CPP=1` 强制回退；
- 编译失败/导入失败自动回退，不影响规划。

## 5. 验收标准

1. 同一批采集上，`FAST_IK_CPP=0/1` 的 `task_plan.json` 逐字段差 `<1e-9`；
2. 137 次 IK 的总耗时下降 ≥5×；
3. `bench/bench_cycle.py` 稳态中位下降 ≥0.3 s；
4. 任何数值异常/导入失败必须自动回退 Python，且日志可见。

## 6. 不建议做的事

- 不要把感知、规划、执行整体重写成 C++ 单体进程；
- 不要让 C++ 侧直接读 DDS/相机；
- 不要在未于 PC2 上跑过 `validate_equiv.py` 前把 C++ 设为默认。
