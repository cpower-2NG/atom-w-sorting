# research（分析/仿真，不是生产代码）

这里是从 `work/` 收进来的分析脚本，用于复盘/未来调参。**不部署、不保证可直接运行**（部分脚本引用原工作区的采集路径/模型路径）。生产路径以 `runtime/` 为准。

## grasp_sim

手/瓶几何与抓取仿真：

- `thumb_probe.py`：392 个手-瓶相对位姿，判断手指/拇指接触、推瓶距离；曾给出“X_w=175 拇指顶瓶”的结论。
- `pose_sim.py` / `o6grasp.py` / `explore_hand.py`：手型/包络。
- `run_grid.py` / `strategy_scan.py`：抓取参数网格。
- `bottle_shape.py` / `run_shapes.py`：瓶形/深度。

> **注意矛盾**：仿真（旧 pinch 手型）认为 X_w=175 夹不住，但 2026-12-04 真机 `--grasp-offset 30,15`（等效 X_w≈175）多次成功，四指被挡 90–105°、3/4 指+拇指。说明仿真的手模型/接触模型与实机有差异；**以真机实测为准**，仿真只用于趋势/风险排序。

## cross_check

跨放/跨抓离线可行性：

- `env_sweep.py`：H（hips）× D（桌距）× 四份计划的网格；结论 H550/D220 最佳、D280 fail。
- `cross_clearance.py`：瓶壁余量。
- `vr_cross_scc.py`：VR 交叉段自碰撞复核。
- `plan_task_cross.py` / `plan_task_relax_*.py`：诊断副本，**不是生产**；生产跨放用 `runtime/atom_ctrl/plan_task_cross_shift.py`。

## 顶层

- `make_fast_plan_v2.py`：从 `plan_task.py` 生成 `fast/plan_task_impl.py` 的重基脚本；上游改动后用它重新生成，再跑等价性。
- `proto_fk*.py` / `proto_ik.py`：早期原型，仅参考。

## 跑之前

这些脚本大多需要：

```bash
export ATOM_ROOT=<repo>/runtime/atom_sorting
export ATOM_SDK_CFG=<repo>/config
# YOLO 权重：~/vision_test/models/best_atomw_v3.pt（PC2 已就位）
```

且部分路径写死为原工作区 `work/...`；需要按本仓库重设。不要把研究脚本的输出当作上机计划。
