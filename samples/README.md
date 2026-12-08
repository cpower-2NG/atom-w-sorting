# samples

离线采集，用于不接相机/机器人时复现“检测→3D→规划”。

`scene_125706/`：

| 文件 | 说明 |
|---|---|
| `rgb.png` | 848×480 头部 D455 彩色 |
| `depth_m.npy` | `float32`，形状 `(480, 848)`，单位米 |
| `pose.json` | 采集时的 FSM/腰/双臂/头/hips 位姿 |

采集时：`hips_height_mm=517.53`，`head_deg=[1.08, 21.05]`，FSM=2。

用法（PC2，权重在 `~/vision_test/models/`）：

```bash
~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py \
  --offline --capture-dir ~/atom_ctrl/samples/scene_125706 \
  --out /tmp/plan_sample --arm right --target-cls orange_bottle \
  --speed 8 --transit-speed 16
```

注意：

- `--offline` 产出的计划 `offline=true`，**执行器会拒绝上机**，只能用于验证。
- 这台采集是 12:58 的场景（橙瓶/绿瓶位置），不是当前现场；真机必须重新取帧。
- 离线计划可用于 `bench/validate_equiv.py` 的 fast/legacy 对比。
