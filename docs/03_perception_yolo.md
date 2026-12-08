# 03 · 感知 / YOLO / 3D 定位

## 1. 相机与取帧

| 项 | 实测值 |
|---|---|
| 相机 | 头部 RealSense D455，序列号 `254122304597` |
| 流配置 | `pipeline.py` 实际用 **848×480 @30**（RGB + Z16）；`robot_config.yaml` 写 1280×720 是旧值，不生效 |
| 内参 | 采集/规划用 `fx=426.8, fy=426.6, cx=426.0, cy=238.5`（848×480） |
| 深度 | `depth_m.npy` 为 float32 米；`depth_scale=0.001` |
| 取帧稳定性 | `grab_frame_with_pose` 连续采样比对腰/头，漂移 >0.5° 判不稳定 |
| 相机占用 | 只能一个进程独占；EmbodyLink/遥操作在跑时规划会失败 |

## 2. 检测链路

```
RGB ──YOLO v3──► bbox + cls + conf
Depth ──反投影──► 相机系点云 ──T_head_pitch_cam(waist,head)──► 基座系
基座系点云 ──RANSAC/高程图──► 桌面平面/桌高
目标瓶 bbox + 瓶轴圆拟合 + 点云质心修正 ──► 轴心 (bx,by)、半径 r、z 范围
```

- 模型：`~/vision_test/models/best_atomw_v3.pt`（22.5 MB，md5 `68a9ed6c...`）。
- 默认置信度：`--conf 0.30`（规划器默认 0.25；`pipeline.detect_and_locate` 默认 0.30）。
- 类别：`orange_bottle`、`green_bottle`、`red_basket`、`blue_basket`（其余忽略）。
- 分拣规则在 `runtime/atom_sorting/config/robot_config.yaml`：
  `orange_bottle → red_basket`，`green_bottle → blue_basket`。

> **模型路径是硬编码**：`pipeline.py` 的 `URDF_YOLO = ~/vision_test/models/best_atomw_v3.pt`。换权重要么替换该文件，要么改这一行；`ATOM_YOLO` 环境变量在当前版本**不会**自动生效（交接文档里提过，但代码未接）。

## 3. 桌面/瓶轴的关键处理

1. **桌高优先用深度箱体顶**：`robust_table_z` 首选 `table_box` 的 `z_top`（同帧深度 RANSAC 内点中位数 +3 mm），比平面外推稳；`plane.z_base_mm` 不可靠，不用。
2. **瓶轴修正**：拟合半径 <22 mm 或轴心离点云质心 >10 mm 时，用点云质心替代检测轴心。现场拟合半径曾偏到 16（实际 ~30），不修正会导致排除圈太小、手擦到目标瓶自己的点云。
3. **排除圈以真实瓶轴为中心**：`--grasp-offset` 只移动“手要去的地方”，不移动瓶子；排除圈/障碍图必须用 `bx_det/by_det`，否则偏置一大就把目标瓶当障碍。
4. **桌高告警 P5**：平面倾斜 >5°、cvol 内点率 <0.35、检测与 cvol 在瓶轴处 z 差 >15 mm → `table.warnings`（只告警，不阻断）。
5. **高度告警 P4**：`hips < 515 mm` → `state.hips_low_warn`（只告警；但现场应先把高度调回 510–560）。

## 4. 模型训练/替换

- 权重来自 2026-12-02～04 的 v2/v3 训练；v3 为当前使用版。
- 旧权重 `best_atomw.pt`、`best_atomw_v2.pt` 保存在 PC2 `~/vision_test/models/`（已拉取到 `_pc2_pull2/extracted/vision_test/models/`），仓库只带 v3。
- 换权重后必须：
  1. 用同一批采集跑 `pipeline.detect_and_locate`，确认类别名/框稳定；
  2. 重跑 `bench/validate_equiv.py`（fast vs legacy）确认计划仍逐位一致；
  3. 现场重新取帧规划，不能直接跑旧计划。

## 5. 快速自检

```bash
# 只测检测/3D（需要相机空闲）
$PYA ~/vision_test/snap_and_detect.py            # 按脚本内参数执行
# 或离线：用 samples/scene_125706 跑规划，日志会打印检测框/轴心/半径/桌高
$PYA ~/atom_ctrl/plan_task.py --offline \
  --capture-dir ~/atom_ctrl/samples/scene_125706 \
  --out /tmp/plan_check --arm right --target-cls orange_bottle
```

看日志：

- `目标 ... 轴心 [x, y] 拟合半径 25~35`：半径离谱 = 遮挡/截断，换目标或重拍。
- `桌面 ... table_box(深度箱顶)`：来源正确。
- `[WARN] 倾斜 ...`：桌面/外参异常，先处理现场再规划。

## 6. 已知边界

- 头姿变化会改变检测：同一瓶头从 −14.8° 转到 +1.0°，轴心差 23 mm。**取帧统一用接近正前方的头位**（当前观察位约 +21° pitch；以现场标定为准）。
- 瓶在画面底边被截断时拟合高度偏矮（曾 109 vs 实际 165 mm），会导致下探净空误判；把瓶子往桌里挪或重拍。
- 深度图来自单帧，透明/反光瓶身可能缺深度；拟合半径波动时以点云质心修正为准。
- 相机外参旋转误差 2.79°，是桌面“倾斜 2–3°”的主要来源；不要按平面外推当真实桌面。
