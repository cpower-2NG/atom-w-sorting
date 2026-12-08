# 实机确认：悬停点老位置 + pre_approach 横移 2cm / 4cm

日期：2026-12-04 22:56  
来源：PC2 `oldshift_r_224751.out`、`oldshift40_r_225304.out`

## 结果

两轮都 **TASK-DONE**。

| 项 | 2 cm | 4 cm |
|---|---|---|
| 日志 | `oldshift_r_224751.out` | `oldshift40_r_225304.out` |
| plan | `oldshift_r_224648` | `oldshift40_r_225215` |
| `hover_shift_y` | +20 mm | +40 mm |
| `pre_approach` y | −120.92 | −206.72 |
| `pre_hover` y | −140.92 | −246.72 |
| `GRASP-POSE-ACTUAL` | 205.8 / 21.8 | 204.8 / 17.1 |
| 真实手系（减 offset 30,15） | 175.8 / 6.8 | 174.8 / 2.1 |
| 抓取接触 | 四指+拇指全部 | 四指+拇指全部 |
| `lift_short` | 4/4 指仍夹住 | 4/4 指仍夹住 |
| 总时长 | 119.7 s | 115.6 s |
| 结果 | **TASK-DONE** | **TASK-DONE** |

2 cm 轮松手时通道 [0] 报滞后，但最终手型全开，执行器按 `RELEASE-STUCK-IGNORED` 继续，回位完成。

## 实际改法

不是把 `side-offset` 改大，也不是 `pre_hover=145` 绕行；而是：

```text
旧悬停点（hover_offset=100）保持不动
pre_approach 沿基座 +y 平移 20 或 40 mm
transit 到旧悬停点 → 斜着下到平移后的 pre_approach → 原 100 mm 侧入抓取
```

参数：

```bash
--grasp-offset 30,15
--approach-yaw-deg 10
--side-offset 100
--hover-offset 100
--hover-shift-y 20   # 或 40
```

PC2 的 `plan_task_cross_shift.py` 已有 `--hover-shift-y`。

## 结论

- 2 cm 和 4 cm 都能稳定抓取、抬起、投放、回位；
- 4 cm 的 `Y_w` 更小（真实 2.1 vs 6.8），掌面更贴，且本轮稍快；
- 之前建议的 `grasp-offset 10,0` / `hover-offset 145` 不是这两轮实际成功配方，不要覆盖；
- 下一轮优先用 **4 cm**，失败再回 2 cm；不要同时改 yaw/offset/hover。
