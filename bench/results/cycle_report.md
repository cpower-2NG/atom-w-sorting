# 端到端单瓶规划周期

- 生成时间：2026-12-04 17:54:21
- 采集：scene_125706, live_capture_121417
- 每格迭代 3 次

| 跑法 | 首次/冷启动 | 稳态中位 | 稳态最小 |
|---|---|---|---|
| legacy_sub | 9.23s | 9.23s | 7.64s |
| fast_sub | 6.70s | 6.70s | 6.49s |
| turbo_sub | 6.20s | 6.20s | 5.93s |
| fast_daemon | 5.37s | 0.34s | 0.30s |
| turbo_daemon | 5.29s | 0.28s | 0.27s |

> daemon 的“首次”包含 Python/torch/YOLO 加载；稳态是同一进程内第 2 次以后的规划。
