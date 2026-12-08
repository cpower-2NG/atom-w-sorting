# 文档索引

| 文档 | 内容 | 适合谁 |
|---|---|---|
| [00_overview.md](00_overview.md) | 硬件/坐标系/进程/数据流 | 第一次接触这套系统 |
| [01_quickstart.md](01_quickstart.md) | 开机到执行的逐步清单 | 现场操作者 |
| [02_safety.md](02_safety.md) | FSM/抱闸/头部/关机/急停 | 所有人，上机前必读 |
| [03_perception_yolo.md](03_perception_yolo.md) | D455/YOLO/3D/告警 | 感知/调试 |
| [04_planning.md](04_planning.md) | 单臂/双臂/跨放/相位/JSON | 规划/集成 |
| [05_waypoints.md](05_waypoints.md) | 所有导航点/偏置/调参顺序 | 现场调参 |
| [06_holder_speed_stiffness.md](06_holder_speed_stiffness.md) | 100 Hz/8-16/拆分刚度/热接管 | 控制/执行 |
| [07_fast_cpp.md](07_fast_cpp.md) | fast/turbo/legacy/C++/daemon | 性能/部署 |
| [08_config_calibration.md](08_config_calibration.md) | 标定/TCP/限位/增益/高度 | 标定/配置 |
| [09_deployment.md](09_deployment.md) | 路径映射/部署/回滚/拉取 | 部署/交接 |
| [10_test_matrix.md](10_test_matrix.md) | 实测/未实测/不可行全表 | 决策/验收 |
| [11_troubleshooting.md](11_troubleshooting.md) | 故障字典 | 现场排障 |
| [12_changelog.md](12_changelog.md) | 版本演进/md5 | 追溯 |
| [13_limitations.md](13_limitations.md) | 能力边界/残余风险 | 验收/汇报 |
| [14_onrobot_quickcheck.md](14_onrobot_quickcheck.md) | **接真机后的快速验证清单（12-05 修订）** | 现场操作者，第一份看这个 |
| [操作手册_官方手册要点.md](操作手册_官方手册要点.md) | 官方手册精华（带页码）：安全/开关机/手柄/状态机/指示灯/错误码表 | 第一次上机的人 |
| [部署与环境搭建_全新PC2.md](部署与环境搭建_全新PC2.md) | 全新/重置过的 PC2 从零装起 | 首次部署 |
| [故障排查手册.md](故障排查手册.md) | 按现象/按日志关键字的完整故障字典（团队踩坑全集） | 现场排障 |
| [代码结构与参数说明.md](代码结构与参数说明.md) | 三个程序怎么配合、每个文件干什么、关键常量与单位 | 新接手开发 |
| [真机运行记录.md](真机运行记录.md) | 12-03～12-04 每一轮真机运行（成功与失败的原因） | 复盘/验收 |
| [../poses/README.md](../poses/README.md) | 拍照姿态三套总览（离线验证，未上真机） | 展示/宣传 |
| [reference/](reference/) | 原始长文档（SOP/runbook/跨放/fast 交接） | 查细节 |

> `reference/` 里的文档写于不同时间，个别参数（如 6/12、旧 md5、40,20 偏置）已被后续实测覆盖。
> **以本目录 00–14 与 [10_test_matrix.md](10_test_matrix.md) 为准**；reference 用于追溯“当时为什么这么做”。
