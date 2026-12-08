# 姿态展示（拍照模式）总览

> 日期：2026-12-05 · 机器人：Dobot Atom-W（1120 RC 固件）
> 运行时程序：[`runtime/atom_ctrl/pose_show.py`](../runtime/atom_ctrl/pose_show.py)（规划+执行）、[`runtime/atom_ctrl/render_pose_show.py`](../runtime/atom_ctrl/render_pose_show.py)（开发机离线出图，PC2 不需要）
> 状态：**全部仅离线验证**（逐段干跑 + `ctrl_hold.validate_move` 对拍 + 假保持器仿真全过）；**均未上真机**。

同一套运行时程序支持 10 个姿态：`tray | torch | dual | wave | star | present | cradle | hero | plate_high | plate_face`。

| 目录 | 姿态 | 特点 | 离线验证 |
|---|---|---|---|
| [P1-P4_稳妥版](P1-P4_稳妥版/) | 托盘献宝 / 高擎火炬 / 双臂呈献 / 招手迎宾 | 单臂为主、最容易放取 | 4 姿态 dry + sim 全过 |
| [D1-D4_动态版](D1-D4_动态版/) | 托星 / 呈献 / 双掌承月 / 英雄 | 双臂+头+双手 28 通道；对角线/三角形/V 形构图 | 4 姿态 dry + sim 全过 |
| [H1-H2_合掌大盘](H1-H2_合掌大盘/) | 双掌大盘·高位 / 胸前珍视·低位近合 | 双掌合托 Ø30/22 cm 大盘；腰设计角 −15° | 每姿态 20/20 段 validate_move OK、sim 20/20 ARM-DONE |

![H1/H2 合掌大盘总览](H1-H2_合掌大盘/figs/overview.png)

## 真机使用（风险自担）

1. 起保持器（FSM=2 锁定当前位姿），流程与主 README「快速开始」§2–3 相同。
2. `pose_show.py --list` → `--pose <name>` 干跑 → 确认后 `--go`（一次只跑一个姿态；`--pose all` 只用于干跑/仿真）。
3. **H1/H2 需要先用 F710 手柄把腰摆到 −15°**：程序不会自己转腰，预检核对腰部参考，偏差 >3° 直接 BLOCK。
4. 展示位保持：Enter / `touch /tmp/atom_pose_reset` / `--hold-s N`。
5. 已知风险见各目录 README 的「未验证 / 风险」节：左臂起始实测可能超官方限位 3.4°（回位目标被夹到限位内）；H1/H2 最终自碰 32.9 mm 刚过 30 mm 警戒线；大盘道具必须很轻（<150 g）。

## 目录结构（每套相同）

```
<套名>/
├── README.md    # 姿态定义、动作设计、离线验证表、未验证/风险、运行方法
├── code/        # pose_show.py + render_pose_show.py（与 runtime/atom_ctrl 同一份的副本）
├── figs/        # 150 dpi 六视图 + 低角度总览
├── plans/       # 计划 JSON（真机可直接 --plan 执行的格式来源）
└── logs/        # dry / sim 日志（离线验证证据）
```
