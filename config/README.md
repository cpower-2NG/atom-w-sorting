# config

这个目录放“部署到 PC2 SDK 配置目录”的文件，不是运行时自动读取的仓库配置。

| 文件 | 用途 | 安装位置 |
|---|---|---|
| `atomW_controlParams.json` | 拆分刚度：肩/肘 800/20、腕 200/1、腰/头厂商值 | `~/sdk_1120_rc/1120_rc/sdk/config/` |
| `atomW_controlParams.vendor.json` | 厂商默认（两臂 200） | 回滚用 |
| `jointLimit.json` | 厂商标称限位（左臂不对称，**不要改**） | 同上（只读参考，不覆盖） |
| `speed_profiles.yaml` | 速度档/保持器上限的说明性配置 | 不部署；改速度要改 `ctrl_hold.py` 常量 |

## 增益文件的两个坑

1. **数组按顺序读，不按 `index` 字段**：保持器读下标 12..28。文件里 `index=22` 重复是厂商遗留；只要顺序对就没事。不要用脚本按 `index` 建字典。
2. **改完必须重启保持器**：FSM=2 下不能直接重启；先 `LB+A` 回阻尼，再起新保持器，再 `LT+RT`。

安装/恢复：

```bash
bash scripts/apply_arm_gains.sh
bash scripts/restore_arm_gains.sh
```

## 速度档

`ctrl_hold.py` 是硬编码常量：

- `MOVE_PEAK_DEG_S = 8.0`
- `MOVE_PEAK_TRANSIT_DEG_S = 16.0`
- `MOVE_PEAK_ABS_DEG_S = 20.0`
- `MOVE_SETTLE_DEG = 8.0`

`speed_profiles.yaml` 只是对照表，不会被代码读取；改速度要改常量并重启保持器。
