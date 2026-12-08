# bench

fast / legacy / turbo 的等价性与周期基准。**只做离线规划，不碰机器人。**

## 前置

```bash
export ATOM_ROOT=$PWD/runtime/atom_sorting
export ATOM_SDK_CFG=$PWD/config
# YOLO 权重：pipeline 默认读 ~/vision_test/models/best_atomw_v3.pt
#   PC2 上已存在；Windows 本地需放到 %USERPROFILE%\vision_test\models\
```

## 等价性

```bash
python bench/validate_equiv.py \
  --captures samples/scene_125706 \
  --out bench/results/equiv_report_local.md
```

判定：`fast` 与 `legacy` 的超差字段必须 0；`turbo` 允许不同解但 `ok` 状态必须一致。

## 周期

```bash
python bench/bench_cycle.py --captures samples/scene_125706 --iters 3
```

## 已有报告（2026-12-04，历史）

- `results/equiv_report.md`
- `results/equiv_report_left.md`
- `results/equiv_report_offset3020.md`
- `results/cycle_report.md`

这些是当时在 `work/scene_125706`、`work/live_capture_121417` 上跑的记录；路径已变，结论仍有效。
