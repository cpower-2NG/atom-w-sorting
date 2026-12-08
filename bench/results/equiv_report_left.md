# 计划等价性与安全检查

- 生成时间：2026-12-04 17:51:43
- 判定容差：1e-09
- 追加参数：`--arm left --target-cls green_bottle`

## live_capture_121417
- **legacy**：ok=True，16 段，wall=7.56s
  - 最小桌内净空 6.6 mm，最小自碰 33.1 mm；失败段 0
- **fast**：ok=True，16 段，wall=6.12s；与 legacy 最大差 5.68e-14，超差字段 0
  - 最小桌内净空 6.6 mm，最小自碰 33.1 mm；失败段 0
- **turbo**：ok=True，16 段，wall=6.24s；与 legacy 最大差 7.12，超差字段 335
  - 最小桌内净空 6.6 mm，最小自碰 37.6 mm；失败段 0

## 结论
- fast 与 legacy 逐位一致：✅
- turbo 仅允许在 ok 状态一致且净空不恶化时使用（需人工复核本节）。
