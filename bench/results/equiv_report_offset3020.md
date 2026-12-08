# 计划等价性与安全检查

- 生成时间：2026-12-04 17:51:23
- 判定容差：1e-09
- 追加参数：`--grasp-offset 30,20`

## scene_125706
- **legacy**：ok=True，16 段，wall=9.92s
  - 最小桌内净空 5.4 mm，最小自碰 36.5 mm；失败段 0
- **fast**：ok=True，16 段，wall=6.13s；与 legacy 最大差 1.14e-13，超差字段 0
  - 最小桌内净空 5.4 mm，最小自碰 36.5 mm；失败段 0
- **turbo**：ok=True，16 段，wall=6.14s；与 legacy 最大差 10.3，超差字段 185
  - 最小桌内净空 5.2 mm，最小自碰 37.4 mm；失败段 0

## live_capture_121417
- **legacy**：ok=True，16 段，wall=7.98s
  - 最小桌内净空 6.6 mm，最小自碰 33.2 mm；失败段 0
- **fast**：ok=True，16 段，wall=6.36s；与 legacy 最大差 1.14e-13，超差字段 0
  - 最小桌内净空 6.6 mm，最小自碰 33.2 mm；失败段 0
- **turbo**：ok=True，16 段，wall=6.25s；与 legacy 最大差 14.8，超差字段 186
  - 最小桌内净空 6.6 mm，最小自碰 43.3 mm；失败段 0

## 结论
- fast 与 legacy 逐位一致：✅
- turbo 仅允许在 ok 状态一致且净空不恶化时使用（需人工复核本节）。
