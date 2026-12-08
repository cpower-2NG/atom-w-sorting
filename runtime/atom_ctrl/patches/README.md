# 执行器补丁：P2 gate_holding 单指误报

> **状态更新（18:09）**：现网 `task_run.py` 已自行上等效修复（md5 `c459a49fc74720caa60fade660f6716e`，
> `need=min(2,len(contact_idx))`）。本 patch 仅作为 **7aacba 历史版本**的补丁留档，
> **不要再往当前文件上套**；`test_gate_holding_p2.py` 已改为直接验证当前实现。
> 本目录没有修改现网 task_run.py，也没有部署到 PC2。

## 1. 问题

`gate_holding` 原逻辑：对 `contact_idx` 里**每一根**手指，实测必须 ≥ `finger_q+8°`；
任一指低于阈值就判“瓶已滑出”。

2026-12-04 17:00 真机证据：
- 闭手时四指被挡在 `107.8 / 111.2 / 102.5 / 109.9°`，拇指 53.0；
- 短抬跟踪 0.77°；
- 随后第 0 指回到 `74.7°`，其余三指仍 `108.6 / 100.9 / 109.3°`，**瓶子实际还在手里**；
- 旧逻辑因第 0 指单指回闭直接中止（P2）。

这与 `gate_grasp` 的 `min_finger_contact=2` 不一致；`setup_resume` 也已经用“≥2 指被挡”判续跑。

## 2. 补丁

`task_run_p2_gate_holding.patch`：

- 统计 `contact_idx` 中仍被挡的手指 `blocked`；
- `len(blocked) < 2` 才失败；
- 日志打印“被挡 N/M 指 + 四指实测”。

> 7aacba 历史版本如需复现，才按下面应用；当前 18:09 版本不要套：

```bash
cd work/grasp_integration
md5sum task_run.py        # 7aacba 才可套；当前应为 c459a49f
patch -p1 < ../opt_perf/patches/task_run_p2_gate_holding.patch
```

回退：

```bash
patch -R -p1 < ../opt_perf/patches/task_run_p2_gate_holding.patch
```

> 若 `task_run.py` 后续又变，patch 可能对不上；以 `patches/README.md` 的逻辑重新生成，
> 不要硬套旧 hunk。

## 3. 验收

`test_gate_holding_p2.py` 直接导入当前 `task_run.py` 验证语义，**不碰现网文件**（6/6 通过）：

```
PASS 4 指接触、1 指回闭 → 仍通过（P2 核心）
PASS 4 指接触、3 指回闭 → 失败
PASS 2 指接触、1 指回闭 → 失败
PASS 2 指接触都仍被挡 → 通过
PASS 无接触记录 → 失败
PASS 读不到手状态 → 失败
```

## 3b. P1 gate 的更正（原补丁已撤回）

之前我误把 `GRASP-POSE-ACTUAL` 当成“真实瓶轴相对腕轴”：
- 它实际是**相对偏置后的目标**（`plan.target.axis_xy` 已加 offset）；
- offset 40,20 时，`X_w≈205 / Y_w≈17` 对应真实 ≈165 / −3，**手已经到深推位**；
- 被瓶顶回真实名义位时，`GRASP-POSE-ACTUAL` 会变成 ≈245 / 37，gate 的 205±15 会拒绝。

因此 `gate_grasp_pose` **本来就能接受深推**，之前的 P1 补丁前提错误，已删除。
P1 仍要看规划日志的**等效手系位置**（真实瓶轴）或 `GRASP-POSE-ACTUAL − offset`，不能只看 205。

---

## 4. 与 P3/P4/P5 的关系

| 项 | 本补丁是否处理 | 说明 |
|---|---|---|
| P2 单指误报 | ✅ 现网 18:09 已修 | 当前 `need=min(2,len)`；本 patch 仅 7aacba 历史留档 |

| P3 j2 29056 | ❌ | 需要码表 + 刚度/速度矩阵实机试验，属硬件/增益侧 |
| P4 hips 下沉 | ✅ 规划侧告警 | fast 规划器在 `hips<515` 时打印 WARN，并写 `state.hips_low_warn` |
| P5 平面不稳 | ✅ 规划侧告警 | fast 规划器检查倾斜/内点率/detect-vs-cvol 瓶轴处 z 差，打印 WARN，写 `table.warnings` |
| P1 虎口 / P6 肘角 / P7 捏力 / P8 速度 | ❌ | 属抓取几何/手部/增益，不在本次感知规划范围 |

P4/P5 的告警不改变轨迹、不改变 `ok` 判定；是否 BLOCK 由现场决定。

P1 虎口的成功轮数据与当前差异见 `../ANALYSIS_success_runs_vs_current.md`。
