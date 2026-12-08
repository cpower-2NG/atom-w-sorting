# Atom-W 拍照姿态 · 合掌大盘（H1–H2）

> 日期：2026-12-05  
> 机器人：Dobot Atom-W（1120 RC 固件）  
> 代码：`runtime/atom_ctrl/pose_show.py`、`runtime/atom_ctrl/render_pose_show.py`  
> 状态：**仅离线验证**（运动学 / 官方限位 / `ctrl_hold.validate_move` / 假保持器仿真通过）；**未上真机**。

这版只保留你说的方向：**双手高位合到一起，托一件大而轻的纪念物**。D1/D2 那些“单手斜举/横腰”已经撤出主推；H1/H2 是把 D3/D4 的“双手高位”往“合掌 + 大盘”推。

---

## 1. 两个姿态

| | 姿态 | 高度 | 纪念物 | 双手间距 | 设计腰 | 头 |
|---|---|---|---|---|---|---|
| **H1** | 双掌大盘·高位 | 掌 z=500，盘在肩上方/下颌前 | 大盘 Ø310，双掌托盘沿 | **29 cm**（右 −270 / 左 +20） | **−15°** | yaw −30° / pitch −3°（转向盘） |
| **H2** | 双掌大盘·胸前珍视·低位近合 | 掌 z=320，盘在胸前（比 H1 低 18 cm） | 大盘 Ø220，五指微曲扣盘沿 | **22 cm**（右 −200 / 左 +20） | **−15°** | yaw 0° / pitch **+20°**（低头看盘） |

![H1/H2 总览（低角度）](figs/overview.png)

| H1 高位 | H2 胸前珍视 |
|---|---|
| ![H1](figs/H1_plate_high.png) | ![H2](figs/H2_plate_face.png) |

### 关键事实：为什么不是“掌心贴掌心”

- 右臂 **掌心朝上**时，官方限位下右手最近只能到 y≈−260（z=500）/ y≈−280（z=420）；再往中间就无解（IK 收敛但超限，已丢弃）。
- 左臂可以跨到 y≈0…+20。
- 所以**两掌最近的合法间距是 28–29 cm**；这已经是这台机器“双掌朝上”姿态的物理极限，不是没搜。
- 这版让 **大盘直径（30–31 cm）正好等于双手间距**：两只手掌落在盘沿上，盘把两只手“连”起来；拇指侧相对、指节包住盘沿。视觉上是“双手合托一只大盘”，不是掌心/手腕贴在一起。
- 如果一定要掌心/手腕相接：只能改成**手掌侧立/手指相对**（盘就不能平托），或者**给保持器开腰/改手型**——这两条都超出“不改保持器”的范围，需要单独评审。

> 腰：H1/H2 的设计腰都是 **−15°**。程序**不会自己转腰**；真机需要先用 F710 把腰摆到 −15°，再起保持器。`pose_show.py --go` 的预检会核对腰部参考，偏差 >3° 直接 BLOCK。设计/干跑用 `--waist-deg` 可预览别的腰角。

---

## 2. 动作设计

- **H1 高位**：双掌在肩上方、下颌前合托大盘；左臂横过胸前，右臂外展；腰 −15° 把胸腔转向大盘，头 yaw −30° 追着盘子。像把大盘举到肩上展示。
- **H2 胸前珍视（低位近合）**：双掌在 **z=320**（比 H1 低 18 cm、比旧 H2 低 10 cm）合托 **Ø22 大盘**，**双手间距 22 cm**（右 −200 / 左 +20，接近合拢）；**五指微微收起（四指 120°/约 34°、拇指 40°/120°）**扣住盘沿；腰 −15°，头 **yaw 0°/pitch +20° 低头看盘**。
- 两版都用了 **双臂 14 + 头 2 + 双手 12 = 28 个指令通道**；腰是设计角（−15°），执行时由人预置。
- 手型：H1 四指 176° 张开托盘沿；H2 四指 **120°（约 34° 微曲）**、拇指 40°/120°，是“微微翘起/收起”的捧，不是全收。
- 大盘：金色浅盘 + 中心红宝石，Ø300–310；道具要**很轻**（泡沫板/纸浆盘/3D 打印空心盘，建议 <150 g）。实物盘如果太重，手腕会下垂，执行器的重力校正不一定兜得住。

### 为什么不是 10 cm

- 右臂掌心朝上时，右手最近只能到 y≈−260（z=500）/ y≈−280（z=420）；再往中间，IK 收敛但超官方限位。
- 左臂在 z=420 能到 y≈0；在 z=380 到 y=0 也失败。
- 腰 −20°/−30°/−35° 都试过，不能让右手到 y≈−50；腰不是瓶颈，**右臂本身的限位**是瓶颈。
- 所以“双手在身体正中间、掌心间距 10–15 cm”在“掌心朝上”前提下**做不到**。H2 的 28 cm 是合法极限；再近只能改手型（手掌侧立/手指相对，盘不能平托）或改末端/手臂。

### 如果你想更接近“掌中珍视”

- **方案 A（已做）**：H2 大盘 30 cm，双掌扣盘沿、头前倾；手 28 cm，视觉上“手—盘—手”连成一体。
- **方案 B（未做，需改手型）**：双掌侧立、指尖/拇指相对，托一个竖着的大纪念物（奖牌/相框/厚书）；手可以真正靠近，但不是“平托”。
- **方案 C（硬件）**：换更长/更多自由度的右臂或改保持器开腰/放宽右臂限位；需要安全评审。

### 参考（这次不只机器人）

- **Mojeh Magazine “The Soloist”**：双手把包举过头顶、手臂在脸前交叉、脸从后面露出——H1/H2 的“大盘挡下颌、脸从盘后露出”直接来自这种编辑大片结构：  
  <https://visie.io/media/mojeh-magazine-the-soloist-quilted-handbag-editorial-481487>
- **双臂高举托大片叶子/大帽**的编辑大片 prompt（“holding a large leaf over the head like an umbrella”）：  
  <https://www.wikiprompt.org/fashion-editorial-portrait-with-identity-preservation>
- **低角度仰拍、双臂举起的动态时尚片**：  
  <https://www.piclumen.com/explore/69e18f9e2891fb1b9af059f4/>
- **Contrapposto / 对立式平衡**（腰与头反向、体重线偏移）：  
  <https://en.wikipedia.org/wiki/Contrapposto>
- **Leading line / 对角线构图**：  
  <https://en.wikipedia.org/wiki/Leading_line>

---

## 3. 离线验证

| 姿态 | 段数 | 单段最大 | 臂运动合计* | 桌内净空最小 | 自碰最小 | 目标位自碰 | validate_move | 仿真 |
|---|---:|---:|---:|---:|---:|---:|---|---|
| H1 高位 | 20 | 56.0° | 212.2 s | 241.1 mm | 32.9 mm | 32.9 mm | 20/20 OK | 20/20 ARM-DONE |
| H2 胸前珍视（低位） | 20 | 45.2° | 193.0 s | 177.0 mm | 32.4 mm | 32.4 mm | 20/20 OK | 20/20 ARM-DONE |

\* 含抬起 + 到展示位 + 返回 + 回起始；不含展示保持、手型与关卡。`--speed 8` 约再省 25%。

- 设计腰 −15°；仿真时把 `sim_hold_state.json` 的腰设为 −15°，预检通过。
- 所有段单关节 ≤60°（`split_path` 逐段复核，超 60° 继续细分）。
- H1/H2 的最终自碰 32.9/39.8 mm，刚过 30 mm 警戒线；主要限制是左大臂 vs 躯干（左臂横过胸前）。
- 20/20 段 `ctrl_hold.validate_move` 对拍 OK，0 REJECT。

### 未验证 / 风险

- **未上真机**。腰预置、重力下垂、TCP 误差、手部实际贴盘、盘的真实重量都未测。
- 左臂起始实测 `q4=88.2°` 比官方 `84.8°` 大 3.4°；回位目标夹到 `83.8°`，左臂最终离起始约 4.4°。H1/H2 都动左臂，都会遇到。
- H1/H2 的自碰 32.9/32.5 刚过线；真机躯干/背包外形与 URDF 有差异时，先小角度试，不要第一次就上大盘。
- 大盘只是**道具示意**；没有做盘-手碰撞/抓取建模。实物盘必须很轻、盘底平整，放/取时人手不要碰手臂；复位前必须取走。
- 腰 −15° 是设计角；如果现场 F710 只能到 ±10° 或不想转腰，可以用 `--waist-deg 0` 重新干跑（手位/自碰会变，必须重算，不要直接套 H1/H2 的计划）。

---

## 4. 运行

```bash
PY=~/atom_calib_clean/.venv/bin/python
$PY ~/atom_ctrl/pose_show.py --list
$PY ~/atom_ctrl/pose_show.py --pose plate_high            # 干跑
$PY ~/atom_ctrl/pose_show.py --pose plate_high --go       # 真机（先把腰摆到 -15°）
$PY ~/atom_ctrl/pose_show.py --pose plate_face --go --speed 8 --hold-s 120
```

- 真机顺序：F710 把腰摆到 −15° → 确认头/臂/升降 → 起保持器 HOLD/FSM=2 → 跑 `pose_show.py --go`。预检会核对腰部参考。
- `--pose all` 只用于干跑/仿真；`--go` 一次一个姿态。
- 展示位保持：Enter / `touch /tmp/atom_pose_reset` / `--hold-s N`。
- 出图：

```bash
POSE_ASSETS=<workspace>/work \
python -X utf8 poses/H1-H2_合掌大盘/code/render_pose_show.py \
  --plans poses/H1-H2_合掌大盘/plans/*.json \
  --out <workspace>/work/pose_show/figs --dpi 150 --overview
```

---

## 5. 文件

```
H1-H2_合掌大盘/
├── README.md
├── code/
│   ├── pose_show.py                # 规划+执行（与 runtime/atom_ctrl 同一份）
│   └── render_pose_show.py         # 六视图 + 低角度总览
├── plans/
│   ├── H1_plate_high_plan.json
│   └── H2_plate_face_plan.json
├── figs/
│   ├── H1_plate_high.png  H2_plate_face.png
│   └── overview.png
└── logs/
    ├── dry_H1_plate_high.log  dry_H2_plate_face.log
    └── sim_H1_plate_high.log  sim_H2_plate_face.log
```

之前的稳妥版 P1–P4、动态版 D1–D4 仍在 `../P1-P4_稳妥版/`、`D1-D4_动态版/`；运行时程序同时支持 `plate_high|plate_face|star|present|cradle|hero|tray|torch|dual|wave`。
