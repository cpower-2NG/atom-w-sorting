# Dobot Atom-W EmbodyLink (`v1.1.2_beta2`) 实机使用与对接文档

> 本文档结合官方《ATOM 系列遥操作使用说明 V1.3》与当前新机 PC2（`192.168.8.13`、Ubuntu 20.04、1120 RC 固件）实机盘点整理，专门便于新开会话快速接手与实操。

---

## 1. EmbodyLink 定位与功能边界（先分清，不跑偏）

**EmbodyLink**（内部模块名 `DobotRXStudio`，当前装机版本 **`v1.1.2_beta2`**）是越疆官方的 **PC2 端具身智能图形工具链平台**，核心面向 **遥操作数采 → 标注 → 导出 → 训练** 全链路：

| 功能模块 | 实际对应组件 | 是否支持 | 说明 |
|---|---|---|---|
| **VR 手势 / 手柄遥操作 & 数据录制** | `FormDataCollect` + `tool/teleoperateapp` | ✅ 支持 | 支持 Quest 3 / Apple Vision Pro 浏览器接入（Vuer）实时同步双臂、头、灵巧手/夹爪、底盘，并按 `save_data_fps` 录制轨迹 |
| **数据管理与回看标注** | `FormDataList` / `FormDataAnnotation` / `tool/pklparserapp` | ✅ 支持 | 查看已采样本列表、人工分段标注与质量筛查 |
| **多格式导出** | `FormDataExport` + `tool/robotformatapp` | ✅ 支持 | 支持导出 **HDF5** 与 **LeRobot** 格式数据集 |
| **云端上传 & 训练监控** | `FormDataUpload` (`ossutil`) / `FormModelTraining` | ✅ 支持 | 需联网与越疆云端/训练服务账号 |
| **底层上电/单轴点动/抱闸释放** | — | ❌ **非主打** | 底层上使能、清报错、切状态机（`fsm=0/1/2`）请用随车 **DOBOT Ex App + F710 遥控器**，或直接使用电脑端命令行 `~/atom_sorting/scripts/robot_ctl.py` |

> **与赛事路线（YOLO + 传统 IK）的关系**：
> - 如果只做 **YOLO + 传统 IK** 分拣，不需要长期开着 EmbodyLink（避免占用双腕 D405 与 DDS）；
> - 如果需要**直观监控相机画面、采集示范轨迹（用于回放 `replay_trajectory.py` 或后续模仿学习对比）**、或在远程桌面上图形化核验设备连接，用 EmbodyLink 非常顺手。

---

## 2. 本机实测路径、硬件参数与服务状态

### 2.1 安装路径与关键文件（PC2: `dobotpc2@192.168.8.13`）

| 项目 | 本机实际路径 |
|---|---|
| **启动入口（唯一推荐）** | `/home/dobotpc2/Atom/Embodylink_v1.1.2_beta2/Embodylink/AppRun` |
| **主程序二进制** | `/home/dobotpc2/Atom/Embodylink_v1.1.2_beta2/Embodylink/usr/bin/EmbodyLink` |
| **默认机器人参数** | `.../usr/bin/config/defaultrobot.json` |
| **任务列表记录** | `.../usr/bin/config/robottasklist/taskfile.json` |
| **遥操作参数配置** | `.../usr/bin/tool/teleoperateapp/_internal/teleop/teleop_config.ini` |
| **遥操作 DDS 配置（⚠️ 须改网卡）** | `.../usr/bin/tool/teleoperateapp/_internal/robot/robot_control_dds/cyclonedds.xml` |
| **后台自启安装脚本** | `.../usr/bin/tool/teleoperateapp/_internal/teleoperate_server/setup_service.sh` |
| **已采数据存储目录** | `.../usr/bin/robotcollectdata/data/collect_data/`（本机已有 3 条 `20260920*` 历史测试记录） |
| **后台服务当前状态** | `teleoperate.service` **未安装 / 未运行**（无后台占用） |
| **PC1 接口地址** | 运控 RPC `192.168.8.234:51234` / 设备 `51235` / HTTP `192.168.8.234:22000` |

### 2.2 本机已核实相机配置（`defaultrobot.json` / `teleop_config.ini`）

| 相机位置 | 型号 | 本机配置值 | 说明 |
|---|---|---|---|
| **头部双目 RGB（VR 画面用）** | DECXIN Stereo RGB | `top_camera_id = 12`（`/dev/video12`，`1280×720@60fps`） | 仅遥操作第一视角使用，**不与头部 RealSense D455 (`/dev/video14-19`) 冲突** |
| **头部深度相机（赛事 YOLO+3D 用）** | Intel RealSense D455 | SN `254122304597` | 供 `atom_sorting` 使用，EmbodyLink 默认不占用 |
| **左腕深度相机** | Intel RealSense D405 | `left_hand_camera_sn = 260422274941` | 开启 `use_hand_camera = True` 时由 EmbodyLink 独占 |
| **右腕深度相机** | Intel RealSense D405 | `right_hand_camera_sn = 260422272607` | 开启 `use_hand_camera = True` 时由 EmbodyLink 独占 |

---

## 3. 启动前必做检查（⚠️ 本机已发现的 1 个隐藏配置坑）

### 坑 1：CycloneDDS 网卡名不匹配（会导致遥操作报 `NoneType`）——✅ 本机已修复
实查发现 EmbodyLink 内置的 `cyclonedds.xml` 硬编码了 **`enp88s0`**，而本机 PC2 对接 PC1（`192.168.8.234`）的实际物理网卡是 **`enp111s0`**（`192.168.8.13/24`）。

**本机已于 2026-12-02 执行修复（带备份）**：
```bash
XML=~/Atom/Embodylink_v1.1.2_beta2/Embodylink/usr/bin/tool/teleoperateapp/_internal/robot/robot_control_dds/cyclonedds.xml
cp "$XML" "${XML}.bak_enp88s0"
sed -i 's/enp88s0/enp111s0/g' "$XML"
# 已验证：<NetworkInterface name="enp111s0" priority="default" multicast="true" />
```
> 备注：若换回备份或重装 EmbodyLink，需重新执行本修复。

**附：出厂干净 IDL 已独立拷贝**：EmbodyLink 出厂自带的 `dobot_atom` DDS 消息包已复制到
`~/atom_sorting/atom_skill/dds/dobot_atom`（其 `SetFsmId_` 含 `current_action` 字段，与官方 1120 RC C++ SDK
头文件严格一致；`py_viewer` 旧目录里那份缺字段，属于旧版）。`atom_sorting` 代码已改为优先加载本地这份，
从此与前开发者的旧目录完全解耦。

### 坑 2：不要同时把外网网线插在后背 LAN2（或确认路由不干扰 DDS）
官方手册 FAQ 8.2 提示：后背 `LAN2` 接入其他网络时若未锁定 `CYCLONEDDS_URI` 网卡，容易引起 DDS 通信异常（`'NoneType' object has no attribute 'id' / 'left_arm'`）；改完上面 `enp111s0` 即可彻底规避。

### 坑 3：前置机器状态要求（⚠️ 严禁无闭环支撑时使能升降轴）
> 完整的开机、上使能、升降调高、切调试态与关机 SOP 请务必先看 **[operation_and_safety_sop.md](operation_and_safety_sop.md)**。

启动 EmbodyLink 控制/遥操作前，必须先确保：
1. **所有物理急停全部旋出**（背部急停 + 底盘前后急停）、底盘**维护按钮弹起灯灭**、手自动开关在 **`Manual`**；
2. PC1 运控服务已就绪（`RPC 51234` 在线，`strong_power_voltage ≈ 50V`）；
3. 已按安全顺序上使能并锁定高度：**手柄 `LB+A` 阻尼态 → `robot_ctl.py enable --confirm`（仅上肢 17 轴：腰 1 + 左臂 7 + 右臂 7 + 头 2，升降 3 轴保持 `0/3` 机械抱闸锁死！）**；如需调高，走 `RB+B` → 底盘确认键 + `RB+A` → `RB+UP/DOWN` → `LB+A` 重新抱闸锁死；
4. 机器人切入支持上肢控制的模式：**阻尼锁抱闸态下按 `LT+RT` 进入调试态（`fsm=2`，推荐）**、位置控制或主运控模式。

可用只读状态命令核验（`bleeder(brk_state)` 是泄放电路状态，下肢机械抱闸锁死以 `lift(leg): enabled=0/3 | mech_brake=LOCKED` 为准）：
```bash
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py status
```

---

## 4. 打开 EmbodyLink 图形界面的两种方式

### 方式 A：Windows 远程桌面（推荐，无需额外接显示器）
本机 PC2 的 XRDP 服务已验证监听在 **`3390`** 端口：
1. 在 Windows 电脑按 `Win + R`，输入 **`mstsc`** 回车；
2. 计算机栏填 **`192.168.8.13:3390`**，点击连接；
3. Session 选 `Xorg`，账号 **`dobotpc2`**，输入 PC2 登录密码进入 Ubuntu 桌面；
4. 在桌面打开终端，运行：
   ```bash
   ~/Atom/Embodylink_v1.1.2_beta2/Embodylink/AppRun
   ```

### 方式 B：直连 HDMI 显示器 + 键鼠
1. 掀开机器人背部硅胶盖，插上 **HDMI**（直连 PC2）及 Type-C 扩展坞键鼠；
2. 打开终端执行同样启动命令：
   ```bash
   ~/Atom/Embodylink_v1.1.2_beta2/Embodylink/AppRun
   ```

> **注意**：不要直接双击或单独运行 `usr/bin/EmbodyLink`，必须走 `AppRun`（它会加载 `apprun-hooks/linuxdeploy-plugin-qt-hook.sh` 配置 Qt 动态库环境）。

---

## 5. 常用操作流程速查

### 5.1 配置与启动 VR 遥操作 / 数据采集
1. 在 EmbodyLink 界面创建或打开任务（确认 `top_camera_id = 12`、`use_hand_camera` 按需勾选、`save_data_fps = 20`）；
2. 若头部 USB 重插导致 `/dev/video*` 序号漂移，先确认 DECXIN 双目节点（`v4l2-ctl --list-devices`）并更新 `top_camera_id`；
3. 点击启动遥操作（后台拉起 `teleoperateapp`）；
4. **VR 端（Quest 3 / Vision Pro）**：
   - 连接机器人 Wi-Fi（或外接路由器 `192.168.8.1` 网段）；
   - 打开 VR 浏览器访问遥操作页面，看到实时画面后把窗口拖到正前方，点 **Enter** 进沉浸模式；
   - **手势模式（灵巧手）**：使用前**取掉 VR 手柄电池**（防自动切手柄卡死）；双手张开、肘角 `>30°`、手腕水平保持 **3 秒**触发人机同步（`Control: On`）；
   - **手柄模式（换装大寰 AG-160-95 夹爪时）**：须先在 App 将末端设为大寰夹爪并重启，VR 里关闭「手势和身体追踪」；**左手柄 `Y` 长按 2s** 启停同步、**左手柄 `X` 长按 2s** 启停录制、**食指扳机**控夹爪、**左右摇杆**控底盘；
   - **挂脖子操作（低延迟/直视真机）**：VR 电源休眠设为 4 小时，挂胸前只平移不转身，防止头部参考系突变。
5. **安全退出顺序**：必须**先停止人机同步（`Control: Off`）或停止遥操作程序，再摘下 VR 头显**！

### 5.2 后台开机自启服务（仅当需要通过手机 App 触发遥操作时配置）
```bash
cd ~/Atom/Embodylink_v1.1.2_beta2/Embodylink/usr/bin/tool/teleoperateapp/_internal/teleoperate_server
chmod +x ./setup_service.sh
./setup_service.sh

# 查看实时日志
journalctl -u teleoperate.service -f

# 停止/关闭自启（升级 EmbodyLink 或切回纯代码开发前建议先停掉，防止抢占相机）
sudo systemctl stop teleoperate.service
sudo systemctl disable teleoperate.service
```

### 5.3 数据导出与轨迹复现
- **导出数据集**：在 EmbodyLink 界面「数据导出」选 **HDF5** 或 **LeRobot**，底层调用 `tool/robotformatapp`；
- **录制数据位置**：`~/Atom/Embodylink_v1.1.2_beta2/Embodylink/usr/bin/robotcollectdata/<project_name>/collect_data/<timestamp>/`；
- **轨迹复现**：单条录制包含 `trajectory.txt`，可按手册第 6 节在 `Atom` conda 环境下通过 `replay_trajectory.py` 滤波并回放（注：官方说明暂不支持轮式手柄 18/20 维夹爪数据直接用该脚本回放）。

---

## 6. 与电脑端命令行 (`robot_ctl.py`) 配合使用速查

在没有手机 DOBOT Ex App 或需要快速排错时，直接通过 SSH（`ssh dobot-pc2`）配合以下已部署命令使用：

```bash
# 1. 纯只读检查（电源弱/强电电压、bleeder 泄放电路、20轴使能与 mech_brake=LOCKED/RELEASED、真实关节角、FSM）
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py status

# 2. 清除报错 / 仅上肢17轴上使能 / 下使能（均需 --confirm）
# ⚠️ 1120 RC 固件严禁在无位控托举时追加 --include-lift（脚本已内置防塌互锁）；请先按手柄 LB+A 进入阻尼态，再执行默认上肢上使能
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py clear-errors --confirm
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py enable --confirm
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py disable --confirm

# 3. 切状态机：1=阻尼（待命+下肢抱闸），2=调试态（必须先从 FSM=1 进入，脚本已拦截跳级；勿用 fsm 0 停机）
# 推荐优先使用 F710 手柄（LB+A 阻尼 -> LT+RT 调试；调高用 RB+B -> 确认键+RB+A -> RB+UP -> LB+A 锁抱闸）
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py fsm 1 --confirm
~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py fsm 2 --confirm
# ⚠️ 2026-12-03 实测：进调试态后 PC1 都会把升降 3 轴上使能（enabled=3/3，机械抱闸松开、PC1 托举），
#    手柄 LT+RT 与 RPC SetFsmId(2) 两条路线均如此（托举稳定；下沉发生在回阻尼重新抱闸时约 3~4 mm/次）。
#    规定：软件不切状态机，一律由现场手柄进出调试态；脚本 `fsm 2` 默认拦截，需 --accept-lift-release。
#    进调试态前先起上肢保持器推流（~/atom_ctrl/ctrl_hold.py start），详见 operation_and_safety_sop.md §3.4 / §3.4.1。
```

---

## 7. 常见故障速查表

| 现象 | 常见原因 | 解决方法 |
|---|---|---|
| 启动遥操作报 `'NoneType' object has no attribute 'id' / 'left_arm'` | `cyclonedds.xml` 网卡名不对（本机原为 `enp88s0`，应为 `enp111s0`），或 PC1 未就绪 | 按第 3 节改为 `enp111s0`；跑 `robot_ctl.py status` 确认 PC1 `51234` 与 DDS 在线 |
| 启动遥操作报 `'NoneType' object has no attribute 'hands'` | 灵巧手配置未打开或未收到 `rt/hands/state` | 确认灵巧手供电/配置已启用并重启 PC1 |
| `PC1` 能 ping 通但 `51234` 拒连、DDS 无话题 | 刚解除急停导致 PC1 运控未拉起或保护停止 | 确认背部+底盘所有急停已旋出、维护按钮弹起，按底盘确认键或电源重启一次 |
| `strong_power_voltage ≈ 0V`，关节 `node_state=0` | 物理急停未旋出，或尚未执行上使能 | 先旋出背部+底盘急停，手柄按 **`LB+A`** 进阻尼态后再运行 `robot_ctl.py enable --confirm`（仅上肢 17 轴，绝不加 `--include-lift`）；有 Android 手机也可在 App 点「上使能」后立即按 `LB+A` |
| D405 / D455 报 `Device or resource busy` | `EmbodyLink`、`teleoperate.service` 或 `web_studio6.py` 占用了相机 | `fuser -v /dev/video*` 查占用进程，关闭不需要的视觉/遥操作进程 |
| 升级解压 EmbodyLink 报 `Text file busy` | `teleoperate.service` 正在运行占用 `teleoperateapp` | 先执行 `sudo systemctl stop teleoperate.service` 再解压覆盖 |
| VR 画面延迟/卡顿 | 现场 Wi-Fi 干扰或分辨率过高 | `teleop_config.ini` 降分辨率到 `(480, 640)`、近距 1~2 m、或外接千兆路由器设 `192.168.8.1` |

---

## 8. 新开会话交接清单（直接引用即可）

- **SSH 别名**：`ssh dobot-pc2`（已配置免密私钥 `~/.ssh/dobot_pc2_ed25519`，见 [ssh_setup.md](ssh_setup.md)）
- **PC2 地址与远程桌面**：`192.168.8.13`（SSH `22` / XRDP `3390`，用户 `dobotpc2`），PC1 `192.168.8.234`
- **固件与网卡**：1120 RC 固件（无 `rt/posctl/*`），本机网卡 **`enp111s0`**
- **已就绪赛事工程包**：`~/atom_sorting/`（含 `atom_skill` 双固件接口、7-DOF DLS-IK、稳健 D455+YOLO v3 3D 感知、固定头姿 6 点标定 `scripts/calibrate_handeye.py`、命令行控制 `scripts/robot_ctl.py`）
- **已有参考文档**：**[operation_and_safety_sop.md](operation_and_safety_sop.md)**（必读安全与使能 SOP）、[kinematics_and_calibration.md](kinematics_and_calibration.md)、[ssh_setup.md](ssh_setup.md)、本文档 [embodylink_guide.md](embodylink_guide.md)
