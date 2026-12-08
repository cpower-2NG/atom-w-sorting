# 部署与环境搭建（全新 / 重置过的同型 PC2）

> 适用：档1、档2（两档的目录结构、环境、部署方式完全相同，只是 `runtime/atom_ctrl/` 里的文件不同）。
> 本文讲的是「一台干净的 PC2 怎么从零装到能跑」。日常部署只看所属档的 README 即可。
> 标注约定：**【原机实测】**= 2026-12-04 真机 PC2 上核实过的事实；**【还原步骤】**= 按原机环境的构造过程还原出来的步骤，**没有在全新机器上从头验证过**，遇到不一致以报错为准、逐项核对版本。

---

## 0. 先搞清楚三件事

| 件事 | 说明 |
|---|---|
| **这套代码只适用于 1120 RC 固件** | 走的是 MIT 直推（`rt/upper/cmd`）+ 状态机 ID `0/1/2`。旧机 1200 位控固件（`rt/posctl/*`、`~/1200_stable_py`）**不能用本包**。拿到机器人先和赛方/厂商确认固件版本。 |
| **原机 PC2 没有外网** | pip / 下载要走代理、镜像或 U 盘离线包。原机开发时的做法：conda 清华镜像、pip 清华镜像、torch 用 PyTorch 官方 cu121 源。 |
| **标定是「一台机器一份」** | `runtime/atom_sorting/config/calibration.yaml` 是本队那台机器的手眼标定结果（相机序列号 `254122304597`）。**换机器人必须重标**，见 §8。 |

### 0.1 原机环境（照这个对）

| 项 | 原机值 |
|---|---|
| PC2 系统 | Ubuntu 20.04.6 LTS，内核 5.15.0-139；NVIDIA RTX 5000 Ada（16 GB），驱动 535.183.01 |
| 网络 | PC2 `192.168.8.13`（用户 `dobotpc2`），PC1 运控机 `192.168.8.234`（RPC 51234 / 51235），对 PC1 的网卡名 `enp111s0` |
| conda | Miniforge3（conda 25.3.0），环境 `Atom` = Python 3.8.20 |
| 执行/手控环境 | `~/atom_calib_clean/.venv` = Python 3.10.22 |
| 厂商 SDK | `~/sdk_1120_rc/1120_rc/sdk/`（来自 `sdk_1120_rc.tar.xz`，约 7 MB）：`API/`、`idl/`、`config/` |
| 相机 | 头部 RealSense D455（RGB-D），USB 接 PC2；腕部两台 D405 本任务不用 |
| 登录 | 账号密码 / 远程桌面密码 / Wi-Fi 密码：见随机文档，本包不收录明文 |

完整包清单见 `docs/reference/pc2_env_info.txt`（两个环境的 pip freeze、系统版本），路径清单见 `docs/reference/pc2_paths_info.txt`。

---

## 1. 连上 PC2

```bash
# 开发机（Windows）与 PC2 同一网段：给开发机的有线网卡配一个辅助 IP，例如 192.168.8.157/24
ssh dobotpc2@192.168.8.13            # 需要密码时输入随机文档里的登录密码
# 远程桌面（看相机画面 / 用终端都行）：运行 mstsc，地址 192.168.8.13:3390，Session 选 Xorg
```

建议在开发机 `~/.ssh/config` 里配一个别名，后面所有 `ssh dobot-pc2` 命令都靠它：

```
Host dobot-pc2
    HostName 192.168.8.13
    User dobotpc2
```

PC2 上确认网络（**必须看到 192.168.8.x 的地址，且能 ping 通 PC1**）：

```bash
ip -o -4 addr show                      # 记下「对 PC1 的那张网卡」的名字，原机是 enp111s0
ping -c 3 192.168.8.234                 # PC1 运控机
```

> 网卡名如果不是 `enp111s0`：保持器 `ctrl_hold.py` 和 `robot_ctl.py` 会按「192.168.8. 同网段」自动找网卡，不用改；但规划器和执行器是写死的，要按 §6 统一改名。

---

## 2. 安装厂商 SDK（不在本包里）

本包只带了 SDK 的两个配置文件（`config/atomW_controlParams.json`、`config/jointLimit.json`）。SDK 本体（`sdk_1120_rc.tar.xz`）向赛方/厂商索取：

```bash
# PC2
mkdir -p ~/sdk_1120_rc && tar -xJf sdk_1120_rc.tar.xz -C ~/sdk_1120_rc
ls ~/sdk_1120_rc/1120_rc/sdk/config/   # 应有 atomW_controlParams.json  jointLimit.json  cyclonedds.xml
ls ~/sdk_1120_rc/1120_rc/sdk/idl/      # 应有 upper_cmd.h  upper_state.h  hands_cmd.h  …
md5sum ~/sdk_1120_rc/1120_rc/sdk/config/jointLimit.json   # 应为 335c0148…（与本包 config/jointLimit.json 相同）
```

- `jointLimit.json` 与本包不一致：**不要覆盖**，先把差异记下来再判断（本包这份是原机真机在用的）。
- `atomW_controlParams.json`：厂商出厂是「两臂 200」；本队真机成功用的是**拆分刚度**（肩/肘 800/20、腕 200/1）。安装本包版本见 §4 的 `WITH_GAINS=1`。

---

## 3. 把代码包放到 PC2

三种方式任选：

| 方式 | 做法 | 适用 |
|---|---|---|
| **A. U 盘 / 远程桌面拷贝（推荐新手）** | 把所属档的**整个目录**拷到 PC2 的 `~/`（例如 `~/atom_w_sorting_档1/`），然后在 PC2 上执行 `bash scripts/install_on_pc2.sh` | PC2 现场就能操作 |
| **B. 开发机 SSH 推送** | 开发机上在包根目录执行 `bash scripts/deploy_to_pc2.sh`（依赖 `dobot-pc2` 别名） | 开发机与 PC2 同网段 |
| **C. tar 一把梭** | `tar -czf pkg.tgz <档目录>` → `scp` → PC2 上 `tar -xzf` → 方式 A | 网络不稳 |

安装后的位置（两档相同）：

```
~/atom_ctrl/            规划器 / 执行器 / 保持器 / 自检 / 日志 / 计划      ← runtime/atom_ctrl
~/atom_sorting/         基础库 atom_skill、robot_ctl.py、标定与配置、IDL   ← runtime/atom_sorting
~/atom_calib_clean/     灵巧手驱动 hand_ctl.py、标定工具、IDL、cyclonedds.xml ← runtime/atom_calib_clean
~/vision_test/models/   YOLO 权重 best_atomw_v3.pt                        ← runtime/vision_test
~/atom-w-p2/ + ~/atom-w-p2*.urdf   整机模型（仅护栏/研究工具用，可缺）    ← runtime/
```

### 方式 A：在 PC2 本机安装

```bash
cd ~/atom_w_sorting_档1                 # 你拷过来的包根目录（档2 同理）
bash scripts/install_on_pc2.sh          # 复制 + md5 校验 + 语法检查 + 离线自检，并写 ~/atom_ctrl/deploy_ok.txt
```

- 第一次装、Python 环境还没装好：`SKIP_TESTS=1 bash scripts/install_on_pc2.sh`（只复制和校验），等 §5 装完再补跑 `bash ~/atom_ctrl/selfcheck.sh`。
- 要同时安装拆分刚度：`WITH_GAINS=1 bash scripts/install_on_pc2.sh`（原文件自动备份为 `atomW_controlParams.json.bak_<时间>`）。
- 脚本检测到保持器或执行器正在运行会**拒绝安装**（先手柄 `LB+A` 回阻尼、确认进程退出）。
- 安装**不会**让机器人动，也不会启动任何进程。

### 方式 B：从开发机推送

```bash
bash scripts/deploy_to_pc2.sh                        # 代码 + 基础库 + calib 包
WITH_MODELS=1 WITH_MESHES=1 WITH_SAMPLES=1 bash scripts/deploy_to_pc2.sh   # 首次：连模型、网格、离线样本
WITH_GAINS=1 bash scripts/deploy_to_pc2.sh          # 安装拆分刚度
```

### 安装后核对

```bash
cat ~/atom_ctrl/deploy_ok.txt                       # 时间 + 核心文件 md5（安装脚本写的）
pgrep -af 'ctrl_hold|task_run|plan_task'            # 应为空
ls -la ~/vision_test/models/ ~/atom_calib_clean/.venv/bin/python ~/miniforge3/envs/Atom/bin/python
```

> `deploy_ok.txt` 里的 md5 与 README「版本校验」表、包根目录 `MANIFEST.md5` 对得上，才是完整安装的包。

---

## 4. 增益文件（很容易漏，漏了手感完全不同）

| 文件 | md5 | 内容 | 什么时候用 |
|---|---|---|---|
| `config/atomW_controlParams.json` | `92d12d46…` | 肩×3 + 肘 pitch/roll **kp 800 / kd 20**，腕 200/1，头 200/0.25，腰 200/5 | **本队全部真机成功轮用的就是它**（两档都是） |
| `config/atomW_controlParams.vendor.json` | `a2b1f6da…` | 厂商出厂：肩 200/3、肘 200/4（左肘 kd 8）、腕 200/1 | 回滚用 |

- 保持器 `ctrl_hold.py` **只在启动时读一次**这个文件；换了文件要重启保持器才生效（先 `LB+A` 回阻尼 → 起新保持器 → `LT+RT`）。
- 保持器启动日志会打印实际读到的增益，例如 `增益=官方 atomW_controlParams.json（腰 200/5.0 肩 800/20.0 肘pitch 800/20.0 腕 200/1.0 头 200/0.25）`——**每次起保持器都看一眼这一行**。
- 文件里的 `index` 字段有厂商遗留错误（`right_elbow_pitch` 写成 22），保持器按**数组顺序**读下标 12..28，不要按 `index` 改。

---

## 5. Python 环境（两个，别混用）【还原步骤】

| 环境 | 解释器 | 跑什么 | 关键依赖 |
|---|---|---|---|
| **Atom** | `~/miniforge3/envs/Atom/bin/python`（3.8.20） | 规划器 `plan_task*.py`、保持器 `ctrl_hold.py`、`robot_ctl.py`、采集 `capture_once.py` / `pipeline.py`、多瓶循环 | numpy 1.23.5、opencv 4.1.2.30、PyYAML 6.0.1、cyclonedds 0.10.5、pyrealsense2 2.55.1、torch 2.3.0(cu121)、ultralytics 8.4.225、scipy 1.10.1 |
| **calib venv** | `~/atom_calib_clean/.venv/bin/python`（3.10.22） | 执行器 `task_run*.py`、灵巧手 `hand_ctl.py`、标定工具 `calibrate_a2` | cyclonedds 0.10.5、numpy 2.2.6、scipy 1.15.3、opencv-contrib-python-headless 5.1.0、pyrealsense2 2.59.2、PyYAML 6.0.4、rich / rich-click / click |

**如果 PC2 是厂商原厂镜像**，`Atom` 环境大概率已经存在（厂商 provisioning 时建的）：先按下面的「验证」检查，缺什么补什么，不要删了重建。两个环境都没有时再按下面「从零建」。

### 5.1 Atom 环境（Python 3.8）

从零建【还原步骤】：

```bash
# PC2（需要外网/代理；离线则先把 wheel 下好再 pip install --no-index --find-links）
bash Miniforge3-25.3.0-3-Linux-x86_64.sh -b -p ~/miniforge3
~/miniforge3/bin/conda create -y -n Atom python==3.8.20
~/miniforge3/envs/Atom/bin/pip install torch==2.3.0 torchvision==0.18.0 torchaudio==2.3.0 \
    --index-url https://download.pytorch.org/whl/cu121
~/miniforge3/envs/Atom/bin/pip install -r <包根目录>/requirements-atom38.txt
# 可选：C++ 加速核编译需要 zig：~/miniforge3/envs/Atom/bin/pip install ziglang
```

验证（每个 import 都不能报错）：

```bash
~/miniforge3/envs/Atom/bin/python - <<'PY'
import sys; print(sys.version)
import numpy, yaml, cv2, scipy, torch, torchvision, ultralytics, pyrealsense2, cyclonedds
print("numpy", numpy.__version__, "| cv2", cv2.__version__, "| torch", torch.__version__, "| cuda", torch.cuda.is_available())
print("ultralytics", ultralytics.__version__, "| cyclonedds", cyclonedds.__version__)
PY
```

期望：`cuda True`（YOLO 跑 GPU）；`torch 2.3.0+cu121`；`cyclonedds 0.10.5`。`cuda False` 时规划会退到 CPU，很慢但能跑——先查驱动（`nvidia-smi`）。

### 5.2 calib venv（Python 3.10）

原机用的是一份独立编译的 CPython 3.10.22（放在 `~/atom_calib_clean/python310/`），外加离线 wheel 目录 `~/atom_calib_clean/wheels_py310/`；这两样**不在本包里**（体积大且未拉取）。任何 CPython 3.10.x 都可以【还原步骤】：

```bash
# PC2：需要一个 python3.10（系统自带 / deadsnakes / conda 均可）。示例用 conda：
~/miniforge3/bin/conda create -y -n py310base python=3.10
~/miniforge3/envs/py310base/bin/python3.10 -m venv ~/atom_calib_clean/.venv
~/atom_calib_clean/.venv/bin/pip install -r <包根目录>/requirements-calib310.txt
```

验证：

```bash
~/atom_calib_clean/.venv/bin/python -c "import sys, numpy, yaml, cv2, scipy, cyclonedds; print(sys.version.split()[0], numpy.__version__, cyclonedds.__version__)"
cd ~/atom_calib_clean && ~/atom_calib_clean/.venv/bin/python -c "import atom_skill.tools.hand_ctl; print('hand_ctl OK')"
```

期望：`3.10.x 2.2.6 0.10.5`，第二行 `hand_ctl OK`。

### 5.3 装完两个环境后：补跑离线自检

```bash
bash ~/atom_ctrl/selfcheck.sh
```

期望（档1、档2 相同）：`test_task_run_pure.py` → `合计 91 项，通过 91，失败 0`；`test_left_arm_pure.py` → `合计 10 项，失败 0`；`test_new_features.py` → `合计 53 项，失败 0 项`；`sort_loop.py --selftest` → `合计 7 项，失败 0 项`。这些测试**不碰 DDS / 相机 / 机器人**。

> 这些自检在 2026-12-04 收尾时于 Windows + Python 3.12 上对两档包各跑过一遍，全部通过；在 PC2 原机两环境里历史部署时也跑过。

---

## 6. 网卡名（换机器最容易卡住的一步）

DDS 必须绑定「对 PC1 的那张网卡」。代码里写死了 `enp111s0`（原机网卡名）的位置：

| 位置 | 是否自动探测 | 需要手改？ |
|---|---|---|
| `~/atom_ctrl/ctrl_hold.py`、`~/atom_sorting/scripts/robot_ctl.py` | 是（按 192.168.8. 同网段找网卡） | 不需要 |
| `~/atom_ctrl/plan_task.py`（及档2 的 `plan_task_cross_shift.py`、`plan_task_fast.py`、`fast/plan_task_impl.py`） | 否 | **需要** |
| `~/atom_calib_clean/config/cyclonedds.xml`（执行器、hand_ctl 用） | 否 | **需要** |
| `~/atom_ctrl/ro_*_watch.py`、`plan_trial.py` 等辅助工具；`~/atom_sorting/atom_skill/motion_backend.py`、`scripts/pipeline.py` 等旧脚本 | 否 | 用到才改 |

新机器网卡名不同时，一条命令统一改名（把 `NEWNAME` 换成 §1 查到的名字）：

```bash
grep -rl enp111s0 ~/atom_ctrl ~/atom_sorting ~/atom_calib_clean --include='*.py' --include='*.xml' \
  | xargs sed -i 's/enp111s0/NEWNAME/g'
```

改完后这些文件的 md5 会与 `MANIFEST.md5` 不同，这是预期的；在 `deploy_ok.txt` 旁记一笔。

---

## 7. 相机与模型

```bash
# 相机：D455 应被枚举到（原机 /dev/video14-19）
ls /dev/video* ; rs-enumerate-devices 2>/dev/null | head      # 没装 librealsense 工具时用下面的 Python
~/miniforge3/envs/Atom/bin/python -c "import pyrealsense2 as rs; ctx=rs.context(); print([d.get_info(rs.camera_info.serial_number) for d in ctx.devices])"
# 模型
md5sum ~/vision_test/models/best_atomw_v3.pt                  # 应为 68a9ed6c…
```

- pip 版 `pyrealsense2` 自带 librealsense 运行库，但**不装 udev 规则**。若系统能看到 `/dev/video*`、Python 却报 `No device connected` / 权限错误：安装 RealSense 的 udev 规则（librealsense 源码包 `config/99-realsense-libusb.rules` 复制到 `/etc/udev/rules.d/`），然后 `sudo udevadm control --reload-rules && sudo udevadm trigger`，拔插相机。【还原步骤，原机相机开箱可用】
- 被 `EmbodyLink` / 遥操服务 / 标定网页占用相机时报 `Device or resource busy`：`fuser -v /dev/video*` 找出占用进程并关掉；只做分拣时不要开 EmbodyLink。
- 相机序列号写进了 `~/atom_sorting/config/calibration.yaml`（`camera_serial`）。**换相机 = 换了光心位置，必须重标**。

---

## 8. 标定（换机器人 / 换相机 / 撞过头部之后必做）

`calibration.yaml` 里是手眼外参 `T_head_pitch_cam`（相机光心相对头部俯仰关节），运行时按当前头/腰关节角动态算 `T_base_cam`。标定流程（ArUco eye-in-hand）用的工具都在 `~/atom_calib_clean/atom_skill/tools/`，**全程只读、不发任何指令**；机器人移动用厂商控制器/拖动/手柄：

```bash
cd ~/atom_calib_clean && export CYCLONEDDS_URI=file://$PWD/config/cyclonedds.xml
PY=~/atom_calib_clean/.venv/bin/python
$PY -m atom_skill.tools.generate_aruco_board                 # 生成 1:1 打印的标定板（assets/ 里已有现成 PDF）
$PY -m atom_skill.tools.check_board --ids 0 1 2 3 --marker-mm 40 --sep-mm 10   # 只读：头部相机能否看到板
$PY -m atom_skill.tools.calibrate_a2 check                   # 只读：DDS / 电机 / RealSense 体检
$PY -m atom_skill.tools.calibrate_a2 capture-handeye --arm left --session ~/calib_runs/run1 --port 8898   # 网页采 12–16 帧
$PY -m atom_skill.tools.calibrate_a2 solve-handeye          # 离线求解，写入 calibration.yaml
$PY -m atom_skill.tools.calibrate_a2 verify --arm left --port 8898   # 只读：视觉瓶心 vs FK 掌心
```

**每次上电后的外参自检（不用重标也能发现问题；团队安全审查建议的做法）**：在 2–3 个不同头部俯仰角下各拍一帧（图、深度和当秒位姿必须存在一起），对每帧跑一次离线规划，比较桌面倾角和瓶处桌面高度：各帧应一致（高度差 ±5 mm 内）且接近水平。不一致就**不要跑任务**，重做手眼标定。原机标定质量：重投影 2.355 px、平移 7.30 mm RMS、旋转 2.79° RMS。

```bash
# PC2。每换一个头姿重复一次，N 取不同名字（h1 / h2 / h3）
N=h1; D=~/chk/$N; PYA=~/miniforge3/envs/Atom/bin/python; mkdir -p $D
$PYA ~/atom_ctrl/capture_once.py $N                       # 存到 ~/pipeline_test/${N}_rgb.png / _depth_m.npy / _pose.json（同秒位姿）
cp ~/pipeline_test/${N}_rgb.png $D/rgb.png; cp ~/pipeline_test/${N}_depth_m.npy $D/depth_m.npy; cp ~/pipeline_test/${N}_pose.json $D/pose.json
$PYA ~/atom_ctrl/plan_task.py --offline --capture-dir $D --out ~/chk/plan_$N
$PYA -c "import json; print(json.load(open('$HOME/chk/plan_$N/task_plan.json'))['table'])"   # 看 tilt_deg 与 z_at_bottle
```

> `capture_once.py` 里写死了 `/home/dobotpc2/...`（PC2 用户名 `dobotpc2`）。用户名不同时要改它和 `~/atom_ctrl/selftest.sh` 里的绝对路径。

换末端（手）时另需改 `robot_config.yaml` 的 `end_effector.type` 与 `tcp_offset`；本项目的 TCP 名义值（腕轴→掌心 170 / ±35 / 0 mm）未精标（判定 FAIL），靠执行器的重力下垂闭环 + 抓取位关卡兜底。

---

## 9. 第一次上机的完整顺序

1. §1–§8 全部完成；`bash ~/atom_ctrl/selfcheck.sh` 全过。
2. 机器人上电、自检完成 → 手柄 `LB+A` 进阻尼（FSM=1）→ **托住头**。细节见《操作手册_官方手册要点.md》。
3. 只读检查（Atom 环境）：`~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py status`
   期望：`FSM=1`；`lift(leg): enabled=0/3 … mech_brake=LOCKED`；各节点 `errs=[]`；`strong_power_voltage≈50V`。
   - 电压 ≈0 / 节点 `node_state=0`：急停没旋出或 PC1 运控没起来（见《故障排查手册》§2）。
4. 上肢上使能：`… robot_ctl.py enable --confirm`（**仅上肢 17 轴；绝不加 `--include-lift`**）。
5. 起保持器（FSM=1 下，目标=实测，不会动）：
   `… ~/atom_ctrl/ctrl_hold.py start --wait-timeout 1800 --max-drop-mm 8.0 --allow-fsm2 --accept-lift-servo --head-move-s 3.0`
   看日志里的**增益行**和 `[WAIT_FSM2]`。
6. 手柄 `LT+RT` 进调试（FSM=2）→ `… ~/atom_ctrl/ctrl_hold.py status`：`FSM=2`、阶段 `HOLD`、`rate_hz ≥ 90`、仅 `lift` 告警（升降 3/3 是固件行为）。
   然后把头摆到观察位（只动头；本队成功轮约为偏航 1.0° / 俯仰 21.7°，俯仰不要超过 34.95°）：
   `~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/hold_cmd.py move --axes head --target 1.0,21.5 --profile linear --dur-s 4`
7. 空手手测：`~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run.py --hand-check`（左右手各一次）。
8. 按 README 的「运行」小节：`rm -f /tmp/atom_task_abort /tmp/atom_task_continue` → 现场规划 → 审查 → dry-run → `--stop-after insert` 分段执行。

## 10. 默认路径与环境变量速查

| 变量 | 默认 | 作用 |
|---|---|---|
| `ATOM_ROOT` | `~/atom_sorting` | 规划器找 `atom_skill` / `config` / 模型 |
| `ATOM_SDK_CFG` | `~/sdk_1120_rc/1120_rc/sdk/config` | 规划器找 `atomW_controlParams.json`、`jointLimit.json` |
| `CYCLONEDDS_URI` | 执行器默认 `file://~/atom_calib_clean/config/cyclonedds.xml`；保持器 / robot_ctl / 规划器在代码里内联生成 | DDS 域与网卡 |
| `ATOM_YOLO` | 无（权重路径读 `robot_config.yaml` 的 `perception.yolo_weights` = `~/vision_test/models/best_atomw_v3.pt`） | 离线调试时覆盖权重路径 |
| `PYTHONDONTWRITEBYTECODE` | 执行器内默认 1 | 不写 `__pycache__` |

保持器/执行器的运行时文件都在 `/tmp`：`/tmp/atom_ctrl_hold.cmd`（指令）、`/tmp/atom_ctrl_hold.json`（保持器状态）、`/tmp/atom_arm_hold.pid`、`/tmp/atom_task_continue|abort|exit`、`/tmp/atom_loop_abort`。日志在 `~/atom_ctrl/logs/`。
