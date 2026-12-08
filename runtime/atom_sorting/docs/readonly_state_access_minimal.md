# Dobot Atom-W 关节角/状态只读读取指南（极简版，给 AI 助手看）

> 场景：Dobot Atom-W 轮式人形机器人（1120 RC 固件），PC2 = Ubuntu 算力机 `192.168.8.13`（SSH 别名 `dobot-pc2`，用户 `dobotpc2`），PC1 = 运控机 `192.168.8.234`。
> 目标：**只读**获取关节角、使能/抱闸、FSM、电源、报警。全文无任何写指令，不会驱动机器人。

---

## 1. 一条命令直接用（首选）

PC2 上已部署现成脚本，Windows 侧直接执行：

```bash
ssh dobot-pc2 "~/miniforge3/envs/Atom/bin/python ~/atom_sorting/scripts/robot_ctl.py status"
```

输出解读（示例见第 5 节）：
- `[RPC 51234] GetFsmId -> {'result': N}`：整机状态机。`0`=零力矩，`1`=阻尼，`2`=调试，`3`=诊断，`100`=准备，`301`=运动。
- `[POWER]`：`weak`/`strong` 为 24V/50V 母线电压（V）；`bleeder(brk_state)` 是泄放电路状态，**不是机械抱闸**。
- `[NODES] lift(leg): enabled=x/3 ... | mech_brake=LOCKED/RELEASED(ACTIVE!)`：
  - `mech_brake=LOCKED`（enabled=0/3）＝ 升降 3 轴下使能、**机械抱闸锁死**（安全）；
  - `RELEASED(ACTIVE!)`（enabled=3/3）＝ 抱闸松开、伺服在主动托举（此时严禁断开控制）。
- `[NODES] ... errs=[...]`：关节错误码，非空即故障（`8752`=硬件过流）。
- `[NODES] ... limit_err=[(i,'pos'),...]`：位置/速度/力矩超限标志，非空即报警源（哪怕 `errs=[]`）。
- `[ALARM] ...` 行：脚本自动给出的报警提示（含 `head_pitch>34.95°` 软限位检查）。
- `[UPPER]` / `[LOWER]` / `[HANDS]`：真实关节角（deg / rad）与高度。

## 2. 数据来源与坐标约定（自己写代码时）

关节角**只**从这两条 DDS 话题读（单位 **rad**；`rt/posctl/*` 在 1120 固件上不存在，读到的限位默认值是假的）：

| 话题 | IDL 类型 | 内容 | 索引布局 |
|---|---|---|---|
| `rt/upper/state` | `dobot_atom.msg.dds_.UpperState_` | `motor_state[17].q`（还有 `dq/tau_est/mode`），`fsm_id`，`is_upper_control`，`bms_state`，`wireless_remote[40]` | `[0]`腰 `[1..7]`左臂 `[8..14]`右臂 `[15,16]`头(yaw,pitch) |
| `rt/lower/state` | `dobot_atom.msg.dds_.LowerState_` | `motor_state[12]`，`fsm_id`，`imu_state` | `[0..2]`升降 3 轴，`[3..11]`虚拟腿（ATOM-W 无实体） |

高度换算（mm）：`hips_height = (0.300*cos(q0) + 0.400*cos(q0+q1)) * 1000`。

辅助话题（可选）：
- `rt/main/nodes/state`（`MainNodesState_`，5 Hz）：每轴 `node_state/servo_state/error_code/warn_code/pos_err_code/...`。判使能看 `servo_state==3`；`left_leg[0..2]` 即升降 3 轴。
- `rt/power/state`（`PowerState_`，5 Hz）：`weak_power_voltage`、`strong_power_voltage`（**单位 0.01V**，除以 100）、`error_codes`、`brk_state`(=泄放电路)。
- `rt/set/fsm/id`（`SetFsmId_`）：算法状态机广播。
- `rt/amr/state`（`AMRState_`）：底盘 `amr_event.emergency_stop_pressed` 等常无样本，缺了不代表异常。

高层 RPC（TCP JSON，只读方法）：`192.168.8.234:51234` 发 `{"jsonrpc":"2.0","method":"GetFsmId","params":{},"id":1}` → 返回 `{"result": <fsm>}`；`51235` 有 `GetDevState`。

## 3. 最小可运行代码片段（PC2，纯只读）

```python
import math, os, sys, time
sys.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
os.environ["CYCLONEDDS_URI"] = ('<CycloneDDS><Domain Id="0"><General><Interfaces>'
    '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
    '</Interfaces><AllowMulticast>spdp</AllowMulticast><MaxMessageSize>65500B</MaxMessageSize>'
    '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from dobot_atom.msg import dds_

dp = DomainParticipant(0)
r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
r_lo = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
time.sleep(0.8)                       # 等样本到达
up = [s for s in r_up.take(64) if s][-1]
lo = [s for s in r_lo.take(64) if s][-1]
q_deg = [math.degrees(float(m.q)) for m in up.motor_state[:17]]
hips  = [math.degrees(float(lo.motor_state[i].q)) for i in range(3)]
h_mm  = (0.300*math.cos(math.radians(hips[0])) + 0.400*math.cos(math.radians(hips[0]+hips[1]))) * 1000
print("fsm:", up.fsm_id, "| waist:", q_deg[0], "| L:", q_deg[1:8], "| R:", q_deg[8:15],
      "| head:", q_deg[15:17], "| hips:", hips, "| h:", round(h_mm,1), "mm")
```

网卡名 `enp111s0` 是本机当前值，换机器时先 `ip -o -4 addr show` 找与 `192.168.8.x` 同网段的那个。

## 4. 硬约束（必读）

1. **只读**：只建 `DataReader`；`rt/upper/cmd`、`rt/lower/cmd`、`rt/enable/motors`、`rt/clear/errors` 及 RPC `SetFsmId` 一律不碰。
2. **升降安全**：`lift enabled=0/3 + mech_brake=LOCKED` 是默认安全态。升降 3 轴一旦被使能（servo_state=3）抱闸立即松开，若无位控托举躯体会塌落（历史事故：触发 8752 过流 + J1 超 +133.96° 软限位）。
3. **官方软限位**（deg，SDK 指南 p.10-11）：升降 `J0[-147.0,173.0] J1[-40.7,133.96] J2[-133.96,52.0]`；`head_pitch[-49.9,+34.95]`；其余见 `~/atom_sorting/docs/operation_and_safety_sop.md`。
4. cyclonedds python 必须用 PC2 的 `~/miniforge3/envs/Atom/bin/python`（0.10.5）。
5. 关节角在**任何使能状态下** `rt/upper|lower/state` 都是真值；`rt/hands/state` 为灵巧手 12 轴（rad）。

## 5. `status` 输出样例（健康态）

```
[RPC 51234] GetFsmId -> {'id': 1, 'jsonrpc': '2.0', 'result': 0}      # result=FSM
[POWER] weak=49.45V | strong(motor_bus)=49.40V | bleeder(brk_state)=0 | err=0 | supply_state=63
[NODES] lift(leg): enabled=0/3, min_bus_V=61, errs=[], limit_err=[] | mech_brake=LOCKED
[NODES] waist    : enabled=0/1, min_bus_V=61, errs=[], limit_err=[]
[NODES] left_arm : enabled=0/7, ...  right_arm: enabled=0/7, ...  head: enabled=0/2, ...
[UPPER] waist=26.26 deg | head=[-27.73, 21.83] deg
        left_arm =[4.51, 3.25, -2.41, 82.58, -14.2, -17.65, 0.1] deg
        right_arm=[-12.89, -7.75, -25.03, 55.87, 83.27, 8.56, 38.16] deg
[LOWER] hips=[-22.67, 77.24, -54.4] deg -> hips_height=508.7 mm
[HANDS] R=[2.958, ...] | L=[2.958, ...] rad
```

完整安全 SOP 与状态机按键说明：`~/atom_sorting/docs/operation_and_safety_sop.md`（Windows 侧仓库 `docs/operation_and_safety_sop.md`）。
