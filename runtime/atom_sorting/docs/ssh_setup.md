# Dobot Atom-W PC2 SSH 通道规范文档

## 1. 网络与主机拓扑

| 节点 | IP 地址 | 角色 | 系统与用途 |
|---|---|---|---|
| 开发机（Windows 本机） | `192.168.8.157/24`（辅助 IP） | 开发控制端 | 代码开发、SSH 远端调试、文档与赛事编排 |
| Dobot PC2（算力主机） | `192.168.8.13:22` | 机器人大脑 / 感知与 AI 主机 | Ubuntu 20.04.6 LTS，RTX 5000 Ada 16GB，挂载 4 路相机（头部 D455 + DECXIN 双目、双腕 D405），当前新机 **1120 RC 固件**配套 `~/sdk_1120_rc`、`~/Atom/Embodylink_v1.1.2_beta2` 与 `~/atom_sorting`（注：`~/1200_stable_py` 为旧机 1200 固件路径） |
| Dobot PC1（运控主机） | `192.168.8.234`（运控 RPC `51234` / 设备 `51235`） | 底层运控 / 状态机主机 | 实时运动控制、DDS 话题收发、状态机与上肢控制权管理 |

> **安全与隔离原则**：遵循「一机一钥」原则，Dobot PC2 使用独立生成的 ED25519 密钥对，与原有 Jetson 密钥（`codex_jetson_ed25519`、`id_ed25519_codex`）完全隔离，不在远端混用或残留旧公钥。

---

## 2. 密钥与客户端配置

### 2.1 专用密钥文件（Windows 本机）
- 私钥：`<开发机用户目录>\.ssh\dobot_pc2_ed25519`
- 公钥：`<开发机用户目录>\.ssh\dobot_pc2_ed25519.pub`
- 算法与指纹：`ED25519`（`SHA256:vhxn1Pe6VXq3wMSZ7PYPabXX+wF1O/jtA+fXEABIRE4`，注释 `dobot-atom-pc2`）

### 2.2 本机 `~/.ssh/config` 规范配置
文件路径：`<开发机用户目录>\.ssh\config`

```sshconfig
Host dobot-pc2
    HostName 192.168.8.13
    Port 22
    User dobotpc2
    IdentityFile ~/.ssh/dobot_pc2_ed25519
    IdentitiesOnly yes
    StrictHostKeyChecking accept-new
    ServerAliveInterval 30
    ServerAliveCountMax 3
```

关键配置说明：
- `IdentitiesOnly yes`：强制只尝试指定的专用私钥，避免误试其他密钥触发服务器认证失败。
- `ServerAliveInterval 30` / `ServerAliveCountMax 3`：保持长连接保活，防止调试期间空闲断线。
- `StrictHostKeyChecking accept-new`：仅在首次连接新主机时记录指纹，防止主机指纹突变时的中间人风险。

### 2.3 远端 `dobotpc2` 授权状态
文件路径：`/home/dobotpc2/.ssh/authorized_keys`（权限 `600`，`~/.ssh` 目录权限 `700`）
- 已清理此前临时写入的两条 `codex-jetson` 公钥；
- 当前仅保留 `dobot-atom-pc2` 专用公钥一条记录。

---

## 3. 常用操作命令

### 3.1 交互式登录
```bash
ssh dobot-pc2
```

### 3.2 非交互执行单条命令（脚本/自动化用）
```bash
ssh -o BatchMode=yes dobot-pc2 "hostname && nvidia-smi --query-gpu=name,memory.free --format=csv,noheader"
```

### 3.3 文件上传与拉取（SCP）
```bash
# 从 PC2 拉取文件到本机
scp dobot-pc2:/tmp/cam_preview.jpg ./

# 上传本机代码到 PC2
scp ./local_script.py dobot-pc2:~/workspace/
```

### 3.4 端口转发（如后续查看 Web 可视化/视频流）
```bash
ssh -L 8080:127.0.0.1:8080 dobot-pc2
```

---

## 4. 验收检查项

1. **别名直连测试**：`ssh -o BatchMode=yes dobot-pc2 "echo OK"` 返回 `OK`；
2. **旧密钥隔离测试**：使用 `codex_jetson_ed25519` 连接 `dobotpc2@192.168.8.13` 返回 `Permission denied`；
3. **赛场网络要求**：若更换局域网/交换机导致 PC2 IP 变更，仅需修改 `~/.ssh/config` 中 `Host dobot-pc2` 下的 `HostName` 字段即可，所有脚本无需改动。
