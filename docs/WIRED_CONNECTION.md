# 有线连接 S100 板卡（2026-10-31 实测）

> 适用：WHEELTEC S100_diff / RDK X5（Ubuntu 22.04 / 内核 6.1.83）
> 目的：把「网线接上以后怎么登录板卡」写清楚，并说明为什么有时是
> `192.168.1.100`、有时是 `192.168.1.102`，以及怎么固定。
> 本文只写实测到的配置和命令，不依赖记忆。

---

## 0. 一句话

**网线插上后，板卡在 `192.168.1.0/24`；首选地址是 `192.168.1.100`，
但 2026-10-31 实测它被 NetworkManager 切到了 `192.168.1.102`。
先按 §3 确认当前 IP，再 SSH；要固定成 `.100` 按 §5 做一次（需要 sudo 密码）。**

```powershell
# PC 侧（Windows PowerShell）
ssh -i C:\Users\ZSY\.ssh\s100_agv_ed25519 wheeltec@192.168.1.100
# 网页
http://192.168.1.100:8088
```

---

## 1. 拓扑与地址

```text
Windows PC                                    S100 板卡
┌──────────────────────────┐                 ┌────────────────────────────┐
│ 以太网  192.168.1.11/24  │◄── 网线 ───────►│ eth0   192.168.1.100/24    │
│ （不设网关）              │   直连或经路由   │  （静态 profile eth0-static）│
│                          │                 │                            │
│ WLAN 2  192.168.0.182/24 │                 │ wlan0  192.168.100.1/24     │
│  （默认路由/上网）        │                 │  AP: WHEELTEC_CAR_S100_X5   │
│ WLAN    192.168.100.55/24│◄── 2.4G ch6 ───►│  2.4GHz ch6, wpa2           │
└──────────────────────────┘                 │                            │
                                             │ usb0   192.168.128.10/24   │
                                             │  （linkdown，忽略）         │
                                             └────────────────────────────┘
```

| 项目 | 值 | 说明 |
|---|---|---|
| 板卡有线 IP | **192.168.1.100/24**（静态 profile `eth0-static`） | 2026-10-31 实测被切到 `.102`，见 §4 |
| 板卡有线网卡 | `eth0`，1000 Mb/s，`Link detected: yes` | `ethtool eth0` |
| 板卡无线 AP | `wlan0` = `WHEELTEC_CAR_S100_X5`，192.168.100.1/24，2.4G 信道 6，WPA2 | `hostapd -B /etc/hostapd.conf` |
| 板卡 USB 网卡 | `usb0` 192.168.128.10/24，linkdown | 有一条 linkdown 的默认路由，不影响有线 |
| PC 以太网 | `192.168.1.11/24`，**不设网关** | 避免和 WiFi 抢默认路由 |
| PC 到 192.168.1.0/24 | 直连，on-link，`ifMetric=1` | `Get-NetRoute` 可见 |
| PC 默认路由 | 走 WLAN 2（192.168.0.1） | 所以有线只跑板卡流量 |
| 登录用户/端口 | `wheeltec` / 22 | SSH 密钥 `C:\Users\ZSY\.ssh\s100_agv_ed25519` |
| Web | `:8088`（`station-web`） | `ss -lntp` 实测在 0.0.0.0:8088 |

> 现场如果还有路由器（例如 192.168.1.1 的 LAN 口），板卡和 PC 都接路由器也能通，
> 只要两者在同一个 `192.168.1.0/24`。2026-10-31 实测 `192.168.1.1` 有设备响应。

---

## 2. 标准连接步骤

1. 网线一头插板卡 `eth0`（千兆口，靠近散热片那侧的 RJ45），另一头插 PC 以太网口或路由器 LAN。
2. 确认 PC 以太网口是 `192.168.1.11/24`：

   ```powershell
   Get-NetIPConfiguration -InterfaceAlias "以太网"
   # IPv4Address : 192.168.1.11   IPv4DefaultGateway : (空)
   ```

3. 确认板卡在线（当前 IP 用 §3 找）：

   ```powershell
   ping 192.168.1.100      # 或找到的 .102
   ```

4. 登录：

   ```powershell
   ssh -i C:\Users\ZSY\.ssh\s100_agv_ed25519 wheeltec@192.168.1.100
   ```

5. 板卡上自检：

   ```bash
   ip -4 -o addr show eth0          # 应看到 inet 192.168.1.100/24
   ip route | grep 192.168.1
   ethtool eth0 | grep -E 'Speed|Link detected'
   systemctl is-active s100-base s100-localization station-web
   ```

6. 打开网页 `http://192.168.1.100:8088`（或找到的 IP）。

---

## 3. 板卡当前有线 IP 怎么确认

### 3.1 无线还通的时候（最省事）

```powershell
ssh -i C:\Users\ZSY\.ssh\s100_agv_ed25519 wheeltec@192.168.100.1 "ip -4 -o addr show eth0"
# 例：2: eth0    inet 192.168.1.102/24 brd 192.168.1.255 scope global noprefixroute eth0
```

### 3.2 只有网线，不知道 IP

```powershell
# 先看 ARP 表里有没有 .1xx 的板卡
arp -a | Select-String "192.168.1."

# 没有的话扫一遍（1..254，约 10 s）
1..254 | ForEach-Object {
  $p = New-Object System.Net.NetworkInformation.Ping
  if ($p.Send("192.168.1.$_", 120).Status -eq 'Success') { "192.168.1.$_" }
}
```

> 注意：**不要**用同一个 `Ping` 对象并发调用 `SendPingAsync`（会报
> “异步调用已在进行中”）。要么每个地址 new 一个，要么用同步 `Send`。

找到候选后逐个验证是不是板卡：

```powershell
ssh -i C:\Users\ZSY\.ssh\s100_agv_ed25519 -o ConnectTimeout=4 wheeltec@192.168.1.102 hostname
# 返回 wheeltec 就是它
```

### 3.3 仓库自带脚本

```powershell
# 依次探测 192.168.1.100 / .102 / .10x / 192.168.100.1，打印可用的那个
cd C:\Users\ZSY\Desktop\agv开发\S100_AGV
.\scripts\find-board.ps1
```

脚本会输出可直接复制的 `ssh` 命令，以及 `deploy-to-board.ps1 -BoardHost <ip>` 的用法。

---

## 4. 为什么会变成 `192.168.1.102`（根因）

板卡 NetworkManager 里有 **3 个都设了 `autoconnect=yes` 的 eth0 profile**，
而且优先级都是 0：

| profile | 方式 | 地址 | autoconnect | priority |
|---|---|---|---|---|
| `eth0-static` | manual | `192.168.1.100/24` | yes | 0 |
| `Ethernet connection 1` | manual | **`192.168.1.102/24`** | yes | 0 |
| `Ethernet connection 2` | auto (DHCP) | 由 DHCP 决定 | yes | 0 |

规则是：同一个设备有多个可自动连接的 profile 时，NM 选**优先级最高**的；
优先级相同就选**最近一次激活**的那个。`Ethernet connection 1` 最近被激活过，
所以 2026-10-31 网线插上后拿到的是 `.102`，不是文档里写的 `.100`。

实测：

```text
$ nmcli -t -f NAME,DEVICE,STATE connection show --active
Ethernet connection 1:eth0:activated

$ ip -4 -o addr show eth0
2: eth0    inet 192.168.1.102/24 brd 192.168.1.255 scope global noprefixroute eth0

$ nmcli -f connection.id,connection.autoconnect,connection.autoconnect-priority,ipv4.method,ipv4.addresses connection show 'eth0-static'
connection.id:                    eth0-static
connection.autoconnect:           yes
connection.autoconnect-priority:  0
ipv4.method:                      manual
ipv4.addresses:                   192.168.1.100/24
```

> 结论：**不是网线/驱动问题**（`ethtool eth0` 是 1000 Mb/s、Link detected yes），
> 是选择了另一个 profile。

---

## 5. 固定成 `192.168.1.100`（推荐做一次）

以下命令在板卡上执行，**需要 sudo 密码**（`wheeltec` 用户可以
`sudo`，但只有 s100-* 服务是免密的，NetworkManager 不是）。

### 5.1 先备份（可回退）

```bash
backup=~/s100-backups/network-$(date +%Y%m%d-%H%M%S)
mkdir -p "$backup"
sudo cp -a /etc/NetworkManager/system-connections/. "$backup"/
sudo cp -a /etc/hostapd.conf "$backup"/ 2>/dev/null || true
ls -l "$backup"
nmcli -t -f NAME,DEVICE,AUTOCONNECT connection show | tee "$backup/nmcli-connections.txt"
```

### 5.2 设定优先级并停用另外两个

```bash
sudo nmcli connection modify eth0-static connection.autoconnect-priority 100

sudo nmcli connection modify 'Ethernet connection 1' connection.autoconnect no
sudo nmcli connection modify 'Ethernet connection 2' connection.autoconnect no

# 立即生效（会短暂断一下有线，SSH 走无线的不会掉）
sudo nmcli connection up eth0-static
```

### 5.3 验证

```bash
ip -4 -o addr show eth0          # 应为 192.168.1.100/24
ip route | grep 192.168.1
```

PC 侧：

```powershell
ping 192.168.1.100
ssh -i C:\Users\ZSY\.ssh\s100_agv_ed25519 wheeltec@192.168.1.100 "hostname; ip -4 -o addr show eth0"
```

### 5.4 回退

```bash
sudo nmcli connection modify eth0-static connection.autoconnect-priority 0
sudo nmcli connection modify 'Ethernet connection 1' connection.autoconnect yes
sudo nmcli connection up 'Ethernet connection 1'      # 回到 .102
# 或整体还原
sudo cp -a ~/s100-backups/network-<时间戳>/. /etc/NetworkManager/system-connections/
sudo systemctl restart NetworkManager
```

> 断开有线也能恢复：无线 AP `WHEELTEC_CAR_S100_X5` 一直在，
> SSH `192.168.100.1` 仍可进板卡改回来。**改网络前先确认无线还能连。**

---

## 6. 常见问题

| 现象 | 检查 | 处理 |
|---|---|---|
| `ssh 192.168.1.100` 超时，但补丁/部署都正常 | 板卡实际在 `.102` | §3 找 IP，或 §5 固定 |
| 网线插上没反应 | `ethtool eth0` 看 `Link detected` | 换口/换线；S100 只有一个千兆 RJ45 |
| PC 能 ping `192.168.1.1` 但 ping 不到板卡 | 板卡 IP 不是 `.100` | §3 / §5 |
| `ping` 通但 SSH 拒绝 | `ss -lntp | grep :22` | `systemctl status ssh` |
| 网页打不开 | `ss -lntp | grep 8088`、`systemctl is-active station-web` | 重启 station-web |
| 板卡没有默认路由/上不了外网 | `ip route` 里 `usb0` 那条是 `linkdown` | 正常；本项目不需要外网 |
| 有线接上后无线 AP 好像变慢 | 两者共存，DDS 会走其中一张 | 跑任务时建议只用一张网卡；有线优先 |
| MAC 每次都变 | 镜像里有 `/etc/set_mac_address.sh` 随机化 | **不要按 MAC 做白名单/固定 IP 绑定** |
| 出现 `192.168.1.101` | ifupdown 的旧 `dhclient` 租约 | 确认没在用 `Ethernet connection 2`(DHCP) |

---

## 7. 部署脚本怎么用有线地址

`deploy-to-board.ps1` 默认 `-BoardHost 192.168.100.1`（无线）。走有线时显式传：

```powershell
cd C:\Users\ZSY\Desktop\agv开发\S100_AGV
.\scripts\deploy-to-board.ps1 -BoardHost 192.168.1.100 -WebOnly -Build
.\scripts\backup-from-board.ps1 -BoardHost 192.168.1.100 -Force
```

> 有线 1 Gbps 比无线稳，**大文件（web 资源、STL、地图）建议走有线**；
> 之前的 `scp: Broken pipe` 基本都发生在无线链路上。

---

## 8. 2026-10-31 实测记录

| 时间 | 内容 | 结果 |
|---|---|---|
| 16:0x | PC `ipconfig` | 以太网 `192.168.1.11/24`（无网关）；WLAN `192.168.100.55/24` |
| 16:0x | `ping 192.168.1.100` | 失败 |
| 16:0x | `ping 192.168.1.102` | **成功** |
| 16:0x | `ssh wheeltec@192.168.1.102` | 成功，`hostname=wheeltec` |
| 16:0x | `http://192.168.1.102:8088/api/v1/status` | 返回 `state=ESTOP`（当时车辆急停中） |
| 16:0x | 板卡 `ethtool eth0` | `Speed: 1000Mb/s`，`Link detected: yes` |
| 16:0x | 板卡 `nmcli ... connection show --active` | `Ethernet connection 1:eth0:activated` |
| 16:0x | 板卡 `nmcli ... show eth0-static` | manual `192.168.1.100/24`，autoconnect yes，priority 0 |
| 16:0x | 板卡 `ip route` | `192.168.1.0/24 dev eth0 src 192.168.1.102`；`default via 192.168.128.1 dev usb0 ... linkdown` |
| 16:0x | 板卡 → PC | `ping 192.168.1.11` 成功 |
| 16:0x | `iw dev wlan0 info` | AP，SSID `WHEELTEC_CAR_S100_X5`，ch6 (2437MHz) |

---

## 9. 变更记录

| 日期 | 内容 |
|---|---|
| 2026-10-31 | 新建；记录 `.100`/`.102` 双 profile 问题与固定方法 |
