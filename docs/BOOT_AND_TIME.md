# 开机自启动与板卡时钟

> 结论（2026-10-31 10:20 重启实测，10:35 更新）：
> **`station-web` 会开机自启动**，并且由它自己启动 **底盘 + 雷达**；
> 定位/建图/Nav2 仍按 profile 手动启动（设计如此）。
> 板卡时钟在本次启动时是 2000-01-01（RTC 里就是 2000），已用 `s100-set-time` 改正并写回 RTC。

---

## 1. 自启动实测

| 项 | 结果 |
|---|---|
| `station-web.service` | `enabled`，`WantedBy=multi-user.target`，`Restart=always` |
| 本次重启 | 开机 `10:20:51` → `station-web` **14 s 后**启动（当时时钟还是 2000，所以时间戳显示 `2000-01-01 08:00:20`） |
| 监听 | `0.0.0.0:8088`（`ss -ltnp` 可见 `station_web`） |
| 从 PC 访问 | `http://192.168.100.1:8088/api/v1/health` → **200**（`{"ok":true,...}`） |
| 页面 | `/` 200（13003 B），工作台脚本正常加载；重启后 `ui_smoke_test` 44/44，加 `--robot-cycle` 48/48 |
| 数据 | `~/s100_data` 完好：4 条地图记录，活动图仍是 `site_20261030_1738` r1；模式回 `IDLE`，门控重新上锁（`pose_required=true / pose_confirmed=false`） |
| 无线 AP | `rdk-x5-ap.service` `enabled` + `active`（所以 PC 一连上就能开网页） |

**底盘和雷达：由 Web 服务自己启动（systemd 里仍是 disabled）**

`station_web` 在 HTTP 起来 3 s 后，用工作台同一套 `SystemdGateway` 启动
`s100-base` 和 `s100-lidar`（日志：`[station_web] autostart base: running`）。
这样“用这个 Web 服务开启 ROS 模块”成立：一个地方启停、一个地方看状态，systemd 里不额外
enable，重启也不会出现“没人管的后台进程”。

```bash
# 默认开启（base,lidar）；要关掉或改成只起雷达：
#   在 station-web.service 的 drop-in 里设 STATION_AUTOSTART_MODULES=""
systemctl is-enabled s100-base s100-lidar   # disabled
systemctl is-active  s100-base s100-lidar   # active（由 station-web 拉起）
```

**仍然不自启动的**（`disabled`，按 profile 启动）：

```
s100-slam / s100-localization / s100-nav2
s100-camera / s100-aruco / s100-camera-stream
```

定位类不设自启动是有意的：AMCL 必须等人给初始位姿，SLAM 会覆盖建图会话，
Nav2 会和 TOPOLOGY 抢 `/cmd_vel`。

### 页面上的入口

工作台右上角常驻状态：

- 绿 `底盘/雷达就绪`：两项都 ready；
- 红 `底盘未启动 / 雷达未启动 / 底盘/雷达未启动`：旁边出现 **「启动机器人」** 按钮，
  点一下就走 `POST /api/v1/modules/{base,lidar}/start`（需要 admin）。

### /api/v1/health 现在能看到什么

```json
{"ok": true, "state": "IDLE", "mode": "IDLE",
 "base_available": true, "lidar_available": true,
 "uptime_seconds": 92.8,
 "autostart_modules": ["base", "lidar"],
 "build": "2026-10-31 10:35"}
```

`build` 是 `web/index.html` 的部署时间，能一眼看出板卡跑的是不是最新代码。

### 不要再用 `systemctl enable` 抢这个活

```bash
# 不需要、也不建议：
# sudo systemctl enable s100-base.service s100-lidar.service
```

单元保持 `disabled` 才能保证“只有一个地方管 ROS 模块”。一旦 systemd 也自启动它们，
station-web 重启时会看到 `external` 状态（能识别、不重复启动，但停止按钮会拒绝），
而且“谁起的、谁负责停”就乱了。需要改成别的组合就改 `STATION_AUTOSTART_MODULES`。

同样不建议把 `s100-localization` / `s100-slam` / `s100-nav2` 设成自启动：定位需要人给初始位姿，
SLAM 会覆盖当前建图会话，Nav2 会和 TOPOLOGY 抢 `/cmd_vel`。定位类仍然按 profile 手动起。

---

## 2. 板卡时钟

### 现象

本次开机系统时间是 **2000-01-01 08:00**，RTC 也是 2000：

```
[   13.609515] hpu3501-rtc hpu3501-rtc.1.auto: registered as rtc0
[   13.610282] hpu3501-rtc hpu3501-rtc.1.auto: setting system clock to 2000-01-01T00:00:19 UTC
```

影响：日志/任务/地图时间的日期全变 2000；`ORDER BY created_at` 会让新任务排到旧记录后面；
如果之后有人把时间跳到正确值，TF/AMCL 的时间戳会整体跳变（`extrapolation`、`Message Filter dropping`）。

### 为什么没有自动恢复

- `chrony` 在跑，但板卡是隔离 AP（无外网），没有可用 NTP 源。
- `restore-time.service`（`/home/wheeltec/sync_time.sh`，从 `/var/lib/last-time` 恢复）
  **本次启动没有执行**：`ExecMainStartTimestamp` 还停在 2025-06-04，说明这个单元只在很久以前手工跑过一次。
  它的脚本里还有 `sudo date -s`（服务本身已是 root，多此一举）。
- `/var/lib/last-time` 有值（昨天 17:59 的 epoch），`save-time-periodic.timer` 每 30 分钟写一次。

### 现在怎么处理

已执行（并写回 RTC）：

```powershell
.\scripts\sync-board-time.ps1          # 用 PC 时间设置板卡时间，假 RTC 一起写
```

板卡白名单里只有这一条可用：`sudo -n /usr/local/sbin/s100-set-time <epoch>`
（它会 `date -u -s`、`hwclock --systohc --utc`、记 `/var/lib/s100-time-sync/`）。

验证：`/sys/class/rtc/rtc0/date` = `2026-10-31`，`date` 与 PC 一致；
RTC 现在保存的是正确时间，**下次开机应该直接是准的**。

> 如果断电久了以后又变回 2000：说明 RTC 纽扣电池失效，开机后跑一次
> `scripts\sync-board-time.ps1` 即可；`restore-time.service` 不生效的问题需要 root 修
> （把脚本里的 `sudo` 去掉并确认它在 boot 时被拉起）。

---

## 3. 开机后建议的检查顺序

```powershell
# 1) 网页在不在（不用等底盘）
curl.exe -s -o NUL -w "%{http_code}`n" http://192.168.100.1:8088/api/v1/health

# 2) 一屏看全（纯 HTML，手机也能开）
start http://192.168.100.1:8088/status

# 3) 时间对不对（RTC 现在是对的，这一步是保险）
.\scripts\sync-board-time.ps1

# 4) 底盘/雷达：station-web 已经在开机 3 s 后自己拉起来了，正常不用管。
#    只有 /status 显示"未就绪"且等了 20 s 还没起来时才需要：
#    点工作台右上角「启动机器人」，或
ssh -i $HOME\.ssh\s100_agv_ed25519 wheeltec@192.168.100.1 `
  'sudo -n systemctl start s100-base s100-lidar'

# 5) 再按需：建图 → 保存/激活 → 拓扑定位 → 任务
```

---

## 4. 打不开时先看这一页

浏览器打开 **`http://192.168.100.1:8088/status`**（纯 HTML，不需要 JavaScript，
手机/老浏览器也能看）：服务时间、运行时长、部署版本、模式、底盘/雷达、地图/AMCL、
活动地图、定位门控、`/cmd_vel` 发布者、自动启动模块、最近一条控制器消息。

完整工作台是 `http://192.168.100.1:8088/`（注意要带 **:8088**）。

排查顺序：

| 现象 | 看什么 |
|---|---|
| 浏览器报"无法访问" | PC 有没有连上 `wheeltec` 的 AP（`ipconfig` 拿到 192.168.100.x）；板卡上 `systemctl is-active station-web rdk-x5-ap` |
| `/status` 能开但工作台空白 | 硬刷新（Ctrl+F5）。静态资源版本 `?v=20261031-1`；`/api/v1/health` 里的 `build` 能确认板卡跑的是哪次部署 |
| `/status` 里底盘/雷达"未就绪" | 等 10-20 s（自启动在 3 s 后开始），或点页面右上角「启动机器人」 |
| `/status` 里"定位门控 待重新定位" | 正常：切图或重启 localization 后必须重新给初始位姿 |

命令行等价检查：

```powershell
curl.exe -s http://192.168.100.1:8088/api/v1/health
```