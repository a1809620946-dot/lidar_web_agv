# 开机自启动与板卡时钟

> 结论（2026-10-31 10:20 重启实测）：
> **`station-web` 会开机自启动**；**底盘/雷达/定位等 ROS 单元不会**（设计如此，按需启动）。
> 板卡时钟在本次启动时是 2000-01-01（RTC 里就是 2000），已用 `s100-set-time` 改正并写回 RTC。

---

## 1. 自启动实测

| 项 | 结果 |
|---|---|
| `station-web.service` | `enabled`，`WantedBy=multi-user.target`，`Restart=always` |
| 本次重启 | 开机 `10:20:51` → `station-web` **14 s 后**启动（当时时钟还是 2000，所以时间戳显示 `2000-01-01 08:00:20`） |
| 监听 | `0.0.0.0:8088`（`ss -ltnp` 可见 `station_web`） |
| 从 PC 访问 | `http://192.168.100.1:8088/api/v1/health` → **200**（`{"ok":true,...}`） |
| 页面 | `/` 200（13003 B），工作台脚本正常加载；重启后 `ui_smoke_test` 44/44 |
| 数据 | `~/s100_data` 完好：4 条地图记录，活动图仍是 `site_20261030_1738` r1；模式回 `IDLE`，门控重新上锁（`pose_required=true / pose_confirmed=false`） |
| 无线 AP | `rdk-x5-ap.service` `enabled` + `active`（所以 PC 一连上就能开网页） |

**不会自启动的**（全部 `disabled`，按设计手动或由 profile 拉起）：

```
s100-base / s100-lidar / s100-slam / s100-localization / s100-nav2
s100-camera / s100-aruco / s100-camera-stream
```

也就是说：**上电 → 网页能打开，但「底盘未就绪 / 雷达未就绪」，地图和位姿都没有**，
需要在「系统模块」里启动 base / lidar，再进对应 profile。

### 想让底盘和雷达也随开机启动

```bash
sudo -n systemctl enable s100-base.service s100-lidar.service
```

不建议把 `s100-localization` / `s100-slam` / `s100-nav2` 设成自启动：定位需要人给初始位姿，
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

# 2) 时间对不对
.\scripts\sync-board-time.ps1

# 3) 底盘/雷达
#    工作台「系统模块」启动 base / lidar，或：
ssh -i $HOME\.ssh\s100_agv_ed25519 wheeltec@192.168.100.1 `
  'sudo -n systemctl start s100-base s100-lidar'

# 4) 再按需：建图 → 保存/激活 → 拓扑 → 任务
```
