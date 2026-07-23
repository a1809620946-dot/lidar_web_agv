# S100 AGV

S100 AGV 自研上位机与到站控制项目。仓库保存板卡侧 ROS 2 源码、Web 控制页面、部署配置和 PC 运维工具。

## 仓库定位

- 本仓库是项目源码的唯一可信来源。
- RDK X5 板卡是部署和运行环境，不直接作为版本历史保存位置。
- `board/` 来自 2026-07-23 对板卡在线源码的完整快照。
- 原始日期归档保留在 `桌面\agv开发\S100_AGV_源码_2026-07-23`，不再继续修改。

## 目录

```text
board/                  板卡 ROS 2 源码
  simple_follower_ros2/ 到站、ArUco 与 Web 控制包
  wheeltec_robot_nav2/  WHEELTEC NAV2 包及 NAV-only 启动文件
deployment/             systemd、sudoers 和时间同步配置
pc/                     PC 诊断与时间同步工具
config/                 RViz 配置
docs/                   当前状态、部署和历史记录
scripts/                板卡备份与部署脚本
archive/                建仓前的板卡历史副本，不参与部署
```

## 环境

```text
Board:  RDK X5 / Ubuntu / ROS 2 Humble
Host:   192.168.100.1
User:   wheeltec
Web:    http://192.168.100.1:8088
Key:    C:\Users\ZSY\.ssh\s100_agv_ed25519
```

仓库不保存密码、Wi-Fi 密钥或 SSH 私钥。

PC 校时任务由 `C:\Users\ZSY\Documents\RDKX5-TimeSync\run-rdkx5-time.vbs` 静默运行，避免每五分钟创建控制台窗口。

## 常用操作

查看改动：

```powershell
git status
git diff
```

从板卡重新抓取源码并查看差异：

```powershell
.\scripts\backup-from-board.ps1
git diff
```

部署当前仓库源码到板卡：

```powershell
.\scripts\deploy-to-board.ps1
```

部署并编译两个 ROS 包：

```powershell
.\scripts\deploy-to-board.ps1 -Build
```

部署脚本会先在板卡 `~/s100-backups/` 创建时间戳备份，默认不会启动或重启 NAV、相机、雷达及底盘节点。

## 板卡路径

```text
/home/wheeltec/wheeltec_ros2/src/simple_follower_ros2/
/home/wheeltec/wheeltec_ros2/src/wheeltec_robot_nav2/
```

详细流程见 [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md) 和 [docs/CURRENT_STATE.md](docs/CURRENT_STATE.md)。下一阶段雷达与相机方案见 [传感器可视化交接](docs/HANDOFF_2026-07-23_SENSOR_VISUALIZATION.md)。
