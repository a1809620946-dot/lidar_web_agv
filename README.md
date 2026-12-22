# S100 AGV

> **本分支以 11 号车正式站控 `impl-580aba6d3dd99e7e` 为最新基线。** 已从车上回收并校验 113 个运行文件。包含 Astra Pro 测距适配、交接角微调、视觉末端复核和倒车零速恢复。现场调试阶段暂停，版本依据与已知问题见[基线记录](baselines/ZSY11-580aba6d3dd99e7e/README.md)。从[项目复盘与 AMR 学习手册](docs/134_AMR项目复盘/README.md)可查看真实任务、技术演进、源码练习和面试准备。

102 板的[定位健康度与 TF 配对版本](baselines/2026-12-14/README.md)和[黑框边线拟合版本](baselines/2026-12-12/README.md)保留各自的配置与验证范围。下文早期部署记录按当时版本阅读。

S100 AGV 是面向 WHEELTEC S100 差速车的 ROS 2 到站控制与轻量 Web 上位机项目。项目在 RDK X5 板卡上运行，通过 PC 或手机浏览器提供模块管理、A/B/C 到站任务、ArUco 视觉精停、运行状态与日志，以及接近 RViz 使用体验的 3D 地图、车辆模型、激光点和 AMCL 位姿展示。

> 当前仓库是本项目自研代码、项目级 ROS 配置、Web 页面、3D 资源、部署配置和 PC 运维工具的唯一可信来源，但不是 RDK X5 的完整系统镜像。底盘、相机、雷达驱动和部分 WHEELTEC/ROS 依赖必须已经安装在目标板卡上。

## 项目边界

仓库已包含：

- `simple_follower_ros2`：到站状态机、NAV2 Action 客户端、ArUco 精停、Web 后端、Web 前端和 3D 可视化。
- `wheeltec_nav2` 源码目录：S100 NAV2 参数、地图、RViz 配置和 `wheeltec_nav2_only.launch.py`。
- `aruco_ros-humble-devel` 完整源码，包括 `aruco`、`aruco_msgs`、`aruco_ros` 和黑框边线拟合角点版本。
- `deployment/board102` 保存 102 板底盘配置、udev 规则、systemd 单元及逐层覆盖配置。当前生效路径见基线说明。
- systemd 与 sudoers 配置：Web、底盘、雷达、相机独立管理。
- PC 工具：DDS 诊断、板卡校时、备份与部署脚本。
- 当前 Web 展示所需的 S100 URDF/STL 副本和 WHEELTEC 栅格地图。
- 项目状态、部署、3D 可视化、审计和历史技术文档。

仓库不包含：

- Ubuntu/RDK X5 系统镜像、ROS 2 Humble/Nav2 系统安装。
- 厂商完整工作区及 `turn_on_wheeltec_robot`、雷达驱动、`nav2_waypoint_cycle` 等依赖的完整源码。
- 完整 `wheeltec_robot_urdf` ROS 包；Web 目录只保存渲染需要的模型副本。
- 板卡的完整系统权限状态、NetworkManager/AP 当前状态和 Windows 计划任务实体。
- 密码、Wi-Fi 密钥、SSH 私钥、运行日志、相机抓帧、ROS 构建产物及未经批准公开的现场地图。

因此，本仓库可以代表当前项目的主要开发工作量和可维护交付物，但不能单独把一块裸板恢复成可运行整车。

## 当前能力与状态

| 能力 | 源码状态 | 运行说明 |
|---|---|---|
| Web 到站控制 | 已包含 | A/B/C 粗导航、直接精停、取消、软件停止请求与复位。 |
| 精确停靠调试窗口 | 11-02 已部署并静态验收 | 真实相机预览、17 项参数保存与检测器生效、独立低速前进入口；见 [精停调试说明](docs/DOCKING_DEBUG.md)。实体标签与实车对接精度待现场测试，倒车回 n3 未接入。 |
| 模块管理 | 已包含 | 底盘、雷达、相机由独立 systemd 服务管理；**底盘/雷达由 Web 服务在开机 3 s 后自启**（单元仍 disabled），页面右上角可一键启动。 |
| NAV-only | 已包含 | 避免 Web 已启动硬件后，NAV 再次启动底盘和雷达。 |
| Web 3D 可视化 | 已包含 | 地图、依据 URDF 变换配置的 S100 STL 模型、最多 560 个雷达点、AMCL 位姿、跟随和地图视角。 |
| Web 手动驾驶 | 已包含 | 单客户端、低速、死人开关、300 ms 看门狗；只允许底盘在线且 NAV2 停止时使用。 |
| 网页建图 | 已包含 | SLAM → 实时 PNG 地图 → 保存候选图（r1/r2…）→ 下载 → 激活替换；见 `docs/WEB_MAPPING.md`。 |
| 开机自检 | 已包含 | `GET /status` 纯 HTML 自检页；`/api/v1/health` 带 `build`/`uptime`/模块就绪。 |
| 模式与 profile | 已包含 | IDLE/MAPPING/LOCALIZATION/TOPOLOGY/LEGACY_NAV；SLAM、localization-only、可选 Nav2 独立 systemd 单元。 |
| 角色与认证 | 已包含 | viewer/operator/admin、HttpOnly 会话、CSRF/Origin/Host 校验；配置文件不进 Git。 |
| 统一数据与地图 | 已包含 | `s100_data` SQLite、地图 revision、图 revision、不可变任务快照、导入/导出/备份。 |
| 拓扑与任务 | 已包含 | 有向图校验、双向连线（自动接续/一次双向/拖拽/补反向边）、Dijkstra、路线预览、occupancy 走廊/旋转净空校验、WaypointPilot 任务快照。 |
| 诊断与相机 | 已包含 | 事件、资源、导出；独立低码率 MJPEG 服务，不阻塞控制入口。 |
| PC 校时与 DDS 诊断 | 已包含 | `scripts/sync-board-time.ps1`（走板卡白名单）；RTC 已写入正确时间。 |
| 整车安全与极端场景验收 | 未完成 | 实车运动（旋转/直行/逐点/障碍暂停/取消/急停/精停）仍需现场授权。 |

P0–P4 代码已在仓库实现并完成离线测试；**2026-10-30/31 已在板卡上完成 colcon build、
systemd 实装、静止与浏览器端到端验收**（网页建图、拓扑对齐、任务启动门控、开机自启），
详见 [P1–P4 工作台实现说明](docs/P1_P4_WORKBENCH.md) 与 [开机自启动与板卡时钟](docs/BOOT_AND_TIME.md)。
**仍未做的是实车运动验收**（旋转/直行/逐点/障碍暂停/取消/急停/精停），需现场另行授权；
软件急停依然不能替代车辆实体急停。详见 [稳定性与安全审计](docs/S100_AGV_AUDIT_2026-07-25.md)。

## 系统架构

```text
PC / 手机浏览器
  |-- HTTP REST: 任务、停止请求、模块控制、日志
  |-- WS /ws/status: 车辆与任务状态
  `-- WS /ws/visual: 有界 scan + AMCL pose
          |
          v
station-web.service
  `-- station_web.py（ROS 线程 + 组合根）
        |-- web_backend: aiohttp / CommandBus / revisioned SharedStatus
        |-- web_backend: SystemdGateway（固定白名单、可注入 runner）
        |-- /navigate_to_pose (Nav2 Action)
        |-- /cmd_vel (视觉精停和软件零速请求)
        |-- /aruco_single/marker
        |-- /scan (BEST_EFFORT, depth 1)
        `-- /amcl_pose (BEST_EFFORT, depth 1)
          |
          v
ROS 2 / DDS
  |-- s100-base.service: 底盘、里程计、TF
  |-- s100-lidar.service: 激光雷达 /scan
  |-- s100-camera.service: Astra 相机
  |-- s100-aruco.service: 可选、独立的 ArUco 精停检测
  `-- 手工启动的 NAV2 + AMCL
```

HTTP/WebSocket 线程只向有界 `CommandBus` 投递命令，只有 ROS spin 线程修改
`StationController`。普通命令按 tick 限量消费，cancel/estop/reset 走独立
高优先级通道。`SharedStatus` 只在业务字段变化时递增 revision，WebSocket 状态
推送不再因为 `server_time` 持续刷新。旧 ArUco 由可选的 `s100-aruco.service` 管理；
新精停调试页也可显式启动一个无特权检测子进程，拒绝与已有检测器重复启动。
检测器退出仅更新状态，不终止 Web 服务；新调试路径详见 `docs/DOCKING_DEBUG.md`（11-02 已静态验收）。

Web 不是通用 ROS 网关，也不引入 rosbridge 或 Foxglove Bridge。地图解析、STL 加载、坐标投影和 WebGL 渲染都在浏览器执行；板卡只保留最新一帧数据并限流发送，避免可视化挤占 ROS/DDS 资源。

## 目录结构

```text
S100_AGV/
|-- board/
|   |-- aruco_ros-humble-devel/    ArUco 检测库、消息和 ROS 节点，角点采用 LINES
|   |-- simple_follower_ros2/       到站、精停、Web 与 3D 可视化
|   `-- wheeltec_robot_nav2/        ROS 包名 wheeltec_nav2，含 NAV2 参数和地图
|-- config/                         PC/RViz 配置
|-- deployment/
|   |-- systemd/                    Web、底盘、雷达、相机、ArUco 服务及 sudoers
|   `-- time-sync/                  板卡校时配置
|-- pc/
|   |-- diagnostics/                DDS/抓包及遗留远程操作工具，使用前审查
|   `-- time-sync/                  Windows 校时脚本
|-- scripts/                        部署与板卡源码回收脚本
|-- docs/                           操作、设计、审计和历史文档
`-- archive/                        建仓前历史副本，不参与部署
```

## 快速上手

以下步骤面向已经安装 WHEELTEC SDK 的现有 RDK X5 板卡。全新裸板不能直接使用部署脚本，请先阅读“全新板卡恢复边界”。

### 0. 安全前提

在任何部署、服务操作或实车验证前：

1. 保证车辆静止，现场人员可立即操作实体急停。
2. 确认当前没有活动导航目标，基础验收阶段不要发送 `/cmd_vel` 或到站任务。
3. 不在 Web 已管理底盘和雷达时启动厂商全量 `wheeltec_nav2.launch.py`。
4. 部署过程不应自动启动或重启底盘、雷达、相机和 NAV。

### 1. PC 准备与克隆

PC 需要 Git、PowerShell 5.1 或更高版本、OpenSSH Client，以及可以登录板卡的 SSH 密钥。

```powershell
git clone --branch release/board102-20261212 https://github.com/a1809620946-dot/lidar_web_agv.git S100_AGV
cd .\S100_AGV
git status
```

默认环境：

```text
板卡: RDK X5 / Ubuntu 22.04 / ROS 2 Humble / ARM64
地址: 192.168.100.1
用户: wheeltec
工作区: /home/wheeltec/wheeltec_ros2
Web: http://192.168.100.1:8088
维护密钥: $HOME\.ssh\s100_agv_ed25519
```

先检查网络和 SSH，不要在命令中写入密码：

```powershell
Test-NetConnection 192.168.100.1 -Port 22
ssh -i "$HOME\.ssh\s100_agv_ed25519" -o BatchMode=yes wheeltec@192.168.100.1 "hostname"
```

### 2. 板卡依赖预检

在板卡终端执行：

```bash
source /opt/ros/humble/setup.bash
source ~/wheeltec_ros2/install/setup.bash

python3 -c "import aiohttp, numpy, yaml, rclpy; print('python deps ok')"
ros2 pkg prefix turn_on_wheeltec_robot
ros2 pkg prefix nav2_bringup
ros2 pkg prefix nav2_waypoint_cycle
ros2 pkg prefix aruco_ros
```

还要确认厂商启动文件存在：

```bash
ros2 pkg prefix turn_on_wheeltec_robot
test -f "$(ros2 pkg prefix turn_on_wheeltec_robot)/share/turn_on_wheeltec_robot/launch/turn_on_wheeltec_robot.launch.py"
test -f "$(ros2 pkg prefix turn_on_wheeltec_robot)/share/turn_on_wheeltec_robot/launch/wheeltec_lidar.launch.py"
test -f "$(ros2 pkg prefix turn_on_wheeltec_robot)/share/turn_on_wheeltec_robot/launch/wheeltec_camera.launch.py"
```

所有 ROS 进程必须使用一致的 `ROS_DOMAIN_ID` 和 RMW 实现。当前 systemd 单元未显式设置这两个变量，默认通常是 domain 0；若现场使用自定义值，应统一写入所有相关服务环境，而不是只改一个终端。

### 3. 部署项目源码

部署脚本适用于板卡上已经存在以下两个目录的增量升级：

```text
/home/wheeltec/wheeltec_ros2/src/simple_follower_ros2/
/home/wheeltec/wheeltec_ros2/src/wheeltec_robot_nav2/
```

从 PC 仓库根目录执行：

```powershell
.\scripts\deploy-to-board.ps1
```

脚本会先把板卡现有两个包归档到 `~/s100-backups/source-<timestamp>.tar.gz`，然后使用 `scp -r` 合并复制源码。它不会安装依赖、部署 systemd 配置、删除板卡残留旧文件或重启任何服务。

只部署 Web/到站包并定向编译时使用：

```powershell
.\scripts\deploy-to-board.ps1 -WebOnly -Build
```

不加 `-WebOnly` 时会部署两个源码目录，并按真实 ROS 包名 `simple_follower_ros2 wheeltec_nav2` 编译。

编译后确认入口存在：

```bash
source /opt/ros/humble/setup.bash
source ~/wheeltec_ros2/install/setup.bash
ros2 pkg executables simple_follower_ros2 | grep station_web
ros2 pkg prefix wheeltec_nav2
```

### 4. 首次安装 systemd 与 sudoers

`deploy-to-board.ps1` 不复制 `deployment/`。首次安装或这些文件有修改时，先从 PC 上传：

```powershell
$Key = "$HOME\.ssh\s100_agv_ed25519"
$Target = "wheeltec@192.168.100.1"
ssh -i $Key $Target "mkdir -p /tmp/s100-systemd"
scp -i $Key .\deployment\systemd\*.service "${Target}:/tmp/s100-systemd/"
scp -i $Key .\deployment\systemd\s100-module-control "${Target}:/tmp/s100-systemd/"
```

再在板卡执行：

```bash
set -euo pipefail

stamp="$(date +%Y%m%d-%H%M%S)"
backup_dir="/var/backups/s100-system-config/$stamp"
sudo install -d -o root -g root -m 0700 "$backup_dir"
for file in \
  /etc/systemd/system/station-web.service \
  /etc/systemd/system/s100-base.service \
  /etc/systemd/system/s100-lidar.service \
  /etc/systemd/system/s100-camera.service \
  /etc/systemd/system/s100-aruco.service \
  /etc/systemd/system/s100-localization.service \
  /etc/systemd/system/s100-slam.service \
  /etc/systemd/system/s100-nav2.service \
  /etc/systemd/system/s100-camera-stream.service \
  /etc/sudoers.d/s100-module-control; do
  if [ -e "$file" ]; then
    sudo cp -a "$file" "$backup_dir/"
  fi
done

sudo visudo -cf /tmp/s100-systemd/s100-module-control
sudo systemd-analyze verify \
  /tmp/s100-systemd/station-web.service \
  /tmp/s100-systemd/s100-base.service \
  /tmp/s100-systemd/s100-lidar.service \
  /tmp/s100-systemd/s100-camera.service \
  /tmp/s100-systemd/s100-aruco.service \
  /tmp/s100-systemd/s100-localization.service \
  /tmp/s100-systemd/s100-slam.service \
  /tmp/s100-systemd/s100-nav2.service \
  /tmp/s100-systemd/s100-camera-stream.service

sudo install -o root -g root -m 0644 \
  /tmp/s100-systemd/station-web.service \
  /tmp/s100-systemd/s100-base.service \
  /tmp/s100-systemd/s100-lidar.service \
  /tmp/s100-systemd/s100-camera.service \
  /tmp/s100-systemd/s100-aruco.service \
  /tmp/s100-systemd/s100-localization.service \
  /tmp/s100-systemd/s100-slam.service \
  /tmp/s100-systemd/s100-nav2.service \
  /tmp/s100-systemd/s100-camera-stream.service \
  /etc/systemd/system/

sudo install -o root -g root -m 0440 \
  /tmp/s100-systemd/s100-module-control \
  /etc/sudoers.d/s100-module-control

sudo visudo -cf /etc/sudoers.d/s100-module-control
sudo systemd-analyze verify \
  /etc/systemd/system/station-web.service \
  /etc/systemd/system/s100-base.service \
  /etc/systemd/system/s100-lidar.service \
  /etc/systemd/system/s100-camera.service \
  /etc/systemd/system/s100-aruco.service \
  /etc/systemd/system/s100-localization.service \
  /etc/systemd/system/s100-slam.service \
  /etc/systemd/system/s100-nav2.service \
  /etc/systemd/system/s100-camera-stream.service
sudo systemctl daemon-reload
sudo systemctl disable \
  s100-base.service s100-lidar.service s100-camera.service s100-aruco.service \
  s100-localization.service s100-slam.service s100-nav2.service \
  s100-camera-stream.service
sudo systemctl enable station-web.service
```

只启用 `station-web.service`。上述 `disable` 没有使用 `--now`，只移除底盘、雷达、相机、ArUco、profile 和视频服务的开机启动链接，不会停止当前正在运行的进程；这些模块后续由操作者确认现场安全后按需启动。**ArUco 不再由 `station_web.py` 启动或监控**：需要视觉精停时，先启动相机，再执行 `sudo systemctl start s100-aruco.service`（或 `ros2 run simple_follower_ros2 aruco_service`）。ArUco 启动失败或崩溃只会影响精停就绪状态，不会拖垮 Web 控制入口；未运行时精停接口返回 `409`。profile 单元和视频服务同样按需启动，Web 只通过固定白名单或 readiness 观察它们。

### 5. 启动 Web 并做静态验收

确保车辆静止后，在板卡执行：

```bash
sudo systemctl restart station-web.service
systemctl status station-web.service --no-pager
journalctl -u station-web.service -n 100 --no-pager
curl -fsS http://127.0.0.1:8088/api/health
ss -ltn | grep ':8088'
```

PC 或手机接入板卡受信任 AP 后打开：

```text
http://192.168.100.1:8088
```

当前 Web 监听 `0.0.0.0` 且没有登录、令牌、Origin 或 CSRF 防护，只能部署在受信任隔离网络中，不能直接暴露到公网或不受控公司网络。

### 6. 启动底盘、雷达与 NAV2

1. 在 Web 模块区启动 `base` 和 `lidar`。如果要让 A/B/C 完成完整的粗导航加视觉精停，`camera` 必须在粗导航成功前已经就绪；只观察地图/NAV 时可保持关闭。需要精停时再单独执行 `sudo systemctl start s100-aruco.service`（或 `ros2 run simple_follower_ros2 aruco_service`），`station-web` 不会再代为启动；精停结束后应停止 ArUco 和相机以降低图像负载。
2. 等待模块显示 `running` 且 `ready`。
3. 在板卡验证雷达和 TF：

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/wheeltec_ros2/install/setup.bash
   ros2 topic info /scan
   ros2 run tf2_ros tf2_echo odom_combined base_footprint
   ```

4. 在单独终端手工启动 NAV-only：

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/wheeltec_ros2/install/setup.bash
   ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py
   ```

5. 在连接同一车辆网络、安装 ROS 2 Humble/RViz 的 PC、虚拟机或板卡上，使用与板卡一致的 `ROS_DOMAIN_ID` 和 RMW。加载仓库配置启动 RViz，并确认它能看到 `/scan`：

   ```bash
   source /opt/ros/humble/setup.bash
   rviz2 -d <S100_AGV仓库路径>/config/wheeltec.rviz
   ```

6. 将 RViz Fixed Frame 设置为 `map`，用 `2D Pose Estimate` 人工设置初始位姿。当前 AMCL 参数为 `set_initial_pose: False`，NAV-only 不会自动完成这一步。
7. 确认定位链路后，才允许发起到站任务：

   ```bash
   ros2 topic echo /amcl_pose --once
   ros2 run tf2_ros tf2_echo map odom_combined
   ```

`wheeltec_nav2_only.launch.py` 只启动 NAV2 bringup、IMU 处理和 waypoint 节点，不启动底盘与雷达。若运行厂商全量 `wheeltec_nav2.launch.py`，会再次启动硬件节点，可能造成设备重复占用、TF 冲突和 DDS 压力。

### 7. Web 3D 验收

打开 Web 页面后应看到：

- 与 NAV2 使用同一分辨率和原点的 PGM 地图。
- 依据板卡 URDF 变换手工配置的 S100 STL 车辆模型；URDF 文件保留用于追溯，前端不会直接解析 URDF。
- `/scan` 的抽样雷达点，最多 360 点、最多 10 Hz。
- `/amcl_pose` 驱动的车辆位置和朝向。
- 默认第三人称跟随视角、地图俯视视角、左键旋转和滚轮缩放。
- visual WebSocket 保持连接时，位姿短暂过期会保留最后有效位置并显示“待更新”，不把缺失数据当作原点。

至少同时对照 RViz 检查地图原点、车辆朝向和雷达安装偏移。关闭页面、暂停可视化或切到后台后，`/ws/visual` 应断开；ROS 订阅和消息反序列化仍存在，但回调会跳过抽样、数值转换与缓存更新，不再发送可视化帧。

当前连接断开回调不会立即清空旧点或把“实时”改成离线，旧画面会保留到重连后的下一帧；操作时必须结合页面连接状态和 ROS 数据判断，不能只看旧点云。

### 8. Web 手动驾驶

手动驾驶默认采用低速实车输出：线速度 `0.10 m/s`，角速度 `0.35 rad/s`。只有同时满足以下条件时，服务端才允许浏览器取得控制权：

- 底盘已启动且 `/odom` 有发布者。
- NAV2 action server 未运行。
- 到站控制器处于 `IDLE` 或 `DOCKED`。
- 急停未锁定。
- 没有其他浏览器持有手动控制租约。

打开三维视图旁的“手动驾驶”，确认状态标识为“实车控制 · 速度已启用”。键盘必须持续按住 `Space`，再使用 `W/A/S/D`；触控方向键本身是持续按压式安全键。松键、失焦、隐藏页面、断网、协议错误或 300 ms 心跳超时都会释放租约并发送有限个零速停止帧。

手动控制期间，页面和后端会拒绝新导航、直接精停和模块启停操作。当前板卡没有 `twist_mux`，因此手动驾驶采用更保守的运行约束：NAV2 只要处于运行状态就不能进入手动模式，手动模式期间也不要从 RViz、SSH 或其他程序启动 NAV2 或发布 `/cmd_vel`。

实车输出必须显式开启。当前板卡部署使用用户级配置 `~/.config/s100/teleop.json`，仓库模板位于 `deployment/teleop/teleop.json`：

```json
{
  "output": "enabled",
  "linear_speed": 0.1,
  "angular_speed": 0.35
}
```

正式重装 systemd 单元时也可使用环境变量；环境变量优先于用户配置。删除用户配置并移除环境变量，或把输出改为 `disabled` 后，页面仍可验证交互，但不会产生速度输出：

```ini
Environment=STATION_TELEOP_OUTPUT=enabled
Environment=STATION_TELEOP_LINEAR_SPEED=0.10
Environment=STATION_TELEOP_ANGULAR_SPEED=0.35
```

## 地图与模型替换

可视化清单位于：

```text
board/simple_follower_ros2/simple_follower_ros2/web/assets/visualization.json
```

更换地图时，NAV2 的 `<map>.yaml` 必须引用对应的 `<map>.pgm`，并将 YAML 中的 `resolution` 和 origin x/y 同步写入 `visualization.json`；PGM 图像本身不包含这些地图元数据。更换模型时，需要保留 URDF，并把每个 STL 相对 `base_footprint` 的累计位置/旋转以及 Web 支持的雷达偏移写入清单。

当前渲染器只正确支持地图 YAML 的零旋转原点：`origin: [x, y, 0]`；第三项没有按 yaw 旋转地图。`laser.offset` 也只支持三轴平移，不包含雷达安装旋转。新地图如果改变了地图坐标系或站点位置，还必须更新并实地复核 `station_demo.py` 中的 `STATIONS`，否则 A/B/C 会继续发送旧地图坐标。

Web 地图解析器目前只支持二进制 PGM `P5` 且 `maxval=255`，对异常头部和截断数据的校验有限。导入前应转换成该格式，并在浏览器和 RViz 中核对尺寸、方向与边界。

清单中的模型是 Web 显示插件。替换它不会修改板卡真实机器人描述、TF、Nav2 footprint/运动学或底盘驱动；若更换真实车型，这些运行配置必须在对应厂商包中另行更新和验证。

当前 `setup.py` 只打包 `web/assets/*.pgm`、`web/assets/*.json` 和 `web/assets/s100/*`。直接替换现有路径可正常随包安装；如果新增 `assets/maps/`、`assets/models/<name>/` 等嵌套目录，必须同步扩展 `package_data` 后重新编译，否则非 symlink 安装可能缺少资源。当前可执行步骤以 [项目总技术文档](docs/PROJECT_TECHNICAL_GUIDE.md) 为准；[2026-07-23 Web 3D 指南](docs/WEB_3D_VISUALIZATION.md) 用于了解设计背景，其中嵌套资源目录和地图 yaw 的描述受本节限制。

## 常用 API

| 方法与路径 | 用途 |
|---|---|
| `GET /api/health` | Web 服务健康检查。 |
| `GET /api/status` | 任务、定位依赖、视觉与停止状态。 |
| `POST /api/tasks` | 创建 A/B/C 站点任务，请求体示例 `{"station":"a"}`。 |
| `POST /api/tasks/fine` | 跳过粗导航，直接进入视觉精停。 |
| `POST /api/tasks/cancel` | 取消当前任务。 |
| `POST /api/emergency-stop` | 发出软件停止请求。 |
| `POST /api/emergency-stop/reset` | 复位软件停止状态。 |
| `GET /api/modules` | 查询 base/lidar/camera 状态。 |
| `POST /api/modules/{name}/{action}` | 对单个模块执行 start/stop/restart。 |
| `POST /api/modules/all/{action}` | 按顺序启动或反序停止全部模块。 |
| `GET /api/modules/{name}/logs` | 获取最多 300 行、64 KiB 的服务日志。 |
| `WS /ws/status` | 状态变化推送。 |
| `WS /ws/visual` | 有界的雷达与 AMCL 位姿帧。 |
| `WS /ws/map` | 建图模式下的最新 `/map` 栅格（单客户端、仅订阅时更新）。 |
| `WS /ws/teleop` | 单客户端、带看门狗和限流的手动驾驶协议。 |
| `POST /api/v1/auth/login` | 登录并签发 HttpOnly 会话；配置启用时必需。 |
| `GET /api/v1/auth/session` | 当前用户、角色和 CSRF token。 |
| `GET/POST /api/v1/maps` | 地图列表 / multipart 上传候选地图。 |
| `POST /api/v1/maps/{id}/{revision}/activate` | 激活地图并使旧定位失效。 |
| `GET/PUT /api/v1/graph` | 读取/保存当前活动地图的整图，PUT 必须带 `base_graph_revision`。 |
| `POST /api/v1/routes/plan` | 编译并预览 A→B 路线；几何不安全时只返回预览标记。 |
| `GET/POST /api/v1/missions` | 任务列表 / 创建并投递任务快照。 |
| `POST /api/v1/missions/{id}/cancel` | 取消任务。 |
| `POST /api/v1/localization/initial-pose` | 绑定活动地图/revision 的新初始位姿。 |
| `GET /api/v1/profiles` | MAPPING/LOCALIZATION/TOPOLOGY/LEGACY_NAV profile 状态。 |
| `POST /api/v1/profiles/{profile}/start` 或 `/stop` | 走固定 systemd 白名单切换 profile。 |
| `GET /api/v1/events` | 事件查询。 |
| `GET /api/v1/diagnostics` | 资源、模式、控制权状态。 |
| `GET /api/v1/export`、`POST /api/v1/backup` | 导出数据快照 / 生成备份归档。 |

兼容旧接口 `/api/*` 仍保留。启用认证后，除 `/api/v1/auth/login`、`/api/health` 和静态资源外均需要会话；修改请求还需要 `X-CSRF-Token` 和受信任的 `Origin`。不再有“无认证开放 API”的默认假设。

## P1–P4 工作台、模式与现场数据

### 认证与角色

认证配置是板卡本地文件，不进入 Git。生成或更新管理员：

```bash
source /opt/ros/humble/setup.bash
source ~/wheeltec_ros2/install/setup.bash
python -m simple_follower_ros2.auth_tool set-user admin admin
# 或安装后使用：auth_tool set-user admin admin
```

默认路径是 `~/.config/s100/auth.json`，权限 0600；可用 `STATION_AUTH_FILE` 指定。没有配置文件时 `STATION_AUTH_MODE` 默认为 `disabled`，`/api/v1/health` 会显示 `auth_enabled:false`。要强制登录，在 `station-web.service` 添加：

```ini
Environment=STATION_AUTH_MODE=required
```

角色：`viewer` 只读和软件急停；`operator` 可操作任务、拓扑、初始定位和手动驾驶；`admin` 可管理模块、profile、备份和急停复位。浏览器前端会读取会话并在修改请求中自动带 CSRF token。

### 模式与 profile

模式：`IDLE`、`MAPPING`、`LOCALIZATION`、`TOPOLOGY`、`LEGACY_NAV`。

| 模式 | 单元 | 用途 |
|---|---|---|
| `MAPPING` | `s100-slam.service` | SLAM Toolbox + map saver，只允许建图和保存候选地图。 |
| `LOCALIZATION` | `s100-localization.service` | map_server + AMCL，不含 planner/controller，不发布 `/cmd_vel`。 |
| `TOPOLOGY` | 同 localization | 拓扑任务、WaypointPilot、精停。 |
| `LEGACY_NAV` | `s100-nav2.service` | 旧 Nav2 模式；`waypoint_cycle` 默认不启动。 |

先启动 `base` 和 `lidar`，再在 Web 工作台或 API 启动 profile。profile 单元只通过固定 sudo 白名单启停，命令在 `deployment/systemd/s100-module-control`。地图激活前 `LOCALIZATION` 单元会读取 `~/s100_data/exports/active_map.yaml`，因此首次使用必须先上传并激活地图。

### 数据、地图与任务

运行期现场数据默认在 `~/s100_data`，可用 `S100_DATA_DIR` 覆盖：

```text
s100_data/
├── state.db                 SQLite：maps/graphs/nodes/edges/missions/events/settings
├── maps/<id>/<revision>/    map.yaml + map.pgm（不可变）
├── exports/active_map.yaml  当前活动地图描述
└── backups/                 手动备份归档
```

建图流程：启动 base/lidar → 启动 MAPPING → 保存候选地图 → 停止 MAPPING → 激活候选地图 → 启动 LOCALIZATION/TOPOLOGY → 设置初始位姿 → 等待新的 AMCL 位姿 → 编辑拓扑 → 预览 A→B → 创建任务。

地图激活会清空定位确认；初始位姿请求必须带活动地图 id、revision、x/y/yaw 和 `confirm:true`。只有激活和 `/initialpose` 之后的新 `/amcl_pose` 才会解锁任务，旧定位不能直接放行。

图保存使用整图 + `base_graph_revision`；冲突返回 409。任务保存编译后的完整快照并绑定地图 revision、图 revision 和路线 hash。路线预检查包括节点旋转净空和逐段 occupancy 走廊，穿墙/unknown 路线只能预览、不能启动。旧 `stations.yaml` 可在已有活动地图且图为空时通过 `SiteStore.import_legacy_stations()` 只读导入为站点节点，边仍需人工确认。

### 诊断与相机

`GET /api/v1/events`、`GET /api/v1/diagnostics`、`GET /api/v1/export` 和 `POST /api/v1/backup` 提供事件、资源、导出和备份。`s100-camera-stream.service` 是可选的独立 MJPEG 服务，默认读取 `/camera/color/image_raw/compressed`，端口 8090，最多 2 个客户端；没有客户端时不解码/不编码。它和控制 Web、StationController 不在同一进程，视频卡顿不能阻塞控制入口。

## 日常开发与部署

修改前：

```powershell
git status
git diff
git pull --ff-only
```

本地静态检查：

```powershell
python -m py_compile board\simple_follower_ros2\simple_follower_ros2\station_demo.py
python -m py_compile board\simple_follower_ros2\simple_follower_ros2\station_test.py
python -m py_compile board\simple_follower_ros2\simple_follower_ros2\station_web.py
node --check board\simple_follower_ros2\simple_follower_ros2\web\app.js
node --check board\simple_follower_ros2\simple_follower_ros2\web\teleop.js
node --check board\simple_follower_ros2\simple_follower_ros2\web\visualization.js
node --check board\simple_follower_ros2\simple_follower_ros2\web\workbench.js
node --check board\simple_follower_ros2\simple_follower_ros2\web\auth.js
Push-Location board\simple_follower_ros2
python -m pytest test -q --ignore=test\test_flake8.py --ignore=test\test_pep257.py --ignore=test\test_copyright.py
node --test test\test_teleop_frontend.mjs test\test_teleop_runtime.mjs
Pop-Location
```

`scripts/backup-from-board.ps1` 会通过 `robocopy /MIR` 把板卡源码镜像回仓库，可能删除仓库中板卡不存在的文件。它只用于有意回收板卡侧修改，不是普通部署前的只读备份；使用前必须确认工作树干净并审查差异。

## 回滚

每次成功开始部署前，板卡会产生：

```text
~/s100-backups/source-YYYYMMDD-HHMMSS.tar.gz
```

先列出并解压到临时目录检查，不要直接覆盖工作区：

```bash
ls -lt ~/s100-backups/
mkdir -p /tmp/s100-restore-check
tar -xzf ~/s100-backups/source-<timestamp>.tar.gz -C /tmp/s100-restore-check
find /tmp/s100-restore-check -maxdepth 2 -type f | head
```

确认归档正确、车辆静止并停止相关进程后，再制定恢复操作。源码回滚和 systemd/网络配置回滚是两套独立流程；部署脚本的源码归档不包含 `/etc/systemd/system`、sudoers、AP 或校时状态。

## 全新板卡恢复边界

全新或已重刷的板卡必须先按厂商流程恢复 RDK X5 Ubuntu 镜像、ROS 2 Humble、完整 WHEELTEC 工作区、设备规则、串口/USB 权限和 AP 网络，再安装本仓库的两个项目包与部署配置。当前仓库和脚本不负责：

- 安装厂商驱动及其硬件固件。
- 自动解析全部包依赖；两个 `package.xml` 仍未完整声明所有 Python/ROS 运行依赖。
- 创建 AP、修改 NetworkManager/hostapd 或恢复现场 Wi-Fi 配置。
- 恢复密钥、密码、计划任务和其他主机私有状态。

只有在依赖预检全部通过后，才可把两个 `board/` 包放入 `~/wheeltec_ros2/src/`，使用真实包名编译，再安装 systemd/sudoers。

## 故障排查

| 现象 | 优先检查 |
|---|---|
| Web 服务反复重启 | `journalctl -u station-web.service`；检查 Python/ROS 依赖。ArUco 问题单独看 `journalctl -u s100-aruco.service`，不再拖垮 Web。 |
| 页面无法打开 | `systemctl status station-web.service`、`ss -ltn`、AP 地址和防火墙。 |
| 模块操作提示权限失败 | `sudo visudo -cf /etc/sudoers.d/s100-module-control`，核对 sudoers 与 unit 名称。 |
| 地图可见但没有雷达点 | `ros2 topic info /scan`，检查雷达服务和 QoS。 |
| 车辆模型停在最后位置 | `ros2 topic echo /amcl_pose`，检查 AMCL、初始位姿和 `map -> odom_combined`。 |
| RViz 设置初始位姿后无反应 | 依次检查 `/scan`、`odom_combined -> base_footprint`、`map -> odom_combined` 和 NAV 日志。 |
| NAV 报缺少 `odom_combined` | 底盘/EKF 未运行或 TF 断裂；先启动 base，再启动 NAV-only。 |
| 模型或点云有固定偏移 | 核对地图 YAML 与 `visualization.json` 的原点/分辨率、`laser.offset` 和 URDF 累计变换。 |
| 可视化断线后仍显示“实时” | 当前已知 UI 缺陷；检查网络/WebSocket 和 `/scan`，不要把保留的旧点当作实时数据。 |
| 打开相机后 CPU 升高 | 关闭非必要相机；确认 Astra 未回退到高帧率；不要启动通用图像桥。 |
| 部署后旧文件仍存在 | `scp -r` 是合并复制；先比对并手工制定清理清单，不要盲目删除。 |
| `-Build` 报找不到包 | 确认已使用修正后的脚本；ROS 包名是 `wheeltec_nav2`，源码目录名是 `wheeltec_robot_nav2`。 |
| 手动驾驶按钮被服务端拒绝 | 确认 base 已启动、NAV2 已停止、任务状态为空闲且急停已复位。 |
| 网页方向按钮有效但键盘无响应 | 确认已取得控制权且焦点仍在手动驾驶面板，切英文输入法，并持续按住 `Space + W/A/S/D`；点击三维画布会释放租约。 |

## 安全、稳定性与许可

- 实体急停是最终安全层；ControlArbiter 只约束 Web 侧的运动所有者，板卡仍没有 `twist_mux`，软件停止请求不能保证在驱动层独占 `/cmd_vel`。
- 板卡当前没有 `twist_mux`；Web 手动驾驶只允许在 NAV2 未运行时使用，测试期间不得启动其他 `/cmd_vel` 发布者。profile 隔离和发布者计数只降低风险，不能替代硬件安全回路。
- 不允许无人值守运动测试。NAV、精停、服务重启和任何 `/cmd_vel` 测试都需要现场看护。
- `pc/diagnostics/` 中的遗留工具包含远程启动、强制结束 ROS 进程和抓包能力，不是纯只读监视器；活动车辆上禁止使用其 start/kill 快捷操作，抓包和日志不得提交仓库。
- 认证配置未创建时 Web 仍会以 `auth_enabled:false` 启动，只能运行在受信任隔离 AP；生产部署应执行 `auth_tool set-user` 并设置 `STATION_AUTH_MODE=required`。复位停止状态只能给 admin。
- 可视化优先级低于底盘、雷达、定位、NAV2 和 DDS 稳定性。不要提高队列深度、改成可靠扫描传输或启动全话题桥来追求显示效果。
- 未经批准不要向公开远程仓库提交现场地图、日志、抓包或相机图像。
- 仓库目前没有根级 `LICENSE`，部分厂商源码、模型资产和 ROS 包许可证字段仍待确认；不要仅凭本 README 推定可自由再分发全部内容。

## 文档索引

- [项目总技术文档](docs/PROJECT_TECHNICAL_GUIDE.md)：系统边界、架构、接口、数据链路、运维、风险与验收。
- [部署与备份（2026-07-23）](docs/DEPLOYMENT.md)：历史部署原则；其中 `-Build` 命令已过时，以本 README 为准。
- [Web 3D 可视化指南（2026-07-23）](docs/WEB_3D_VISUALIZATION.md)：设计背景；资源打包、地图 yaw 和模型边界以总技术文档为准。
- [当前状态（2026-07-23）](docs/CURRENT_STATE.md)：历史快照，其中“雷达为下一任务”已不再是当前状态。
- [稳定性与安全审计](docs/S100_AGV_AUDIT_2026-07-25.md)：已发现问题、测试结果和优先级。
- [P1–P4 工作台实现说明](docs/P1_P4_WORKBENCH.md)：模式/profile、认证、数据、拓扑任务、诊断相机和离线验收边界。
- [网页建图](docs/WEB_MAPPING.md)：建图 → 保存候选图 → 下载 → 激活替换的完整操作。
- [拓扑实时对齐与双向连线](docs/WEB_LIDAR_OVERLAY.md)：点云 + 车体位姿 + 2D Pose Estimate；有向/双向连线、拖拽、补反向边。
- [开机自启动与板卡时钟](docs/BOOT_AND_TIME.md)：谁开机自启、`/status` 自检页、`/api/v1/health` 字段、校时。
- [有线连接板卡](docs/WIRED_CONNECTION.md)：网线接上后怎么登录（`.100`/`.102` 多 profile 的坑）、怎么固定地址、怎么回退。
- [传感器可视化交接](docs/HANDOFF_2026-07-23_SENSOR_VISUALIZATION.md)：雷达和相机方案背景。
