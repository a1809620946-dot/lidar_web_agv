# S100 AGV 项目总技术文档

> 更新日期：2026-10-31（正文主体仍是 2026-07-28 的架构描述，近期变更见下面的“近期变更索引”）
>
> 适用平台：WHEELTEC S100 / RDK X5 / Ubuntu 22.04 / ROS 2 Humble
>
> 源码仓库：`https://gitee.com/JMZZZ1123/jmzzz`
>
> 默认板卡地址：`192.168.100.1`
>
> 默认 Web 地址：`http://192.168.100.1:8088`

### 近期变更索引（2026-10-30 / 10-31）

本文档第 5、8 节的模型早于 P1–P4 工作台与网页建图，读的时候请对照这几份更新的文档：

| 主题 | 文档 |
|---|---|
| P0–P4 工作台（模式/地图/拓扑/任务/认证/诊断） | [`P1_P4_WORKBENCH.md`](P1_P4_WORKBENCH.md) |
| 网页建图（SLAM、保存、下载、激活替换） | [`WEB_MAPPING.md`](WEB_MAPPING.md) |
| 拓扑实时对齐（点云 + 2D Pose Estimate） | [`WEB_LIDAR_OVERLAY.md`](WEB_LIDAR_OVERLAY.md) |
| 开机自启动、板卡时钟、`/status` 自检页 | [`BOOT_AND_TIME.md`](BOOT_AND_TIME.md) |
| 网页建图/任务启动/自启动的实现与验收记录 | `../../lidar_web/docs/` 下的 `08_Web建图_20261030.md`、`09_任务启动定位门控_20261030.md`、`10_自启动与自检_20261031.md` |

近期行为变化（与下文旧描述冲突时以此为准）：

1. `station_web` **不再启动 ArUco**；ArUco 是独立可选的 `s100-aruco.service`。
2. **底盘和雷达由 Web 服务在开机后自行启动**（`s100-base`/`s100-lidar` 在 systemd 中仍是 `disabled`），
   页面右上角有「启动机器人」按钮；不再是“必须手工启动”。
3. 模块控制接口同时挂在 `/api/modules/...` 和 `/api/v1/modules/...` 下。
4. 新增 `GET /status`（纯 HTML 自检页）和 `/api/v1/health` 的
   `uptime_seconds` / `base_available` / `lidar_available` / `autostart_modules` / `build` 字段。
5. 切图或**重启 localization** 都会重新上锁定位门控，任务启动前必须重新给初始位姿。

本文档根据仓库源码、部署配置、日期记录、传感器可视化交接、2026-07-25 稳定性审计和 2026-07-28 Web 手动驾驶部署记录整理。文档描述的是当前可维护实现及其边界，不把历史试验、源码存在、本地模拟测试或单次页面操作等同于整车已经稳定验收。

当早期日期文档、`DEPLOYMENT.md`、`CURRENT_STATE.md` 或 `WEB_3D_VISUALIZATION.md` 与当前源码、本 README 或本文档冲突时，以当前源码、根 README 和本文档为准。

## 1. 项目目标

项目面向 S100 差速 AGV，提供一套运行在 RDK X5 板卡上的轻量控制和浏览器可视化系统，主要目标是：

1. 通过 NAV2 完成 A/B/C 站点粗导航，并通过 ArUco 完成末端视觉精停。
2. 通过 PC 或手机浏览器管理底盘、雷达和相机模块，查看状态和日志。
3. 在 Web 页面显示导航地图、真实 S100 模型、部分激光点云和 AMCL 实时位置，保留 RViz 中最常用的观察能力。
4. 在显示效果和板卡负载之间建立明确边界，避免此前相机、全话题桥接或无界数据转发导致的 CPU 满载、DDS 堵塞和地图/点云丢失。
5. 提供受底盘、NAV2、任务状态和急停联锁约束的低速 Web 手动驾驶能力。
6. 把 PC Git 仓库作为唯一可信源码，把板卡作为部署和运行目标，形成可备份、可审查、可回滚的工程流程。

项目不是通用机器人运维平台，也不是完整复制 RViz/Foxglove。Web 只接入业务需要的少数 ROS 数据，并主动限制 QoS、缓存、点数和发送频率。

### 1.1 方案演进与关键决策

日期记录反映了以下演进过程：

- 2026-07-01 至 07-02：完成 PC 端 ROS 可视化与 2D 导航验证，重点排查板卡/PC 时钟差、地图与点云错位、AMCL 和 NAV2 参数。
- 2026-07-06 至 07-07：验证机器人点云回正，形成“NAV2 粗导航 + ArUco/深度相机精停”的两阶段到站方案。
- 2026-07-08 至 07-17：NAV2、相机、ArUco 和可视化并发时出现 CPU、无线带宽与 DDS 压力；由此确立模块按需启动、AP 隔离、低频传感器转发和不使用全话题桥的原则。
- 2026-07-20 至 07-23：回到 RViz/PC 侧验证定位链路，整理板卡源码为 Git 主仓库，增加 systemd 模块管理、NAV-only 和 Web 控制面。
- 2026-07-23 至 07-25：完成 Three.js 地图、S100 模型、限流雷达点与 AMCL 位姿展示，并进行本地软件测试和安全审计。
- 2026-07-27 至 07-28：先完成不输出速度的 Web Teleop 原型，再增加显式实车配置、单客户端租约、死人开关、看门狗和 NAV2 互斥；部署后修复脚本全局变量冲突与静态资源缓存问题。

这些记录用于解释当前架构选择，不代表每一项历史试验参数仍适用于现版本。当前行为始终以仓库源码、配置和最新审计为准。

## 2. 交付边界

### 2.1 仓库代表的工作量

仓库基本覆盖当前项目的自研和项目级改造工作量：

| 类别 | 交付内容 |
|---|---|
| 板卡业务源码 | 到站状态机、NAV2 Action 调用、ArUco 精停、Web 服务。 |
| Web 前端 | 模块控制、到站操作、状态/日志、Three.js 3D 页面和受安全门控的手动驾驶。 |
| 导航改造 | S100 NAV2 参数、地图、RViz 配置、NAV-only 启动文件。 |
| 3D 资源 | S100 URDF/STL 展示副本、PGM 地图、可视化清单。 |
| 部署运维 | systemd、sudoers、校时配置、部署和源码回收脚本。 |
| PC 工具 | DDS 监控、Windows 到板卡校时。 |
| 文档 | 部署、当前状态、3D 设计、交接、审计与日期记录。 |

仓库中的 `board/` 是 2026-07-23 从板卡源码整理后继续维护的项目版本。PC Git 仓库是源码真值，`main` 持续同步到 Gitee `origin/main`；板卡工作区只作为构建与运行目标，部署前必须先备份。

### 2.2 不属于仓库的完整系统状态

该仓库不是板卡磁盘镜像，也不是完整 WHEELTEC SDK。以下内容依赖目标板预装或外部受控配置：

- RDK X5 Ubuntu 镜像、ROS 2 Humble、Nav2 和系统软件包。
- `turn_on_wheeltec_robot` 及底盘、雷达、相机驱动。
- `aruco_ros`、`nav2_waypoint_cycle`、`wheeltec_slam_toolbox` 等运行包。
- 原始 `wheeltec_robot_urdf` ROS 包；仓库只保留 Web 展示使用的 S100 资源副本。
- 厂商工作区其他跟随功能使用的 `wheeltec_radar`、`radar_msgs`、OpenCV/cv_bridge 等依赖。
- 设备固件、udev、串口/USB 权限、NetworkManager/AP 实际状态。
- SSH 私钥、密码、Wi-Fi 密钥、Windows 计划任务实体和现场私有配置。
- ROS 的 `build/`、`install/`、`log/`、journald、抓包、运行日志与相机抓帧。

结论是：仓库可以作为本项目自研成果的权威主仓库，但不能单独从一块裸 RDK X5 还原整车。

### 2.3 信息与许可边界

- 不提交密码、Wi-Fi 凭据、私钥或历史文档中的明文凭据。
- 不提交包含敏感现场布局的新地图，除非已取得公开许可。
- 不提交相机画面、网络抓包、运行日志或包含人员/场地信息的诊断材料。
- 仓库目前没有根级 `LICENSE`，两个 ROS 包仍有待完善的许可证元数据。厂商源码和模型资产的再分发权需要单独确认。

## 3. 硬件、网络与软件环境

### 3.1 目标硬件

| 项目 | 当前约定 |
|---|---|
| 车辆 | WHEELTEC S100 差速 AGV |
| 计算板 | RDK X5 / ARM64 |
| 激光雷达 | 由厂商 `wheeltec_lidar.launch.py` 启动，发布 `/scan` |
| 相机 | Astra，由厂商 `wheeltec_camera.launch.py` 启动 |
| 视觉标记 | ArUco，当前 Web 进程启动 `marker_id=582`、`marker_size=0.1` |
| 安全层 | 实体急停必须可用；Web 软件停止不能替代实体急停 |

### 3.2 网络约定

| 项目 | 默认值 |
|---|---|
| 板卡 AP 子网 | `192.168.100.0/24` |
| 板卡地址 | `192.168.100.1` |
| SSH 用户 | `wheeltec` |
| Web 端口 | `8088` |
| ROS 工作区 | `/home/wheeltec/wheeltec_ros2` |

Web 默认绑定 `0.0.0.0`。当前接口没有登录、令牌、Origin 或 CSRF 校验，因此只适用于受信任隔离 AP。若板卡同时连接企业网或其他路由，应使用接口绑定和防火墙明确限制 `8088` 的来源。

### 3.3 软件前提

板卡的最小预检：

```bash
source /opt/ros/humble/setup.bash
source ~/wheeltec_ros2/install/setup.bash

python3 -c "import aiohttp, numpy, yaml, rclpy; print('python deps ok')"
ros2 pkg prefix turn_on_wheeltec_robot
ros2 pkg prefix nav2_bringup
ros2 pkg prefix nav2_waypoint_cycle
ros2 pkg prefix aruco_ros
```

`package.xml` 目前没有完整声明所有 Python/ROS 依赖，所以不能声称执行一次 `rosdep install` 就能从干净系统恢复项目。首次装机必须先恢复厂商工作区，再按入口逐项验证。

所有相关进程需要一致的 `ROS_DOMAIN_ID`、RMW 实现和网络接口选择。当前 systemd 文件没有显式设置这些变量，使用的是服务环境中的默认值；现场若修改 DDS 配置，应对 Web、底盘、雷达、相机和 NAV2 一起处理。

## 4. 仓库结构与职责

```text
S100_AGV/
|-- board/
|   |-- simple_follower_ros2/
|   |   |-- simple_follower_ros2/station_demo.py    到站状态机与速度输出归口
|   |   |-- simple_follower_ros2/station_web.py     HTTP/WS 与 ROS 集成
|   |   |-- simple_follower_ros2/teleop.py          有界手动驾驶状态机
|   |   |-- simple_follower_ros2/web/               前端、Teleop 与 Three.js
|   |   `-- launch/                                 厂商原有跟随入口
|   `-- wheeltec_robot_nav2/
|       |-- launch/wheeltec_nav2_only.launch.py     项目推荐 NAV 启动
|       |-- launch/bringup_launch.py                NAV2 bringup
|       |-- param/wheeltec_params/param_S100_diff.yaml
|       `-- map/WHEELTEC.{yaml,pgm}
|-- deployment/
|   |-- systemd/                                    四个 unit 与 sudoers
|   |-- teleop/                                     手动驾驶显式配置模板
|   `-- time-sync/                                  受限校时配置
|-- pc/
|   |-- diagnostics/                                DDS 监控
|   `-- time-sync/                                  Windows 校时
|-- scripts/
|   |-- deploy-to-board.ps1                         板卡已有环境的增量部署
|   `-- backup-from-board.ps1                       板卡源码镜像回仓库
|-- config/                                         RViz 配置
|-- docs/                                           技术与运维文档
`-- archive/                                        历史副本，不参与部署
```

源码修改应发生在 Git 仓库的 `board/`，再部署到板卡。不要把板卡运行目录当作长期版本历史，也不要把 `archive/` 重新部署回板卡。

## 5. 运行架构

### 5.1 总体数据流

```text
浏览器
  | HTTP: 控制请求、日志
  | WS: 状态、scan/pose、手动驾驶意图
  v
station-web.service
  |-- aiohttp HTTP/WebSocket
  |-- StationController ROS 2 Node
  |-- aruco_ros 子进程
  |-- 最新 scan/pose 有界缓存
  |-- Teleop 单租约、最新意图、300 ms 看门狗
  |
  +--> Nav2 /navigate_to_pose
  +--> /cmd_vel
  +<-- /aruco_single/marker
  +<-- /scan
  `-- /amcl_pose

独立 systemd 服务
  |-- s100-base.service   -> 底盘、/odom、TF
  |-- s100-lidar.service  -> /scan
  `-- s100-camera.service -> /camera/color/image_raw

手工进程
  `-- wheeltec_nav2_only.launch.py -> NAV2、AMCL、IMU processor、waypoint
```

### 5.2 进程与服务模型

| 服务 | 入口 | 重启策略 | 是否建议开机启动 |
|---|---|---|---|
| `station-web.service` | `ros2 run simple_follower_ros2 station_web` | `Restart=always` | 是，仅 Web 服务 |
| `s100-base.service` | `turn_on_wheeltec_robot.launch.py` | `on-failure` | 单元保持 `disabled`，由 station-web 在开机 3 s 后启动 |
| `s100-lidar.service` | `wheeltec_lidar.launch.py` | `on-failure` | 同上（`STATION_AUTOSTART_MODULES` 默认 `base,lidar`） |
| `s100-camera.service` | `wheeltec_camera.launch.py` | `on-failure` | 否，按需启动 |

`station_web.py` 不再启动 ArUco：ArUco 是独立的可选服务 `s100-aruco.service`（以及
`s100-camera-stream.service` 提供 MJPEG 诊断流），Web 只观察话题就绪。见
[`P1_P4_WORKBENCH.md`](P1_P4_WORKBENCH.md)。

### 5.3 模块状态判定

Web 通过 systemd 状态、ROS 话题发布者和进程特征共同判断模块：

| 模块 | systemd | 就绪依据 | 外部进程特征 |
|---|---|---|---|
| base | `s100-base.service` | `/odom` 有发布者 | `turn_on_wheeltec_robot.launch.py` |
| lidar | `s100-lidar.service` | `/scan` 有发布者 | `wheeltec_lidar.launch.py` |
| camera | `s100-camera.service` | `/camera/color/image_raw` 有发布者 | `wheeltec_camera.launch.py` |

状态值包括 `running`、`starting`、`stopped`、`failed` 和 `external`。对于不是由 Web 对应 systemd 服务启动的外部进程，Web 会拒绝重复启动或停止；不过进程名匹配并不完全可靠，仍需避免混用手工 launch 和模块服务。

## 6. ROS 2 接口与 TF 契约

### 6.1 主要 ROS 接口

| 类型 | 名称 | 消息/Action | 生产者或消费者 | 用途 |
|---|---|---|---|---|
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | StationController -> NAV2 | 站点粗导航。 |
| Topic | `/cmd_vel` | `geometry_msgs/Twist` | StationController -> 底盘 | 视觉精停、零速和软件停止请求。 |
| Topic | `/aruco_single/marker` | `visualization_msgs/Marker` | ArUco -> StationController | 标签距离和横向偏移。 |
| Topic | `/camera/color/image_raw` | 图像 | 相机 -> ArUco | 精停前的相机就绪判定。 |
| Topic | `/odom` | 里程计 | 底盘 -> 状态检测 | base 模块就绪判定。 |
| Topic | `/scan` | `sensor_msgs/LaserScan` | 雷达 -> NAV2/Web | 定位、避障和 Web 雷达点。 |
| Topic | `/amcl_pose` | `PoseWithCovarianceStamped` | AMCL -> Web | 地图坐标中的车辆位姿。 |

StationController 的 `/cmd_vel` 发布队列深度为 10；ArUco 订阅深度为 1。Web 可视化的 `/scan` 和 `/amcl_pose` 订阅使用 `BEST_EFFORT`、`KEEP_LAST`、`depth=1`、`VOLATILE`。

### 6.2 TF 链

当前 NAV2 参数约定：

```text
map -> odom_combined -> base_footprint -> laser
```

| 坐标系 | 来源/用途 |
|---|---|
| `map` | AMCL 全局定位与站点目标坐标。 |
| `odom_combined` | 当前 S100 导航参数使用的里程计框架。 |
| `base_footprint` | NAV2 机器人基座框架和 Web 模型参考。 |
| `laser` | 激光扫描原始坐标，Web 使用清单偏移放到模型上。 |

不要把 `odom_combined` 随意改回 `odom`。相关 AMCL、controller、局部/全局代价地图参数必须保持一致。NAV2 初始化前至少验证：

```bash
ros2 run tf2_ros tf2_echo odom_combined base_footprint
```

设置 RViz 初始位姿后再验证：

```bash
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map odom_combined
```

### 6.3 时间与 DDS

历史调试中，PC/板卡时钟差、无线带宽、相机高帧率和通用可视化桥曾造成地图与点云错位、DDS 丢包及 UDP `RcvbufErrors`。当前原则是：

- PC 和板卡保持可追踪的时间同步。
- 不为了 Web 显示增加 ROS 历史深度或要求雷达可靠重传。
- 不在板卡上运行全话题 rosbridge/Foxglove 式转换。
- 出现问题时先检查发布者、QoS、TF、频率、CPU、内存和 UDP 错误，而不是盲目提高缓存。

## 7. 到站控制状态机

### 7.1 状态定义

| 状态 | 含义 |
|---|---|
| `IDLE` | 无活动任务，可接受新任务。 |
| `COARSE` | 已向 NAV2 发送站点目标，执行粗导航。 |
| `FINE` | 使用 ArUco 距离和横向偏移输出低速 `/cmd_vel`。 |
| `DOCKED` | 连续满足停靠距离要求，任务完成。 |
| `CANCELING` | 已请求取消 NAV2 目标，等待结果。 |
| `ESTOP` | 软件停止状态锁定，周期发布零速度并请求取消目标。 |

当前源码中 A/B/C 都使用相同的“粗导航成功后进入视觉精停”流程。站点坐标集中在 `station_demo.py` 的 `STATIONS`，修改坐标后必须重新编译/部署，并在现场地图上复核，不能只改 Web 文案。

### 7.2 主流程

```text
IDLE
  | 创建 A/B/C 任务
  v
COARSE -- NAV2 失败/取消 --> IDLE
  |
  | NAV2 SUCCEEDED
  v
FINE -- 标签连续丢失超过 5 s --> IDLE
  |
  | 距离阈值连续 3 帧满足
  v
DOCKED
```

也可以从空闲状态直接请求 `FINE`，但前提是相机图像和 ArUco 话题均有发布者。

### 7.3 精停参数

当前参数写在 `station_demo.py`：

| 参数 | 值 | 说明 |
|---|---:|---|
| `DOCK_DISTANCE` | `0.25 m` | 名义目标纵向距离。 |
| `DOCK_DISTANCE_TOLERANCE` | `0.02 m` | 仅增加到达上限；当前完成条件为 `0 < distance <= 0.27 m`。 |
| `DOCK_STABLE_FRAMES` | `3` | 连续稳定帧数。 |
| `LINEAR_GAIN` | `0.3` | 纵向比例增益。 |
| `MIN_LINEAR` | `0.03 m/s` | 未到阈值时的最低前进速度。 |
| `MAX_LINEAR` | `0.15 m/s` | 最大精停线速度。 |
| `ANGULAR_GAIN` | `0.5` | 横向误差到角速度的比例。 |
| `MAX_ANGULAR` | `0.4 rad/s` | 最大精停角速度。 |
| marker stale | `0.5 s` | 短时丢标后停止当前速度输出。 |
| fine timeout | `5.0 s` | 连续无有效标签后结束精停。 |

精停完成当前只要求纵向距离连续达标，没有同时要求横向误差和航向误差收敛。距离条件也不是围绕 0.25 m 的对称容差：任意正的过近距离仍会累计稳定帧并进入 `DOCKED`。这属于已知 P1 风险，不能仅用 `DOCKED` 状态证明最终姿态满足机械对接要求。

### 7.4 取消与软件停止

取消会发布一次零速度，并在粗导航阶段调用 NAV2 的异步取消。软件停止会设置 `estop_active`、进入 `ESTOP`、发布零速度并请求取消目标；主循环在锁定期间继续发布零速度。

但仓库中没有 `twist_mux` 高优先级仲裁、底盘驱动门控或硬件急停反馈。NAV2 controller 仍可能同时向 `/cmd_vel` 发布非零速度；快速复位也没有等待目标取消确认。因此 Web 停止只能叫“软件停止请求”，实体急停仍是最终安全层。

## 8. Web 后端与接口

### 8.1 HTTP API

| 方法 | 路径 | 行为与约束 |
|---|---|---|
| GET | `/status` | **纯 HTML 自检页**（无 JavaScript）：服务时间、运行时长、部署版本、模式、底盘/雷达、地图/AMCL、活动地图、定位门控、`/cmd_vel` 发布者、自动启动模块、最近消息。公开，不需要登录。 |
| GET | `/api/health`、`/api/v1/health` | 服务状态 + `base_available`/`lidar_available` + `uptime_seconds` + `autostart_modules` + `build`（`web/index.html` 部署时间）。 |
| GET | `/api/status`、`/api/v1/status` | 返回控制器最新状态快照。 |
| POST | `/api/tasks`、`/api/v1/tasks` | JSON `{"station":"a|b|c"}`（旧站点）或 `{"route":"路线名"}`（WaypointPilot 路线），异步入队。 |
| POST | `/api/tasks/fine` | 相机和 ArUco 就绪后直接精停。 |
| POST | `/api/tasks/cancel` | 异步取消当前任务。 |
| POST | `/api/emergency-stop`、`/api/v1/estop` | 异步提交软件停止请求。 |
| POST | `/api/emergency-stop/reset`、`/api/v1/estop/reset` | 异步复位停止状态。 |
| GET | `/api/modules`、`/api/v1/modules` | 返回 base/lidar/camera 和 NAV2 状态、`managed`/`external` 归属。 |
| POST | `/api/modules/{name}/{action}`、`/api/v1/modules/{name}/{action}` | `name=base|lidar|camera`，`action=start|stop|restart`（`start` 幂等，已运行则跳过）。 |
| POST | `/api/modules/all/{action}`、`/api/v1/modules/all/{action}` | `start|stop`，启动顺序 base/lidar/camera，停止顺序相反。 |
| GET | `/api/modules/{name}/logs`、`/api/v1/modules/{name}/logs` | `lines` 限制为 20 到 300，响应截到最后 64 KiB。 |

P1–P4 之后新增的工作台接口（地图/图/任务/模式/初始位姿/备份）见
[`P1_P4_WORKBENCH.md`](P1_P4_WORKBENCH.md) 的 API 摘要。

请求体最大值为 16 KiB。模块接口只允许固定 systemd 白名单，不接受任意 Shell 命令。当 NAV2 仍可用时，Web 会拒绝停止 base/lidar，以减少运行中断开关键硬件的风险。手动驾驶持有租约时，后端还会拒绝新导航、直接精停和模块启停，不能只依赖前端按钮禁用。

### 8.2 WebSocket

| 路径 | 内容 | 行为 |
|---|---|---|
| `/ws/status` | 状态快照 | `server_time` 每次更新都会变化，因此即使业务状态静止也约每 0.25 s 推送一次，另有 15 秒 heartbeat。 |
| `/ws/visual` | `{type, scan, pose}` | 数据变化时最多 10 Hz；静止时至少约 1 秒发送一次当前状态。 |
| `/ws/teleop` | `claim/input/heartbeat/release` | 单客户端租约，消息最大 2 KiB，30 条/秒限流，300 ms 看门狗；实车模式要求显式确认输出。 |

浏览器切到后台或点击暂停后会关闭 visual WebSocket。后端的 ROS 订阅和反序列化仍存在，但没有 visual 客户端时，回调会跳过抽样、数值转换与缓存更新，且不发送可视化帧。

### 8.3 Web 手动驾驶

手动驾驶由浏览器 `teleop.js`、`WS /ws/teleop`、无 ROS 依赖的 `teleop.py` 和 `StationController.spin_once()` 内的现有 `cmd_pub` 组成。`teleop.py` 只保存单客户端最新意图；ROS 速度发布仍收口在 StationController 主循环，不创建额外 DDS 发布线程或无界消息队列。

当前板卡实车配置为线速度 `0.10 m/s`、角速度 `0.35 rad/s`。输出默认按代码级故障关闭，只有用户配置或环境变量明确写为 `enabled` 才进入 live 模式；环境变量优先于 `~/.config/s100/teleop.json`。仓库模板位于 `deployment/teleop/teleop.json`。

服务端只在以下条件全部成立时发放控制权：

- 底盘已就绪，即当前状态检测到 `/odom` 发布者。
- NAV2 action server 未运行。
- 控制器状态为 `IDLE` 或 `DOCKED`。
- 急停未锁定，且没有其他浏览器持有租约。
- 客户端首包在 2 秒内发送 `claim`，实车模式明确携带 `accept_output: true`。

当前板卡未安装 `twist_mux`，因此 NAV2 与手动驾驶采用严格互斥，而不是完整速度仲裁。任一联锁变化、松开死人开关、连接断开、页面失焦、消息超限或 300 ms 看门狗超时，都会清空意图、释放租约并通过有限零速帧停止该输出路径。实体急停仍是最终安全层。

#### 键盘无响应分析

网页方向按钮可用而键盘无响应时，优先检查浏览器输入层，而不是先怀疑 ROS 或 DDS：

1. 键盘监听刻意只绑定在 `#teleopPanel`，没有绑定全局 `document`。取得控制权后点击三维画布、工具栏或页面其他区域会触发 `focusout` 并释放租约。
2. “手动驾驶”入口可点击只代表主状态链路在线；必须等面板显示“实车手动控制权已获取”且方向按钮解除禁用，键盘事件才会处理。
3. 键盘使用物理键码 `Space + W/A/S/D`。必须持续按住 `Space` 再按方向键；单独按 `W/A/S/D` 或使用方向箭头按设计不会产生非零速度。
4. 中文输入法通常不影响 `event.code`，但处于组合输入态时 `event.isComposing` 会让按下事件被忽略。排查时可切换英文输入法并重新聚焦面板。
5. 窗口失焦、切换标签页、页面隐藏、主状态断线或安全状态变化都会立即释放租约，看起来会像“键盘突然失效”。

因此，当前用户反馈更符合“面板焦点/死人开关/控制权状态”问题。方向按钮能够工作，说明控制租约和后端输出链路大概率正常。本轮只记录分析，不增加全局键盘监听或取消焦点释放，因为那会扩大误触动车辆的风险。

### 8.4 状态字段

主要字段包括：

```text
state, target_station, marker_distance, marker_offset,
marker_visible, fine_marker_seen, dock_stable_count,
estop_active, nav_available, base_available, lidar_available,
camera_available, aruco_available, teleop_output_enabled,
teleop_claimed, last_message, server_time
```

这些字段用于操作提示和诊断，不是安全 PLC 状态，也没有硬件急停反馈。

## 9. Web 3D 可视化

### 9.1 交付效果

Three.js 页面呈现：

- WHEELTEC PGM 栅格地图。
- 依据板卡 URDF joint 变换手工配置的 S100 STL 外观；前端不直接解析 URDF。
- `/scan` 最新帧的部分激光点。
- `/amcl_pose` 中车辆在 `map` 坐标系的位置和朝向。
- 默认第三人称跟随视角和地图俯视视角。
- 左键旋转、滚轮缩放；右键上下文菜单在画布上被抑制，避免 FPS 式鼠标锁定体验。
- 暂停/继续，以及 visual WebSocket 正常连接时的 scan/pose 新鲜度提示。

它复刻的是 RViz 的核心观察结果，不实现任意 Topic、TF 树编辑、交互标记、路径规划面板和完整 RViz 插件体系。

### 9.2 有界数据链路

```text
/scan
  -> BEST_EFFORT / depth 1
  -> 仅有客户端时抽样
  -> 最新 1 帧，最多 360 点
  -> /ws/visual，最多 10 Hz
  -> 浏览器预分配 GPU 点缓冲

/amcl_pose
  -> BEST_EFFORT / depth 1
  -> 最新 1 个 pose
  -> /ws/visual
  -> 更新模型与跟随相机
```

| 边界 | 当前值 | 目的 |
|---|---:|---|
| `MAX_SCAN_POINTS` | 360 | 限制 JSON 和 GPU 上传量。 |
| `SCAN_SEND_HZ` | 10 Hz | 给 NAV2、控制和 DDS 留出资源。 |
| scan stale | 1.0 s | 连接正常时，后端下一次 visual 帧不再携带旧扫描。 |
| pose stale | 5.0 s | 连接正常时，保留最后位置并标记待更新。 |
| 板卡缓存 | 1 scan + 1 pose | 内存不随运行时间增长。 |
| 无客户端 | 跳过抽样、转换、缓存更新和 WS 发送 | ROS 订阅/反序列化仍存在，但页面关闭后额外负载下降。 |

静态地图、Three.js 库和 STL 通过 HTTP 下载并由浏览器缓存，不通过 DDS 或持续 WebSocket 发送。板卡不解码 PGM、不加载 STL，也不保存点云历史。

### 9.3 位姿与跳原点处理

浏览器只把 `frame_id == "map"` 且 `x/y/yaw` 为有限数值的位姿用于更新模型。没有新位姿或位姿过期时，模型保留最后有效位置并显示“待更新”，不会把缺失值主动改成 `(0, 0, 0)`。

上述新鲜度行为依赖 visual WebSocket 仍在接收后端帧。当前 `close` 回调只安排重连，不会立即更新 UI 或清空点缓冲，因此断线后旧点可能继续显示为“实时”，直到重连后的下一帧。这是已知 P1 缺陷，页面旧画面不能作为实时传感器证据。

后端当前仍会接收非法数值，并把空 `frame_id` 默认成 `map`；这是审计确认的 P1 缺陷。若 `/amcl_pose` 本身在两个位置间跳变，前端不会对真实定位数据做强滤波掩盖。应检查：

```bash
ros2 topic echo /amcl_pose
ros2 run tf2_ros tf2_echo map odom_combined
ros2 run tf2_ros tf2_echo odom_combined base_footprint
```

### 9.4 坐标与资源清单

清单文件：

```text
board/simple_follower_ros2/simple_follower_ros2/web/assets/visualization.json
```

其中包含：

- `map.image`：Web 读取的 PGM URL。
- `map.resolution`、`map.origin`：当前只正确使用 YAML 的 x/y 与零旋转原点。
- `laser.offset`：当前只支持 `base_footprint -> laser` 的三轴平移。
- `model.urdf`：仅用于记录模型来源和追溯，当前前端不读取或解析它。
- `model.asset_base`：前端实际加载 STL 的资源目录。
- `model.meshes[]`：每个 STL 相对 `base_footprint` 的累计位置、旋转和材质。

### 9.5 导入新地图

1. 用正常建图流程生成并验证 `<name>.pgm` 和 `<name>.yaml`，确认 YAML 的 `image` 指向对应 PGM。
2. Web 解析器只支持二进制 PGM `P5` 且 `maxval=255`，对异常头部和截断数据校验有限；转换并检查文件完整性后，再把 NAV2 地图放入 `board/wheeltec_robot_nav2/map/`。
3. 把 Web 用 PGM 放入前端静态资源，并更新 `visualization.json`。
4. 从 YAML 把 `resolution`、origin x/y 同步到 `visualization.json`；PGM 图像本身不保存这些地图元数据。当前渲染器把 `origin[2]` 用作平面 z 偏移，没有按 yaw 旋转地图，因此只支持 `origin: [x, y, 0]`；非零 yaw 地图需要先扩展并测试渲染器。
5. 如果新地图改变了坐标系、场地或站点位置，重新标定并更新 `station_demo.py` 的 `STATIONS`，在 RViz 中逐站复核。仅替换 PGM/YAML 不会自动迁移 A/B/C 坐标。
6. 使用同一地图启动 NAV-only：

   ```bash
   ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py \
     map:=/home/wheeltec/wheeltec_ros2/src/wheeltec_robot_nav2/map/<name>.yaml
   ```

7. 车辆静止时刷新 Web，对照 RViz 核对地图原点、车辆朝向、雷达点和全部站点坐标。

当前 `setup.py` 只打包 `web/assets/*.pgm`、`web/assets/*.json` 和 `web/assets/s100/*`。如果把地图放进新的 `assets/maps/` 子目录，必须同时扩展 `package_data`，否则普通非 symlink 安装可能漏掉资源。

### 9.6 导入新模型

这里的模型清单只是 Web 显示插件。替换它不会修改板卡真实 URDF/robot_state_publisher、TF、Nav2 footprint/运动学、传感器标定或底盘驱动。

1. 从目标车辆真实描述包取得 URDF 和全部 visual mesh。
2. 保留 URDF，计算各 mesh 相对 `base_footprint` 的累计 joint transform。
3. 更新 `model.urdf`、`model.asset_base` 和 `model.meshes[]`。
4. 从该车型静态 TF 或配置更新 `laser.offset`。当前字段只有 `[x, y, z]` 平移；雷达坐标轴若存在安装旋转，必须先扩展渲染器和清单格式。
5. 若新增嵌套资源目录，同步修改 `setup.py` 的 `package_data`。
6. 如果更换真实车型，在对应厂商包中另行更新机器人描述、TF、footprint、控制器/运动学和设备启动配置。
7. 部署后与 RViz 对照模型朝向、轮距、雷达挂载和 AMCL 位姿，再安排运动测试。

高面数 STL 主要增加浏览器下载、解析和 GPU 负担。Web 展示可使用外观等价的低面数副本，但应保留原始 URDF 和变换依据。

## 10. NAV-only 运行方式

### 10.1 与厂商全量 launch 的区别

厂商 `wheeltec_nav2.launch.py` 会同时包含：

- `turn_on_wheeltec_robot.launch.py`，启动底盘链路。
- `wheeltec_lidar.launch.py`，启动雷达。
- IMU processor、NAV2 bringup 和 waypoint。

项目的 `wheeltec_nav2_only.launch.py` 只包含：

- `nav2_waypoint_cycle`。
- `imu_processor.launch.py`。
- `wheeltec_nav2/bringup_launch.py`。

因此，当 base/lidar 已由 Web 的 systemd 服务启动时，必须使用 NAV-only。它不会替代底盘、雷达，也不会自动设置 AMCL 初始位姿。

### 10.2 推荐启动顺序

1. 车辆静止，实体急停和现场看护到位。
2. 启动 `station-web.service`。
3. 在 Web 中启动 base、lidar。若要让 A/B/C 完成完整到站，camera 必须在粗导航成功前就绪；只做地图/NAV 观察时可关闭，精停结束后也应停止以降低负载。
4. 验证 `/scan` 与 `odom_combined -> base_footprint`。
5. 手工启动 `ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py`。
6. 在连接同一车辆网络、安装 ROS 2 Humble/RViz 的 PC、虚拟机或板卡上，设置与板卡一致的 `ROS_DOMAIN_ID` 和 RMW，加载 `<S100_AGV仓库路径>/config/wheeltec.rviz`。
7. RViz Fixed Frame 设为 `map`，人工设置初始位姿。当前 AMCL `set_initial_pose: False`，NAV-only 不会自动设置。
8. 验证 `/amcl_pose` 和 `map -> odom_combined`。
9. 最后才允许发送站点任务或进行运动测试。

若在步骤 4 之前启动 NAV2，常见表现是等待 `odom_combined`、AMCL 不输出、地图中无激光或 RViz 初始位姿无反应。

## 11. 部署、配置安装与回滚

### 11.1 增量部署脚本

`scripts/deploy-to-board.ps1` 默认连接 `wheeltec@192.168.100.1`，使用 `$HOME\.ssh\s100_agv_ed25519`，并执行：

1. 检查 SSH key；默认检查两个源码目录，`-WebOnly` 时只检查 `simple_follower_ros2`。
2. 在板卡把两个已有包归档为 `~/s100-backups/source-<timestamp>.tar.gz`。
3. 默认合并复制两个源码目录；`-WebOnly` 只复制 Web/到站包。
4. `-Build` 使用真实 ROS 包名执行定向 colcon build。

脚本不会部署 `deployment/`，不会安装依赖，不会删除板卡残留文件，也不会重启服务。

只部署并构建 Web/到站包：

```powershell
.\scripts\deploy-to-board.ps1 -WebOnly -Build
```

部署两个源码目录并构建两个真实 ROS 包：

```powershell
.\scripts\deploy-to-board.ps1 -Build
```

脚本备份步骤要求板卡上两个源码目录都已存在，因此不能用于裸板或空工作区首装。

### 11.2 首次安装 systemd/sudoers

上传 `deployment/systemd/` 中四个 service 和 `s100-module-control` 后，在板卡先验证再安装：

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
  /tmp/s100-systemd/s100-camera.service

sudo install -o root -g root -m 0644 \
  /tmp/s100-systemd/station-web.service \
  /tmp/s100-systemd/s100-base.service \
  /tmp/s100-systemd/s100-lidar.service \
  /tmp/s100-systemd/s100-camera.service \
  /etc/systemd/system/

sudo install -o root -g root -m 0440 \
  /tmp/s100-systemd/s100-module-control \
  /etc/sudoers.d/s100-module-control

sudo visudo -cf /etc/sudoers.d/s100-module-control
sudo systemd-analyze verify \
  /etc/systemd/system/station-web.service \
  /etc/systemd/system/s100-base.service \
  /etc/systemd/system/s100-lidar.service \
  /etc/systemd/system/s100-camera.service
sudo systemctl daemon-reload
sudo systemctl disable \
  s100-base.service s100-lidar.service s100-camera.service
sudo systemctl enable station-web.service
```

只启用 Web 服务。`disable` 未使用 `--now`，只取消三个模块的开机启用状态，不停止当前进程；模块保持按需启动，避免上电后底盘/传感器在无人确认时自动运行。

手动驾驶实车配置应单独安装到运行用户目录，不要把现场速度参数写进前端：

```bash
install -d -m 0700 ~/.config/s100
install -m 0600 /tmp/teleop.json ~/.config/s100/teleop.json
```

环境变量优先于该文件。修改配置后需在车辆停止、无人持有租约时重启 `station-web.service` 并重新核对页面输出模式。`deploy-to-board.ps1` 不会复制 `deployment/teleop/`，首次安装需显式上传。

### 11.3 静态验收

不发送运动命令即可完成：

```bash
sudo systemctl restart station-web.service
systemctl status station-web.service --no-pager
journalctl -u station-web.service -n 100 --no-pager
curl -fsS http://127.0.0.1:8088/api/health
ss -ltn | grep ':8088'
ros2 pkg executables simple_follower_ros2 | grep station_web
```

### 11.4 回滚边界

部署归档只包含两个源码包。它不包含：

- `/etc/systemd/system` 与 sudoers。
- AP、NetworkManager、hostapd 或防火墙。
- 时间同步和 SSH authorized keys。
- `build/`、`install/`、`log/`。

恢复前先把归档解压到临时目录检查。不要把未知归档直接覆盖工作区，也不要在运行中的节点上替换源码。

### 11.5 板卡源码回收脚本

`scripts/backup-from-board.ps1` 实际会使用 `robocopy /MIR` 把板卡两个包镜像回 Git `board/`。它可能删除仓库中板卡不存在的文件，所以应称为“有意回收板卡侧变更”，而不是日常只读备份。

使用前必须：

1. 确认 Git 工作树干净；不要随意使用 `-Force`。
2. 确认板卡源码确实是需要保留的新版本。
3. 完成后逐文件审查 `git status` 和 `git diff`。
4. 不把板卡 `build/install/log/backups` 或凭据带回仓库。

## 12. PC 校时与诊断

### 12.1 校时

仓库包含 Windows 校时脚本和板卡侧受限命令配置。设计目标是在板卡无稳定外网时，由 PC 定时把可信时间推送到板卡，并更新 RTC，使 ROS 日志、DDS 监控和现场问题时间线可对齐。

仓库只保存脚本和示例配置，不保存私钥，也不代表 Windows 计划任务已经安装。验证计划任务和日志时应在目标 PC 本地执行，不把运行日志提交到 Git。

### 12.2 DDS 诊断

`pc/diagnostics/` 是遗留的交互诊断工具集，不是纯只读监视器：`dds_monitor.py` 可启动抓包，`dds_monitor_pc.py` 还包含远程启动组件和强制结束 ROS 进程的快捷操作，并采用了弱化主机校验及临时 askpass 的兼容逻辑。活动车辆上禁止使用其中的 start/kill 操作；使用前必须逐项审查命令，抓包、临时凭据文件和日志不得提交仓库。

日常排查优先直接运行以下只读命令：

```bash
ros2 topic info -v /scan
ros2 topic hz /scan
ros2 topic hz /amcl_pose
ros2 run tf2_ros tf2_echo map odom_combined
ros2 run tf2_ros tf2_echo odom_combined base_footprint
top -H
ss -s
```

同时观察 `journalctl` 和网卡错误计数。避免直接启动高带宽桥接服务，因为这会改变待诊断系统的负载。

## 13. 性能设计与 CPU 满载规避

历史记录表明，NAV2、相机、ArUco 和 PC 可视化并发时，瓶颈并不只在 CPU：相机重连、高帧率图像、无线 AP 带宽、DDS 队列和 UDP 缓冲都会相互放大。

当前 Web 设计遵守以下约束：

- 雷达与位姿只保留最新值，不建立历史队列。
- `/scan` 最多 360 点、Web 最多 10 Hz。
- 没有可视化客户端时跳过 scan/pose 的抽样、数值转换、缓存更新和 WebSocket 发送；ROS 订阅/反序列化仍保留。
- 浏览器后台和暂停状态关闭 visual WebSocket。
- 状态、可视化和手动驾驶使用独立 WebSocket，避免渲染卡顿直接阻塞状态流。
- 手动驾驶只保存最新离散意图，100 ms 有界发送周期、30 条/秒限流和 300 ms 看门狗，不积累速度历史。
- 地图和模型在浏览器解析，不占板卡 ROS 计算。
- 相机在需要完成 A/B/C 视觉精停时启动，并且必须在粗导航成功前就绪；精停结束后停止，避免 Astra 不必要地高帧率运行。

这些边界降低风险，但还需要在板卡上做联合负载验收。至少记录：

- `station_web`、ArUco、NAV2、相机驱动的 CPU 和线程占用。
- `/scan`、`/amcl_pose` 频率与 DDS 丢包。
- 内存是否随时间单调增长。
- UDP `RcvbufErrors` 是否持续增加。
- 一台与多台浏览器打开/关闭时的负载差异。

## 14. 相机流后续设计

视频必须与控制和雷达可视化分离，视频卡顿或编码崩溃不能移除 Web 控制面。

### 14.1 第一阶段：独立 MJPEG 诊断流

建议建立独立 `s100-camera-stream.service`：

```text
CompressedImage 或原始 Image
  -> 最新帧缓存 depth 1
  -> 5 FPS 限流
  -> JPEG 直接透传或统一编码一次
  -> HTTP multipart MJPEG
  -> 浏览器 <img>
```

初始建议：`320x240` 或 `640x480`、5 FPS、JPEG 质量 65 到 75、最多 2 个客户端、无客户端停止编码。禁止把图片 Base64 放入 JSON，禁止为每个客户端重复编码。

### 14.2 第二阶段：硬件 H.264 + WebRTC

当目标变为 10 到 20 FPS、低延迟或多客户端时，再评估 RDK X5 硬件 H.264 和 GStreamer WebRTC。先验证 V4L2/GStreamer 硬件插件及相机实际帧率，不建议用 Python 软件 H.264 编码重现 CPU 满载。

## 15. 测试状态与已知风险

### 15.1 已完成的非实车检查

2026-07-25 审计完成了源码静态检查、Python/JavaScript 语法检查、模拟 HTTP/API 和浏览器桌面/移动布局测试。地图、模型和雷达渲染在模拟数据下可工作；任务、模块、日志和错误提示的主要路径可用。

2026-07-28 完成了 Web 手动驾驶状态机、实车配置门、前后端互斥和板卡定向构建。最终本地复测为 19 项 Python 测试、8 项前端/运行时测试及 3 个 JavaScript 语法检查通过；全新板卡页面加载 `v=20260728-2` 后“手动驾驶”入口可用，未出现新脚本错误。自动部署与验证过程未发送非零速度，用户反馈网页方向按钮可用，但键盘路径仍需按下述焦点与死人开关条件现场复核。

截至 2026-07-28，以下项目仍未完成：

- NAV2、雷达、相机、ArUco、Web 多客户端联合负载。
- 实车 AMCL 跟随、到站和精停重复性。
- 软件停止、目标取消、立即复位的真实底盘响应。
- 30 分钟以上 CPU、内存、DDS 与网络稳定性。
- 不同 PC 浏览器、输入法和键盘组合下的面板焦点行为验收。

因此当前结论是“Web 手动驾驶代码、板卡部署和页面入口已完成，方向按钮获得用户正向反馈；键盘输入与整车安全、稳定性仍需现场验收”。

### 15.2 P0 阻断项

| 风险 | 当前问题 | 需要的修复方向 |
|---|---|---|
| 软件停止不独占速度 | NAV2 与 StationController 可同时发布 `/cmd_vel`。 | 增加高优先级 `twist_mux` 或底盘门控，接入硬件停止反馈。 |
| NAV 回调无代次隔离 | 旧目标迟到回调可能覆盖新任务状态。 | 为目标分配 generation/UUID，只处理当前目标回调。 |
| 普通队列可延迟停止 | 无界 FIFO 且普通导航请求会同步等待 NAV2。 | 停止走独立优先路径；普通队列有界、去重、限量消费。 |

P0 完成前，不得把 Web 软件停止称为可靠急停，也不得安排无人值守运动。

### 15.3 主要 P1 风险

- 控制 API 和 WebSocket 无认证、Origin/CSRF 校验与权限分级。
- ArUco 子进程与 Web 控制服务强耦合。
- WebSocket 和模块轮询客户端数量没有上限。
- 外部设备进程检测依赖进程名，可能误判或重复启动。
- 精停完成只检查纵向距离，没有同时约束横向与航向；纵向阈值只有 0.27 m 上限，没有目标距离下限。
- visual WebSocket 断开后旧点云的“实时”提示可能滞留。
- 后端接受非法 AMCL 数值，并把空 frame 当作 `map`。
- 手动驾驶的底盘就绪目前以 `/odom` 发布者为代理，不能证明底盘确实订阅 `/cmd_vel`。
- 键盘采用面板局部焦点以降低误触风险，但不同浏览器的焦点与输入法行为仍需现场验收。

完整证据和修复优先级见 [S100 AGV 稳定性与安全审计](S100_AGV_AUDIT_2026-07-25.md)。

## 16. 验收清单

### 16.1 无运动验收

- [ ] Git 变更只包含预期文件，没有凭据、日志、抓帧或敏感地图。
- [ ] 三个 Python 入口通过 `py_compile`。
- [ ] `app.js`、`teleop.js` 和 `visualization.js` 通过 `node --check`。
- [ ] 两个 ROS 包使用真实包名成功构建。
- [ ] 四个 systemd unit 通过 `systemd-analyze verify`。
- [ ] sudoers 通过 `visudo -cf`。
- [ ] `station-web.service` 稳定运行，`/api/health` 正常。
- [ ] 页面显示正确 Teleop 输出模式；在底盘和 NAV2 停止时确认无人持有租约。
- [ ] 两个浏览器竞争租约、失焦、切后台和断网均会释放控制权。
- [ ] Web 只在受信任 AP 可达，没有暴露到非预期接口。
- [ ] base/lidar/camera 均能独立启动、停止和读取日志。
- [ ] `/scan` 与 `odom_combined -> base_footprint` 正常。
- [ ] NAV-only 启动后 `/amcl_pose` 和 `map -> odom_combined` 正常。
- [ ] Web 地图、模型、雷达点与 RViz 对齐。
- [ ] 暂停或隐藏页面后 visual WebSocket 关闭，负载下降。

### 16.2 运动验收

仅在修复 P0、车辆架空或具备安全测试场地、实体急停和现场看护时执行：

- [ ] A/B/C 每站重复粗导航，记录成功率和最终误差。
- [ ] ArUco 可见、短时丢失、连续丢失和错误标签场景。
- [ ] 精停距离、横向误差、航向误差和机械对接容差。
- [ ] 导航中取消、软件停止、取消确认前复位和服务重启。
- [ ] 停止锁定期间底盘输入端不存在任何非零速度。
- [ ] 一台和多台浏览器下控制响应时间符合现场要求。
- [ ] 网页方向按钮与 `Space + W/A/S/D` 分别测试，记录浏览器、输入法和焦点状态。
- [ ] 连续运行至少 30 分钟，CPU 不持续满载、内存不单调增长、UDP 错误不持续增加。

## 17. 故障排查

| 现象 | 检查路径 |
|---|---|
| `station-web` 重启循环 | `journalctl -u station-web.service`；重点检查 `aruco_ros`、aiohttp、NumPy 和工作区 source。 |
| Web 端口不通 | unit 状态、`ss -ltn`、AP 地址、防火墙和接口路由。 |
| 模块启动权限失败 | `/etc/sudoers.d/s100-module-control`、`visudo -cf`、systemctl 路径。 |
| 模块显示 external | 检查是否有人手工启动相同厂商 launch；不要重复启动。 |
| `/scan` 无发布者 | `s100-lidar.service` 日志、雷达设备权限与厂商 launch。 |
| RViz 无点云 | `/scan`、Fixed Frame、`odom_combined -> base_footprint`、laser TF。 |
| 设置初始位姿无反应 | NAV/AMCL 是否运行、地图是否一致、`map -> odom_combined` 是否建立。 |
| Web 模型停住 | `/amcl_pose` 是否更新；页面显示“待更新”时检查定位链路。 |
| Web 模型跳原点/跳变 | 直接记录 `/amcl_pose` 和 TF；区分后端非法值、AMCL 跳变和前端显示。 |
| 雷达点固定偏移 | `laser.offset`、URDF/静态 TF、地图 origin/resolution。 |
| 开相机后 CPU 高 | 相机真实帧率、ArUco 处理率、重复相机节点、DDS 带宽。 |
| NAV 等待 odom | 先启动 base，检查 EKF 与 `odom_combined`。 |
| `-Build` 找不到包 | 使用修正后的脚本；源码目录是 `wheeltec_robot_nav2`，真实 ROS 包名是 `wheeltec_nav2`。 |
| 手动驾驶入口灰色 | 确认顶部状态已连接；刷新到 `v=20260728-2`，检查 `app.js`/`teleop.js` 是否同版本及浏览器控制台错误。 |
| 点击手动驾驶后被拒绝 | 确认 base 已启动、NAV2 已停止、状态为 `IDLE/DOCKED`、急停已复位且没有其他页面持有租约。 |
| 网页方向按钮有效但键盘无响应 | 确认面板显示控制权已获取，点击面板重新聚焦，切英文输入法，并持续按住 `Space + W/A/S/D`；不要点击三维画布。 |
| 页面意图变化但车辆不动 | 检查 live 配置、`/cmd_vel` 订阅者和底盘驱动；不得通过提高速度绕过诊断。 |
| 部署后旧文件残留 | `scp -r` 不删除文件；比对后制定明确清理清单。 |

## 18. 维护原则与路线图

### 18.1 维护原则

1. Git 仓库是源码真值，板卡是部署目标。
2. 每次部署前先创建板卡源码归档，部署后不自动重启服务。
3. NAV 保持手工启动，直到有经过现场验证的固定地图和初始位姿流程。
4. 任何改变 AMCL、`odom_combined`、DDS QoS 或硬件 launch 的操作都需要单独验证。
5. 可视化必须保持有界：最新值、低频、低点数、无客户端跳过耗时处理和发送。
6. 安全控制和视频/可视化分故障域；显示功能失败不能带走停止入口。

### 18.2 优先路线图

1. 修复三个 P0 安全阻断项，并补齐状态机/竞态自动测试。
2. 修复 `deploy-to-board.ps1 -Build` 的真实包名，并补充首次安装脚本或显式 preflight。
3. 拆分 ArUco 与 Web 服务，限制客户端和模块轮询。
4. 为控制面加入 AP 接口限制、认证、Origin/CSRF 与复位权限。
5. 完成板卡 CPU/DDS/多客户端和 30 分钟稳定性验收。
6. 补齐 `package.xml` 依赖、许可证和前端嵌套资源打包规则。
7. 实现独立、限流的相机流，再评估硬件 H.264/WebRTC。

## 19. 参考文档

- [README 与快速上手](../README.md)
- [部署与备份（2026-07-23 历史说明，构建命令以本文为准）](DEPLOYMENT.md)
- [当前状态（2026-07-23 历史快照）](CURRENT_STATE.md)
- [Web 3D 可视化指南（2026-07-23 设计背景，资源与坐标限制以本文为准）](WEB_3D_VISUALIZATION.md)
- [稳定性与安全审计](S100_AGV_AUDIT_2026-07-25.md)
- [Web 手动驾驶原型总结（2026-07-27）](2026-07-27.md)
- [Web 手动驾驶部署总结（2026-07-28）](2026-07-28.md)
- [传感器可视化交接](HANDOFF_2026-07-23_SENSOR_VISUALIZATION.md)
- [2026-07-22 日期记录](2026-07-22.md)
- [2026-07-25 技术总览历史稿](2026-07-25.md)
- [NAV 与 PC 可视化配置](../board/wheeltec_robot_nav2/Foxglove_PC导航配置指南.md)
