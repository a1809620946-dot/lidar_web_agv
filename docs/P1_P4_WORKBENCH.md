# P1–P4 一体化工作台实现说明

> 状态：代码与离线测试完成；**板卡已 colcon build、systemd 实装、完成静止与浏览器验收**（见 §9–§13）。
> 尚未做的是实车运动验收（旋转/直行/逐点/障碍暂停/取消/急停/精停），需现场另行授权。
> 本文不替代 `AGENTS.md` 的安全约束，也不把软件急停当成硬件安全回路。

## 1. 结构

```text
simple_follower_ros2/
├─ station_web.py          组合根：ROS 线程、HTTP 线程、启动/停止
├─ station_demo.py         StationController：命令消费、Nav2 代次、任务/初始位姿/保存地图
├─ map_data.py             PGM/YAML 校验、occupancy 几何
├─ topology.py             图校验、Dijkstra、路线编译、走廊/旋转净空
├─ data_store.py           SQLite、地图/图 revision、任务快照、事件、备份
├─ aruco_service.py        独立 ArUco 进程
├─ camera_stream.py        独立 MJPEG 服务
├─ auth_tool.py            板卡本地账号/角色配置
├─ web_backend/
│  ├─ app.py               aiohttp 路由、认证中间件、REST/WS
│  ├─ security.py          viewer/operator/admin、会话、CSRF、Origin/Host
│  ├─ control.py           ControlArbiter、ModeManager、profile 单元/readiness
│  ├─ commands.py          有界 CommandBus、停止优先
│  ├─ state.py             revisioned SharedStatus
│  ├─ modules.py           固定白名单 SystemdGateway + profile 控制
│  ├─ site_service.py      地图/图/任务/模式/初始位姿协调
│  ├─ pose_gate.py         切图后新 AMCL 位姿门控
│  ├─ diagnostics.py       内存/负载/磁盘
│  ├─ camera.py            有界最新帧缓存
│  └─ streams.py           scan/pose 有界缓存
└─ web/
   ├─ auth.js              登录/会话/CSRF helper
   ├─ workbench.js         建图、地图、拓扑、任务、诊断工作台
   └─ workbench.css
```

## 2. 模式与 profile

| 模式 | 单元 | 说明 |
|---|---|---|
| `IDLE` | 无 | 只读、地图/图编辑；不允许任务 |
| `MAPPING` | `s100-slam.service` | SLAM + map saver；保存候选地图 |
| `LOCALIZATION` | `s100-localization.service` | map_server + AMCL，不含 Nav2 controller |
| `TOPOLOGY` | 同 localization | 拓扑任务、WaypointPilot、精停 |
| `LEGACY_NAV` | `s100-nav2.service` | 旧 Nav2；`waypoint_cycle` 默认关闭 |

`ModeManager` 在任何 systemd 操作之前检查：急停、活动任务、运动所有者、base/lidar readiness。profile 单元只能通过 `deployment/systemd/s100-module-control` 的精确 sudo 白名单启停。

## 3. 数据与任务

- 运行期权威数据：`~/s100_data/state.db`（可用 `S100_DATA_DIR` 覆盖）。
- 地图：`maps/<id>/<revision>/map.yaml + map.pgm`，导入只产生 candidate；激活会写 `exports/active_map.yaml` 并清空定位确认。
- 图：整图保存，`base_graph_revision` 冲突返回 409；节点/边保留 revision 历史。
- 任务：保存编译后的不可变快照，绑定 map/graph revision 和路线 hash；启动时再次核对。
- 路线：Dijkstra + 有向边；`validate_route_geometry` 按半网格采样检查机器人半径 + margin 的走廊，并检查每个节点 360° 旋转净空；不安全路线只能预览，不能创建任务。
- 执行仍使用 `WaypointPilot` 的 `ALIGN → DRIVE → HOLD → FINAL_ALIGN`，没有 FollowPath、NavigateThroughPoses 或 MPPI。

- 建图页通过 `/ws/map` 显示最新 `/map`（单客户端，无客户端时不序列化）；保存候选地图走 map_saver。

## 4. 初始定位门控

1. 激活地图：`PoseGate.require(map_id, revision)`，`pose_required=true`。
2. `POST /api/v1/localization/initial-pose` 必须带活动 map id、revision、有限 x/y/yaw、`confirm:true`；先要求 LOCALIZATION/TOPOLOGY 和 AMCL 就绪。
3. 命令经 CommandBus 进入 ROS 线程，发布 `/initialpose` 并清空旧 AMCL 时间戳。
4. 只有此后收到的新 `/amcl_pose` 才使 `pose_confirmed=true`；旧位姿不能解锁任务。

## 5. 认证与角色

- 配置：`~/.config/s100/auth.json`，0600，不进 Git；`auth_tool set-user`。
- 会话：HttpOnly + SameSite=Strict cookie；修改请求要求 CSRF token 和受信任 Origin；可配置 Host 白名单。
- 角色：viewer 只读/软件急停；operator 任务、图、定位、手动驾驶、地图；admin 模块/profile/备份/复位。
- 没有配置文件时默认 `auth_enabled:false`；生产必须设置 `STATION_AUTH_MODE=required`。

## 6. 诊断、相机与旧 Nav2

- `GET /api/v1/events`、`/api/v1/diagnostics`、`/api/v1/export`、`POST /api/v1/backup`。
- `s100-camera-stream.service` 独立读取压缩图像，最多 2 个客户端，端口 8090；没有客户端时不更新帧缓存。
- `wheeltec_nav2_only.launch.py` 和 `wheeltec_nav2.launch.py` 的 `waypoint_cycle` 改为 `start_waypoint_cycle`，默认 `false`。
- `deployment/systemd` 新增 `s100-slam.service`、`s100-localization.service`、`s100-nav2.service`、`s100-camera-stream.service`。

## 7. 离线验收

已在 Windows/Python 3.14 执行：

```powershell
cd board/simple_follower_ros2
python -m pytest test -q --ignore=test\test_flake8.py --ignore=test\test_pep257.py --ignore=test\test_copyright.py
node --test test\test_teleop_frontend.mjs test\test_teleop_runtime.mjs
```

覆盖：命令队列容量/停止优先/限量消费、revision、systemd argv、ArUco 隔离、认证/CSRF/角色、图算法、occupancy、地图/图 revision、任务快照、初始定位门控、profile 配置、诊断和相机帧缓存。

## 8. 仍需板卡/实车完成

- `colcon build --packages-select simple_follower_ros2 wheeltec_nav2 --symlink-install`。
- 在静止车辆上验证 `s100-slam.service`、`s100-localization.service`、`s100-nav2.service` 的实际 node/lifecycle/TF 行为；本文只验证了配置文本和纯逻辑。
- `systemd-analyze verify`、sudoers 实装、地图上传/激活、AMCL 新位姿门控的浏览器端到端。
- 真实 `/map` 建图保存、ArUco/相机压缩话题、profile 切换的 readiness 与重复 `/cmd_vel` publisher 检查。
- 资源配置和慢客户端 soak；任何实车运动必须另获明确授权。

## 9. 板卡静止验收（2026-10-30）

车未移动，未发 `/cmd_vel`、未发任何目标点。已完成：

- 部署 + `colcon build`（两包约 12 s）；板卡 pytest 126 passed，`visudo -cf` 与
  `systemd-analyze verify` 通过，Python/flake8 通过。
- 影子 `station_web`（8089，独立数据目录 + 临时 auth）上 36 项 HTTP 检查全过：登录/会话/CSRF/角色、
  地图上传/激活、`pose_required`、初始位姿门控、图 revision、路线规划、任务在 IDLE 下被拒绝。
- systemd/sudoers 已实装（仅 station-web enable）；base/lidar/camera 单元未改。
- 新地图导入并激活（`site_20261029` rev1），`localization` profile 起 map_server + AMCL，
  `/map` 与文件一致，初始位姿后出现 `map→odom_combined`；`legacy_nav` 也能正常起停。
- `camera_stream` 已修 SIGTERM 干净退出并实测 `/health`、`/stream`；`aruco_service` 可启动（默认 0.1 m / 582）。

本轮修掉的真实缺陷：

1. launch 把 `false` 当 Python 表达式求值 → `NameError`，`localization_only` 与
   `wheeltec_nav2_only`/`wheeltec_nav2` 都会起不来；已全部改为 `False` 并加测试断言。
2. 定位门控只在内存：重启 `station_web` 后 `pose_required` 丢失；现在启动时按活动地图重新 `require()`。
3. `status.active_map_id` 重启后为空；现从活动地图回填。

仍待：认证启用、ArUco/相机实帧、建图页与拓扑页的浏览器端到端、站点标定、实车运动验收。

## 10. 前端修复（2026-10-30 下午，真实浏览器验收）

- 三维底面改为跟随活动地图（原来写死 `assets/WHEELTEC.pgm`），并常驻显示“地图 id · rN”。
- 拓扑画布支持滚轮缩放、拖拽平移、适应复位、光标坐标读数；节点坐标 = 活动地图
  `origin + 像素 × resolution`，仍存 `map` 坐标系。
- 诊断页改为可读字段（时间/运行时长/负载/内存/磁盘/模式/控制权/地图/门控/cmd_vel/profile），
  切换页签立即刷新。
- `/ws/map` 客户端满时改为握手后 1013 关闭；补 favicon；控制台无 404/503 报错。
- 新增 `scripts/ui_smoke_test.mjs`：无头 Edge/Chrome + CDP 真实操作页面，10 项检查全过
  （含切图 r1→r2→r1、缩放、加点坐标、控制台异常）。

## 11. 拓扑实时对齐（lidar_web，2026-10-30 晚）

按 `lidar_web/docs/01–05` 实施，落在现有工作台里，不新增服务：

- **单连接**：新增 `web/live.js`（引用计数、页面隐藏断开、指数退避重连）。
  三维视图与拓扑叠加层共用这一条 `/ws/visual`，服务端只看到 1 个视觉客户端。
- **点云全量**：`MAX_SCAN_POINTS` 360 → 560，N10Plus 540 点 `stride=1` 原样下发；
  前端缓冲同步改为 560。
- **投影**：新增 `web/geometry.js`，固定 `laser` 约定（`base_link→laser` 平移
  `0.089, 0.001`、yaw 0）。若帧名变成 `laser_link`（相差 180°）则拒绝绘制并提示，
  不再静默画错。
- **交互**：拓扑页新增「实时对齐 / 点云密度 / 设置初始位姿 / 定位到车 / 跟随车」，
  图例显示点云、车体、线数与状态；「设置初始位姿」为拖拽 + 二次确认 + 等新
  `/amcl_pose`，确认前不发请求。
- **静止位姿**：AMCL 在车不动时不会周期性重发 `/amcl_pose`，`pose.stale` 阈值由 5 s
  改为 30 s，避免标定页常驻“位姿已过期”。
- **诊断**：`/api/v1/diagnostics` 增加 `visual.clients / scan_clients / pose_clients`，
  用于验收“页面关闭后客户端归零”。
- **定位门控（现场反馈修复）**：localization 未启动时后端 409，错误原先只写页面顶部
  且被 `/ws/status` 覆盖，看起来“点确认没反应”。现在拓扑页有定位门控条与一键
  「启动 localization」，确认条内联报错，并在发送前拦掉注定失败的请求。
- **拓扑编辑（现场反馈修复）**：图变更即清路线预览并复位属性面板；边可点选/删除，
  删点连带删边；A↔B 双向边各偏移 6 px 画成两条平行箭头；节点按后端同口径显示
  13×13 格（≈0.65×0.65 m）旋转净空方块，压障碍变红并显示“不足”。
  `GET /api/v1/graph` 返回 `limits`，净空报错附带格数与尺寸。
- **拓扑双向连线（2026-10-31）**：建完 A→B 后起点自动接续到 B，点 A 即生成 B→A；
  工具栏「双向」一次建两条；支持节点拖拽连线、黄色橡皮筋预览、起点双环/悬停绿环；
  边属性显示「单向 → / 双向 ⇄」并提供「补反向边 / 删除反向边」。
  详见 `lidar_web/docs/11_双向连线_20261031.md`。

验收见 `docs/WEB_LIDAR_OVERLAY.md` 与 `lidar_web/docs/06_实施记录.md`。
浏览器端到端 **58/58**（TOPOLOGY，含双向连线与新建空图；localization 模式或
`/ws/map` 被其他页面占用时按条件跳过）；
真实雷达+AMCL 初始位姿闭环通过；双客户端 5 分钟 soak 9/9（9.2 fps/客户端、
p95 114 ms、CPU +4.6% 单核、RSS 0 增长、9 次重连全恢复）。

## 12. 2026-10-31：开机自启、自检页、模块接口

| 变更 | 说明 |
|---|---|
| 底盘/雷达自启动 | `station_web` 在 HTTP 就绪 3 s 后通过同一套 `SystemdGateway` 启动 `s100-base`/`s100-lidar`；两单元在 systemd 里仍是 `disabled`，日志 `[station_web] autostart base: running`。开关 `STATION_AUTOSTART_MODULES`（默认 `base,lidar`，空=关闭）。 |
| 页面入口 | 工作台右上角常驻 **底盘/雷达就绪** 徽标；未就绪时出现 **「启动机器人」** 按钮（admin），走模块接口。 |
| 模块接口 | `/api/modules/...` 全部增加 `/api/v1/modules/...` 别名（start/stop/restart、all、logs）。 |
| 自检页 | 新增 `GET /status`：纯 HTML、无 JavaScript，公开；显示服务时间、运行时长、**部署版本**、模式、底盘/雷达、地图/AMCL、活动地图、定位门控、`/cmd_vel` 发布者、自动启动模块、最近消息。 |
| 健康检查 | `/api/health`、`/api/v1/health` 增加 `base_available`、`lidar_available`、`uptime_seconds`、`autostart_modules`、`build`（`web/index.html` 的部署时间）。 |
| 时钟 | 板卡 RTC 之前是 2000-01-01，`restore-time.service` 未执行；已用 `scripts/sync-board-time.ps1`（走白名单 `s100-set-time`）改正并写回 RTC。见 [`BOOT_AND_TIME.md`](BOOT_AND_TIME.md)。 |

验收：`ui_smoke_test` 44/44（新开机、无 `/map` 发布者时画布帧检查按场景跳过），
`--robot-cycle` 48/48（停掉 base/lidar → 点「启动机器人」→ 两项恢复）。

## 13. 2026-10-31：拓扑双向连线与连接交互

| 变更 | 说明 |
|---|---|
| 自动接续 | A→B 建好后 `connectFrom` 自动切到 B；继续点 C = B→C，点回 A = B→A |
| 双向复选 | 工具栏「连接有向边」右侧新增「双向」，一次建立 A→B 与 B→A |
| 拖拽连线 | 从节点按住拖到另一节点即可建边；<4 px 视为点击，松在空白处取消 |
| 橡皮筋预览 | 起点黄色双环、悬停绿环、跟随鼠标的黄色虚线与箭头；双向模式预览两条 |
| 边属性 | 显示「单向 → / 双向 ⇄」；「补反向边」「删除反向边」按状态显隐 |
| 结束路径 | Esc / 右键 / 空白处 / 点起点自己；切页签、重载、删点、切图自动清理 |
| 后端 | 不改；`topology.py` 本就允许 A→B 与 B→A 共存，新增反向边路由测试 |

验收：板卡浏览器 **58/58**（2 项 localization 模式跳过；`/ws/map` 被占用时 56/56）；
独立探针 26/26；离线 `pytest` 161 passed、`node --test` 24 passed。详见
[`lidar_web/docs/11_双向连线_20261031.md`](../../lidar_web/docs/11_双向连线_20261031.md)。

## 14. 2026-10-31：静止定位漂移修复（EKF 航向）

| 变更 | 说明 |
|---|---|
| 现象 | 车静止时点云缓慢转/跳；`n3→n1` 成功 9 分钟后，`n1→n3` 报“距起点 0.39m > 0.35m 容差” |
| 根因 | 厂商 EKF 融合 IMU 绝对 yaw + 陀螺 yaw 角速度；IMU z 零偏约 `+0.0008 rad/s`，`odom_combined` 以 `0.07 rad/min` 漂，AMCL 跟随 |
| 修复 | `turn_on_wheeltec_robot/config/ekf.yaml` 的 `imu0_config` 15 项全 false；保留 `odom0_config` 的 `vx/vy/vyaw` |
| 工具 | `scripts/patch_ekf_heading.py`（幂等、自动备份、校验 `odom0_config[11]`）；`scripts/patch-ekf-heading.ps1`（检查/应用/重启） |
| 静止验证 | 30 s / 2 min：`/odom`、`/odom_combined`、`/amcl_pose`、TF 全部 `0.0000`；n1 附近位姿距 n1 约 `0.011 m` |
| 状态栏 | 初始位姿后的第一个 `/amcl_pose` 把“等待新的 AMCL 位姿”改为“AMCL 位姿已更新” |
| 待现场确认 | 航向来源从 IMU 改为轮式里程计，小幅转向/直行需用户测试 |

详见 `docs/WEB_LIDAR_OVERLAY.md` §2.3 与
[`lidar_web/docs/12_静止定位漂移_20261031.md`](../../lidar_web/docs/12_静止定位漂移_20261031.md)。
