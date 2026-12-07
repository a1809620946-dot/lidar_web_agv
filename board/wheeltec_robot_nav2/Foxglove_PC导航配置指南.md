# WHEELTEC S100_diff · Nav2 + Foxglove 排障交接文档

> 本文档供 **PC 端 AI** 阅读执行。板卡（WHEELTEC S100_diff，ROS2 Humble）只负责跑命令、回贴日志；所有判断/配置由 PC 端 AI 做。
> 工作目录：`/home/wheeltec/wheeltec_ros2`，nav2 参数包：`src/wheeltec_robot_nav2`，车型配置：`S100_diff`。
> 最近一次失败日志根目录：`/home/wheeltec/.ros/log/2026-06-30-14-26-39-530879-wheeltec-189900` 与 `component_container_isolated_201635_1782802251692.log`。

---

## 0. 当前锚定结论（一句话，最关键）

**板卡端节点全活，全部故障的唯一根因是：AMCL 从启动到关停始终没收到一次有效初始位姿 → 它就不发布 `map → odom_combined` 这条 TF → `map` 坐标系在整个 TF 树里不存在 → Foxglove 3D Fixed Frame 选 `map` 时一切数据被判无 transform → 视图全空、刷屏 TF 报错。**
所有 downstream 现象（"3D 视图什么都没有、没建图、TF 系不存在、发初始位姿没用"）都由这一条解释，无需二次归因。

证据链见 §3。PC 端 AI 的核心任务只有两件事：
1. **让 AMCL 收到一次有效初始位姿**（板卡命令行先验，再修 Foxglove 端发到对的话题/frame）。
2. **把 Foxglove 发目标的话题从 `/move_base_simple/goal` 改成 nav2 认的 `/goal_pose`**。

修完这两条，导航链即通。其余 §5 的方案-B 改动（behavior_server/local_costmap）已完成且已验证生效，不要再回退。

---

## 1. 系统拓扑（已验证）

```
launch wheeltec_nav2.launch.py
├─ nav2_waypoint_cycle            (独立进程, OK)
├─ turn_on_wheeltec_robot.launch.py
│   ├─ ImuProcessor               (OK)
│   ├─ wheeltec_robot_node        (底盘串口, 输出 /odom, OK)
│   ├─ joint_state_publisher      (OK)
│   ├─ ekf_node                   (融合 /odom+/imu -> 发布 odom_combined->base_footprint, OK)
│   ├─ robot_state_publisher      (加载 S100_diff_robot.urdf -> /robot_description, OK)
│   └─ static_transform_publisher x5  (base_footprint->base_link/laser/camera_link/gyro_link/radar, OK)
├─ wheeltec_lidar.launch.py
│   └─ lslidar_driver_node        (/scan, OK)
└─ bringup_launch.py  (nav2_bringup)
    └─ component_container_isolated  内含:
        ├─ map_server             (加载 map/WHEELTEC.yaml, Transient Local, OK)
        ├─ amcl                    (订阅 /scan,odom_combined; 发布应有 map->odom_combined, 当前卡死)
        ├─ controller_server       (MPPI FollowPath, OK)
        ├─ local_costmap           (global_frame=odom_combined, OK, 已正常 start)
        ├─ global_costmap          (global_frame=map, 因缺 map 坐标系一直 timeout)
        ├─ planner_server          (SmacPlannerHybrid GridBased, OK)
        ├─ smoother_server         (OK)
        ├─ behavior_server         (spin/backup/drive_on_heading/wait, global_frame=odom_combined, OK)
        ├─ bt_navigator            (默认 BT: navigate_to_pose_w_replanning_and_recovery, OK)
        └─ waypoint_follower       (OK)
foxglove_bridge                    (TCP ws://板卡:8765, OK, 通道一切正常)
PC Foxglove Studio                (连上了, 但面板/话题/frame 配错, 见 §6)
```

TF 树正确形态（应有）：
```
map ─(由 AMCL 发布, 当前缺这步)─> odom_combined ─(EKF)─> base_footprint ─(静态)─> base_link ─> laser
                                                                                       ├> left/right_wheel_link
                                                                                       └> camera_link, gyro_link
```
全链路只有 `map` 这一节点目前没人发，其余 4 段 EKF/静态发布者都正常。

---

## 2. 坐标系命名约定（不要搞错，否则全是坑）

| 帧名 | 谁发布 | 状态 |
|---|---|---|
| `map` | AMCL（接收初始位姿后） | ❌ 当前缺 |
| `odom_combined` | EKF (`ekf.yaml` `odom_frame: odom_combined`) | ✅ |
| `base_footprint` | 静态 TF / 底盘 | ✅ |
| `base_link` | 静态 TF (`base_to_link`) | ✅ |
| `laser` | 静态 TF (`base_to_laser`) | ✅ |
| `odom` | **不存在**（本系统用 `odom_combined`，老的 nav2 默认 `behavior_server.global_frame: odom` 是错的，已改成 `odom_combined`） | ⚠ |

**关键陷阱**：nav2 默认 `behavior_server.global_frame = odom`，本系统没有 `odom` 这帧，所以恢复行为全失败 → 旧日志里 `No Transform available ... "odom" does not exist`。方案 B 已修这条，新日志里没再出现，验证生效。

---

## 3. 已确认事实链（最新日志铁证）

### 3.1 板卡端 component_container 日志（最新 `component_container_isolated_201635_*.log`，约 2.5 分钟运行期）

**只有两类异常在刷屏，且互为因果：**

```
[WARN] [amcl]: AMCL cannot publish a pose or update the transform. Please set the initial pose...
[INFO] [global_costmap.global_costmap]: Timed out waiting for transform from base_footprint to map to become available, tf error: Invalid frame ID "map" passed to canTransform argument target_frame - frame does not exist
```

- AMCL 每 ~2 秒刷一次"请设初始位姿"。一旦它**真的收到** `/initialpose` 会立刻停止刷这条并打印类似 `initialpose received` / `Initial pose received`。日志从头到尾一直在刷 → **从未收到过一次有效初始位姿**。
- global_costmap 每 0.5 秒 timeout 一次 base_footprint→map。`map` 坐标系不存在是 AMCL 不发布这条 TF 的直接结果。一旦 AMCL 收到初值,这条 timeout 立刻停。
- local_costmap 段落完全没有刷 `map timeout`（因为方案 B 已把它的 `global_frame` 改成 `odom_combined`），证明方案 B 这条改动生效。
- 中段 `[local_costmap.local_costmap]: Message Filter dropping message: frame 'laser' at time X for reason 'timestamp earlier than all data in transform cache'` 出现过一次——TF/雷达时间戳缓存问题，AMCL 起来后会自然恢复，非必须处理。

### 3.2 foxglove_bridge 日志（最新 `foxglove_bridge_201228_*.log`）

关键几行：
```
Client ID 1 is advertising "/move_base_simple/goal" (geometry_msgs/PoseStamped)   ← 错! nav2 不收
Client ID 1 is advertising "/initialpose" (geometry_msgs/PoseWithCovarianceStamped) ← 话题名对, 但...
Advertising new channel 5 for topic "/initialpose"
received subscribe request for channel 5 from client 1
Created ROS subscription on /initialpose ... for channel 5
```
- PC 端 Foxglove 确实在向 `/initialpose` 注册 publisher，话题名看起来对。
- **但 AMCL 端从未打印任何"收到"的迹象**。两种可能：① 你在 Foxglove 里点了工具但根本没触发 publish（按钮/操作没对）；② 发布时 `header.frame_id` 不是 `map`，AMCL 直接忽略；③ 你点的是 `/move_base_simple/goal` 那个工具去发，根本没点 2D Pose Estimate。
- 绝对不是 foxglove_bridge 问题：bridge 通道建立成功、订阅建立成功。

### 3.3 底盘/雷达/EKF 全部正常
`wheeltec_robot_node`：`serial port opened` 正常；
`lslidar_driver_node`：`signal_handler` 仅在 Ctrl-C 时出现；
`ekf_node`：正常退出，无运行期错误；
`robot_state_publisher`：`got segment base_link/camera_link/laser_link/...` 全部 OK；
`static_transform_publisher x5`：base_to_link/base_to_laser/base_to_camera/base_to_gyro/base_to_radar 全部 `Spinning until stopped`。

### 3.4 launch.log
所有 `process has died` / `SIGKILL` 出现在用户 Ctrl-C 关闭之后的退场阶段，**不是运行期崩溃**。唯一运行期 python 报错是 `nav2_waypoint_cycle` 在关停时 `rcl_shutdown already called`，纯关闭噪音。

**结论**：硬件层、SLAM 层、TF 层（除 map 一段）、nav2 节点加载全部正常。唯一断点在"用户没给 AMCL 发初始位姿"这一步操作上。方案 B 修改后的板卡端代码逻辑无问题。

---

## 4. 方案 B 已改且生效的内容（不要回退）

文件 `src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml`：

| # | 位置 | 改动 | 验证状态 |
|---|---|---|---|
| 1 | L47 `amcl.set_initial_pose: True` → `False` | 关掉自动初值，改为每次手动发 `/initialpose` | ✅ 生效（现在确实在等用户发） |
| 2 | L211 `local_costmap.local_costmap.global_frame: map` → `odom_combined` | local 代价图不再依赖 AMCL | ✅ 生效（新日志 local_costmap 正常 start，无 map timeout） |
| 3 | L376-399 `behavior_server` 段取消注释 + `global_frame: odom_combined` + `transform_tolerance: 0.5` | 恢复行为不再因查 `odom` 帧失败 | ✅ 生效（新日志无 `odom does not exist`） |

`global_costmap.global_frame: map`（L269）保持不变，这是对的。

**不能回退 L47**：把它改回 `True` 会恢复"用 (0,0,0) 强制初值"的老行为，确实能让 `map` 坐标系起来、刷屏停，但只要机器人实际起点不在地图原点，AMCL 就把机器人定位到墙里，复发旧的 `Starting point in lethal space! Cannot create feasible plan` —— 也就是用户最初那个"10 次只有 1 次能动"的问题。**正确的修法是 §6 学会发对初始位姿，而不是回退。**

---

## 5. 已编译过、CMake 无需改动

- `wheeltec_nav2/CMakeLists.txt` L38-41 已 `install(DIRECTORY launch map param rviz ...)`，yaml/rviz 都会安装。
- 上一轮已跑过 `colcon build --packages-select wheeltec_nav2 --symlink-install`，install 下是软链接，以后改 yaml/rviz 不用再 build。
- 改 yaml 不需要动 CMake、不需要重新编译。

---

## 6. 修复执行计划（PC 端 AI → 指挥板卡执行）

### 6.1 阶段 A：板卡命令行验证（绕开 Foxglove，确立基线）

板卡上 nav2 刷屏期间，让板卡开第二个 SSH，逐条执行并把**每条命令的完整输出**贴回给 PC 端 AI。**所有命令都是单行、可直接复制：**

**A1. 确认关键话题都在：**
```
ros2 topic list | grep -E "/initialpose|/goal_pose|/map|/scan|/tf|/odom_combined|/robot_description"
```
期望：以上话题全部列出来。

**A2. 实时盯 `/initialpose` 流量（保持开）**
```
ros2 topic echo /initialpose
```
另开一个终端做 A3。

**A3. 命令行直接发一次初始位姿（frame=map，原点）：**
```
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}}"
```
- **A2 那个终端应该立刻打印出刚才发的消息**（说明 topic 往返正常）。
- **第一个终端（跑 nav2 的窗口）应 1~2 秒内停止刷 `AMCL cannot publish a pose...` 并可能打印一条类似 `Initial pose received` 的 INFO**。
- 把 A2、A3 + nav2 终端停刷那一瞬间前后各 20 行截图/贴出给 PC 端 AI。

**A4. 验证 `map` 那条 TF 起来了：**
```
ros2 run tf2_ros tf2_echo map odom_combined
```
期望：持续打印变换（不再 "map does not exist"）。Ctrl-C 停。

**A5. 验证 TF 树整体：**
```
ros2 run tf2_tools view_frames
```
生成 frames.pdf，把 `map -> odom_combined -> base_footprint -> ...` 树贴回。

**A6. 命令行发目标试导航：**
```
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```
期望：机器人开始动，nav2 终端出现 `Goal received`、`controller_server` 开始转。

**阶段 A 三种结局判定：**
- A3 让 AMCL 刷屏停止、A4 有 TF 输出、A6 机器人动 → **板卡端 100% OK，根因只在 Foxglove 操作**，进入阶段 B。
- A3 发完 AMCL 还在刷 → 把刷屏后 50 行 + `ros2 param get /amcl set_initial_pose`、`ros2 param get /amcl initial_pose.x` 输出贴回，AMCL 配置有更深问题（极不可能，但要查）。
- A3 停刷但 A4 仍报 map does not exist → AMCL 内部状态问题，查 `ros2 lifecycle get /amcl` 状态是否 active。

### 6.2 阶段 B：修复 Foxglove PC 端

> 阶段 A 通过后再做。目标：在 PC 端 Foxglove 里点几下能完成 §A3/A6 同样的事。

**B1. 让 Foxglove 临时能看见东西（在 map 起来前先看雷达/模型）**
- 3D 面板 ⚙ → **Frame / Fixed Frame** → 暂时选 **`odom_combined`**。
- 此时 `/scan`、`/robot_description`、`/local_costmap/costmap`、TF 树的 odom_combined 段能画出来，至少"看见"机器人。
- 等 A3 让 AMCL 出 `map` 后再切回 Fixed Frame = `map` 就能看到 `/map`、`/global_costmap/costmap`、`/particle_cloud`。

**B2. 配置「2D Pose Estimate / Publish Pose」工具发到 `/initialpose` + frame=map**
这些字段在 Foxglove 不同版本入口叫法不同（可能在 **3D 面板右上 ⚙ → Tools/Publish Topics/Interaction**，也可能在顶部工具图标的下拉里）：
- **Topic name**: `/initialpose`（**不是** `/initial_pose`、**不是** `/set_pose`）
- **Schema / type**: `geometry_msgs/PoseWithCovarianceStamped`
- **Frame**: `map`（跟随 Fixed Frame，前提是 Fixed Frame 已切回 map）
- **Covariance**（可见就填）: x/y 各 0.25，yaw 0.0685，其它 0

在 3D 视图里按住鼠标点+拖拽朝向，松开发布。**验证**：板卡 `ros2 topic echo /initialpose` 每点一次打印一条 `frame_id: map`，同时 nav2 刷屏停。即"能让 nav2 刷屏停下来的点击才是对的点击"。

**B3. 配置「2D Goal / 发目标」工具发到 `/goal_pose` + frame=map**

当前 PC 端仍在发 `/move_base_simple/goal`（nav2 不收），必须改成 `/goal_pose`。找到你当前那个发目标的工具（顶部工具栏的 Goal 图标，或在 3D 面板 ⚙ 里），改：
- **Topic name**: `/goal_pose`（**不是** `/move_base_simple/goal`）
- **Schema**: `geometry_msgs/PoseStamped`
- **Frame**: `map`

验证：板卡 `ros2 topic echo /goal_pose` 每点一次打印一条 `frame_id: map`，机器人开始动。

**B4. 找不到工具版本的兜底（最快验证）**
Topic 面板：Add panel → Topic → New Topic → 填 `/initialpose` 或 `/goal_pose` → 选对应 schema → 手填 JSON `{"header":{"frame_id":"map"},"pose":{...}}` → Publish。先用这个发一次确认链路通，再去配 3D 工具。

### 6.3 阶段 C：固化初始位姿来源

阶段 B 通了再说。二选一：
- 每次开机机器人都摆在**地图原点 (0,0) 朝向 0**：把 `param_S100_diff.yaml` L47 改回 `set_initial_pose: True`，省去手动发 initialpose。
- 起点不固定或不在原点：保持 `set_initial_pose: False`（当前），每次启动用 Foxglove §B2 点一次。

---

## 7. 给 PC 端 AI 的协作约定

- **板卡只跑命令、回贴日志**，不要让它在板卡上猜配置改动；所有 yaml/rviz 改动结论由 PC 端 AI 下发。
- 每次调板卡后让它把以下三处贴回来足够判断：
  1. nav2 启动终端最后 50 行（关键看 `amcl` 是否停止刷 `Please set the initial pose`）
  2. `ros2 topic echo /initialpose` 第一条 Quien 
  3. `ros2 run tf2_ros tf2_echo map odom_combined` 头 10 行
- 关键时序锚点：
  - `amcl: AMCL cannot publish a pose...` **停止刷** = 初值生效。
  - `map does not exist` **停止刷** + `tf2_echo map odom_combined` 有输出 = TF 通。
  - `Goal received` / `controller_server` 转起 = 导航在跑。
- **不要建议把 `set_initial_pose` 改回 True 来"消除刷屏"**，那是回退到老 bug，只是把症状从"全线空"换成"10 次只有 1 次能动"。修正确路径是 §B2 学会发对 initialpose。
- 不要建议重编 nav2 源码：yaml/rviz 已是 symlink-install，改完直接重 launch 即可。

---

## 8. 排查速查表

| 现象 | 直接查 | 解药 |
|---|---|---|
| `amcl: AMCL cannot publish a pose... please set the initial pose` 持续刷 | 没收到 `/initialpose` 有效消息 | 命令行 `ros2 topic pub --once /initialpose ...`（§A3） |
| `global_costmap: Invalid frame ID "map" ... frame does not exist` | AMCL 没发 map->odom TF | 同上，AMCL 起来后自动消失 |
| `No Transform available ... "odom" does not exist` (behavior_server) | behavior_server.global_frame 配成 odom（老 bug） | 已修复为 odom_combined（方案 B），新日志应不再出现 |
| `Message Filter dropping message 'laser' ... earlier than all data in transform cache` | 板卡/雷达时间戳缓存滞后 | 时间同步（PC/板卡 NTP 对齐），AMCL 起来后多数自愈 |
| Foxglove 3D 全空 | Fixed Frame=map 但 map 还没起来 | §B1 临时换 odom_combined；AMCL 起来后切回 map |
| Foxglove 点目标无反应 | 发错话题 /move_base_simple/goal | §B3 改成 /goal_pose + frame=map |
| 机器人模型飘到原点 | /robot_description 或 /tf 缺 base_footprint->base_link | `ros2 topic echo /robot_description --once`、`view_frames` 查 |
| 10 次发目标只有 1 次能动 (老问题) | 机器人初值落在 lethal cell | 这次 §B2 给对初值后不复现 |

---

## 9. 关于我们做过的判断与回退记录（思维链留痕，供 PC 端 AI 复用）

1. 初次报错：`Starting point in lethal space`（旧日志）→ AMCL 初值落在墙里 → 改 `set_initial_pose: False` 让用户自给初值。
2. 同期：`behavior_server: "odom" does not exist` → nav2 默认 global_frame=odom 与本系统 odom_combined 不符 → 改 `behavior_server.global_frame: odom_combined`。
3. 同期：`Message Filter dropping message 'laser'` + local_costmap 刷 map timeout → local_costmap 不该挂 map → 改 `local_costmap.global_frame: odom_combined`。
4. 改完三项后用户报"全线报错、地图都没有、TF 系不存在、发 initialpose 没用" → 看新日志：AMCL 一直没收到初值 → map frame 根本没建 → 推断用户 Foxglove 那一下没把 `/initialpose` 真发出去或 frame 不是 map → 命令行验证 §A3 确认根因。
5. foxglove_bridge 日志显示 PC 还在用 `/move_base_simple/goal` 作目标话题 → 这是独立问题（PC 跑不了的根因），与 AMCL 卡死是两件事，要分别修。

**两条主线不要混淆**：
- AMCL 卡 `map` 起不来 → 阶段 A/B 的"初始位姿"问题。
- 目标点放下无反应 → §B3 的"话题名错了"问题。

修完阶段 A 两条都验通后，板卡 + Foxglove 应可正常 2D 导航。届时再回头固化 `set_initial_pose` 选择。

---

## 10. ⚠ 绝对禁令：不要改 AMCL 参数（会导致 SIGSEGV 崩溃）

### 事实（血的教训，2026-07-02 与 2026-07-03 两次确认）

板卡上的 `nav2_amcl` 存在 **use-after-free 漏洞**（疑似 CVE-2024-38921 或同类）。只要改动 AMCL 的粒子采样/恢复相关参数，就会触发 `component_container_isolated` 进程 SIGSEGV 崩溃，错误信息含 `Magick: abort due to signal 11 (SIGSEGV)`。**"Magick:" 是 ImageMagick 信号处理函数抢打印，不是 ImageMagick 的错，别去查它。**

**已确认会触发崩溃的参数改动**（两次都崩，回滚后都恢复）：
- `recovery_alpha_fast` 从 0.0 改成非零值（0.005 / 0.1）→ 崩
- `recovery_alpha_slow` 从 0.0 改成非零值（0.001）→ 崩
- `z_rand` 从 0.5 改成 0.01 / 0.05 + `z_hit` 改成 0.95 + 同时开 recovery → 崩（2026-07-02）

**推断**：不只 `z_rand`，凡是涉及 AMCL 粒子采样/权重/恢复代码路径的参数改动都可能触发该 UAF。`nav2_amcl` 在被 `component_container_isolated` 加载为 composable node 时，参数热更新或重构粒子滤波器对象会访问已释放内存。

### 绝对不要改的 AMCL 参数（保持原始值）

```yaml
z_rand: 0.5              # 不要改，改了崩
z_hit: 0.5               # 不要改
z_max: 0.05              # 不要改
z_short: 0.05             # 不要改
recovery_alpha_fast: 0.0  # 不要改成非零，改了崩
recovery_alpha_slow: 0.0  # 不要改成非零，改了崩
update_min_a: 0.2         # 2026-07-03 改成 0.1 后也崩了，已回滚
update_min_d: 0.25        # 2026-07-03 改成 0.1 后也崩了，已回滚
laser_max_range: 100.0    # 2026-07-03 改成 30.0 后同批崩了，已回滚（虽可能非直接因，但一并回滚保险）
```

### 可以改的（方案 B，已验证不崩）

```yaml
set_initial_pose: False           # 方案B，不崩
local_costmap.global_frame: odom_combined  # 方案B，不崩
behavior_server.global_frame: odom_combined  # 方案B，不崩
observation_sources: scan scan2    # 2026-07-03 去掉scan2也崩了，已回滚；保持 scan scan2
```

### 漂移问题怎么办（不能靠改 AMCL 参数）

既然 AMCL 参数不能动，漂移只能从别的层解决：
1. **升级 Nav2** 修 UAF 漏洞后再改 AMCL 参数（`sudo apt update && sudo apt upgrade ros-humble-nav2-*`，或源码编译新版 nav2_amcl）。
2. **不改 AMCL，改 EKF/里程计/costmap**：调 `ekf.yaml` 提频、降 `controller_frequency` 减 CPU 压力、标定里程计轮径轮距。
3. **`transform_tolerance`**：2026-07-01 临时调成 10.0 绕过 lidar 时间戳偏移，当前板卡上是 0.1/0.5（可能与 7-01 状态不同），若 `Message Filter dropping laser` 严重可考虑调大，但这不导致崩溃。

### 崩溃后的恢复

崩溃后 `ros2 launch` 会自动尝试重启 component_container（若 `use_respawn: False` 则不会，需手动重 launch）。板卡上若要抓堆栈：
```bash
ulimit -c unlimited
sudo sh -c 'echo "core.%e.%p" > /proc/sys/kernel/core_pattern'
# 重启 nav2，崩溃后会生成 core.component_container_isolated.<pid>
gdb /opt/ros/humble/lib/rclcpp_components/component_container_isolated core.* -batch -ex bt
```

### 备份文件

- `param_S100_diff.yaml.bak.20260703-crash`：2026-07-03 崩溃时的参数版本（含触发崩溃的改动），仅作存档，不要用。
- 当前 `param_S100_diff.yaml`：已回滚到安全值（原始 AMCL + 方案B）。

---

## 11. 漂移问题现状（2026-07-02 实测，导航已通但会漂）

参考 `/home/wheeltec/2026-07-02.md`（PC 端调试日志）：
- AMCL 漂移根因指向 `z_rand: 0.5` 过高（应 0.05）+ `recovery_alpha` 关闭，粒子随时间扩散。
- 但因 UAF 漏洞，这两个参数**改不了**，改了就崩。
- 漂移表现：给初值后激光贴墙，跑一会就飘走，需反复重发初值。
- 导航时序（2026-07-02 日志）：前 3 次目标成功，第 4 次起 `Starting point in lethal space`，靠 recovery 勉强救回，最终 `Goal failed`。
- controller 掉帧严重（`Control loop missed 20Hz` 800 次/2.5min），板卡 CPU 吃紧。

**下一步真正要做的是先升级 Nav2**，UAF 修好后才能安全调整 AMCL 参数；在此之前漂移只能靠频繁重发 initialpose + 减速运行缓解。

---

## 12. RViz 目标工具必须用 `2D Goal Pose`（2026-10-29）

- `nav2_rviz_plugins/GoalTool`（界面上的 "Nav2 Goal"）在本项目**发不出目标**：
  `/navigate_to_pose` 的 action client 里没有 `/rviz`，`/goal_pose` 也没有 rviz 发布者。
- 已把 `rviz/wheeltec.rviz` 的工具从 `nav2_rviz_plugins/GoalTool` 换成
  `rviz_default_plugins/SetGoal`（话题 `/goal_pose`），`bt_navigator` 直接订阅这个 topic。
- 旧配置备份：`rviz/wheeltec.rviz.bak.20261029-acc-test`。
- 精度测试节点 `acc_test` 只**旁听** `/goal_pose`（另见 HANDOFF_20261029 §3.4），
  它不发目标、不发速度，改它不影响导航行为。

## 2026-11-11：99 号初始位姿与 Fast DDS 传输故障

现象：AMCL 节点 active、状态服务可查询、ROS 图可发现订阅者，但网页发布
`/initialpose` 后没有接收回调，扫描/TF 数据也未完成定位。新建默认传输发布者
同样失败；相同确认位姿用 UDP-only 和 Cyclone DDS 发送，AMCL 可记录
`initialPoseReceived` / `Setting pose`，但原进程的扫描接收仍异常。

处理：`localization_only.launch.py` 在包含 Nav2 定位 launch 前，仅为本次
定位进程设置 `FASTRTPS_DEFAULT_PROFILES_FILE`，指向安装目录下
`param/fastdds_localization_udp.xml`。该 profile 只启用 UDPv4，禁用内置
SHM 传输；不改 AMCL 算法参数、话题 QoS、坐标帧或 IMU 校准算法。
新 XML 首次部署后需要构建 wheeltec_nav2 以安装文件，然后明确重载定位。

仍保留人工设置初始位姿；不会在启动时自动猜位置。判断成功须看到新的
`/amcl_pose`、持续更新的地图 TF 和页面 `pose_confirmed=true`，不能把 HTTP
accepted、节点 active 或“已发布”日志当作接收成功。静止时 AMCL pose 不必
连续发布，地图 TF 持续更新才是正常现象。

这次与近期 ROS 进程重建在时间上相关，但没有证明是哪一次重载单独触发
共享内存通道异常；98 号去漂逻辑没有修改初始位姿代码。不要通过放宽
AMCL 受限参数来处理通信故障，不要删除正在使用的 /dev/shm/fastrtps 文件。
完整定位、复现、维护范围和静态验收见用户 docs 的 99 号记录。


## 2026-11-12：V2 TF时间确认与末端交接修复（plan106）

- 运行版本 `impl-6b585efb408d8431`；起步4次更新必须有直接地图TF时间证明，控制时间越过最后证明后重新计0.5s/5帧稳定；总期限仍8s。
- 按速度、减速度、响应和航向时间提前进入接近，现有测试配置约0.680m；横向合格后锁定边轴方向。捕获/末端硬门限未放宽。
- PC全量1164项回归通过；最终针对性12项通过（含全量后补加的1项）。仅station-web经人类明确允许后重载，AMCL/EKF/底盘保持运行；静止复核通过，未做实车运动验收。
- IMU原始四元数短窗漂移约1.76°，但活动EKF仅融合去偏yaw角速度，没有融合该四元数；EKF同期约0.04°。不能把显示四元数漂移直接当作EKF故障。
- 底盘aarch64二进制确认InvSqrt从float位置执行8字节long读取，存在类型/对象边界缺陷；串口读取2s超时位于ROS回调之前且忽略返回字节数。两项尚未改底盘，也不是已证明的n4失败原因，应在长任务验收前处理。
- 地图上方区域排除对照仍存在近似等分的厘米级候选，当前n1静止视角不足以证明凹陷变化为主因；未改图或参数。
- 本轮独立证据：`lidar_web/docs/evidence/plan106_20261112_tf_capture_sensor_audit/`。网页初始位姿确认因station重载清除，下一次任务前按原流程人工发布。
- 2026-11-30 建图模式用 `/odom` 的轮速积分位姿作为 SLAM 的里程计先验。仅建图进程发布 `mapping_odom -> odom_combined`，按融合里程计时间戳插值轮速位姿，使网页仍可读取 `map -> base_footprint`。建图无需手动 IMU 校准。
- 板卡以 `s100-slam.service.d/90-wheel-odom.conf` 加载独立建图发布目录。下一次常规整包升级确认包含此修复后，可移除此覆盖。切换前的位姿图备份在板卡 `/home/wheeltec/mapping-recovery-20261130/`。静止出图和 TF 已验证，行驶转弯需现场复验。
