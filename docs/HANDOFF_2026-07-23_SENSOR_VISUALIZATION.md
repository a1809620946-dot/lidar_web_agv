# S100 AGV 下一阶段交接 - 传感器网页可视化

交接日期：2026-07-23

## 1. 项目入口

```text
PC 仓库：C:\Users\ZSY\Desktop\agv开发\S100_AGV
Git 分支：main
板卡地址：wheeltec@192.168.100.1
维护密钥：C:\Users\ZSY\.ssh\s100_agv_ed25519
ROS 工作区：/home/wheeltec/wheeltec_ros2
网页地址：http://192.168.100.1:8088
```

开始工作前必须阅读：

```text
AGENTS.md
README.md
docs/CURRENT_STATE.md
docs/DEPLOYMENT.md
```

GitHub 暂不推送。当前 `main` 跟踪本机裸仓库 `local-backup/main`。

## 2. 当前系统

Web 服务位于：

```text
board/simple_follower_ros2/simple_follower_ros2/station_web.py
board/simple_follower_ros2/simple_follower_ros2/web/index.html
board/simple_follower_ros2/simple_follower_ros2/web/app.js
board/simple_follower_ros2/simple_follower_ros2/web/app.css
```

当前技术栈：

- 后端使用 `aiohttp`，同一进程运行 ROS 2 `StationController`。
- `StationController.spin_once()` 每 0.1 秒处理一次 ROS 回调与控制状态机。
- `/ws/status` 推送车辆、NAV、视觉精停和急停状态。
- REST API 负责站点任务、急停、模块控制和日志读取。
- systemd 独立管理底盘、雷达和相机，NAV 仍由人工启动和设置初始位姿。
- PC 与手机连接板卡 AP 后均可访问同一个 Web 页面。

2026-07-23 现场快照：

```text
station-web.service   active
s100-base.service     inactive
s100-lidar.service    inactive
s100-camera.service   inactive
板卡内存              7080 MB 总量，约 900 MB 已用
系统负载              约 0.14 / 0.20 / 0.18
```

已确认话题：

```text
雷达输入：/scan                         sensor_msgs/msg/LaserScan
相机输入：/camera/color/image_raw       sensor_msgs/msg/Image
ArUco 结果：/aruco_single/result         sensor_msgs/msg/Image
压缩结果：/aruco_single/result/compressed sensor_msgs/msg/CompressedImage
```

相机服务停止时，`/camera/color/image_raw` 没有 publisher。ArUco 节点仍会注册压缩结果 publisher，但没有输入图像时不会产生有效画面。

## 3. 下一任务范围

下一任务只实现雷达网页渲染，不同时实现相机视频。

完成结果：

- Web 页面实时显示车辆周围 `/scan` 点云。
- PC 与手机浏览器都能流畅查看。
- 控制状态、急停、站点任务和模块管理不受影响。
- 板卡只做必要的抽样与序列化，坐标转换和绘制放在浏览器。
- 页面断开、切后台或网络抖动时不会产生数据积压。

明确不做：

- 不引入 Foxglove Bridge、rosbridge 或 RViz Web 转译。
- 不在板卡生成雷达图片、SVG 或视频。
- 不发送完整 ROS 消息定义和元数据。
- 不在雷达任务中顺带接入相机 raw 图像。
- 不修改 NAV 和视觉精停状态机。

## 4. 雷达数据方案

数据路径：

```text
/scan LaserScan
  -> StationController 现有 ROS spin
  -> ScanBuffer 只保存最新帧
  -> /ws/scan 独立 WebSocket
  -> 浏览器保留最新一帧
  -> Canvas 2D 极坐标转 XY 并渲染
```

建议在 `station_web.py` 中增加独立的 `ScanBuffer`，并在现有 `StationController` 节点上创建 `/scan` subscription。这样无需新增 ROS 节点、executor 或进程。

ROS subscription 要求：

- 使用 Sensor Data QoS。
- Reliability 为 `BEST_EFFORT`。
- History 为 `KEEP_LAST`，depth 为 `1`。
- 回调内不做 JSON 编码，只过滤和保存最新帧。
- 没有 WebSocket 客户端时跳过抽样和序列化工作。

服务端限制：

```text
最大发送频率：10 Hz
每帧最大点数：360
缓存帧数：1
无数据过期时间：1 秒
单客户端待发送帧：最多 1 帧
```

抽样按原始 `ranges` 长度动态计算 stride。保留原始极坐标数据，浏览器计算：

```text
angle = angle_min + source_index * angle_increment
x = range * cos(angle)
y = range * sin(angle)
```

无穷值、NaN、低于 `range_min` 或高于 `range_max` 的值必须转换为 JSON `null`，不能直接发送 Python `NaN`。

## 5. WebSocket 协议

新增端点：

```text
GET /ws/scan
```

建议帧结构：

```json
{
  "type": "scan",
  "seq": 42,
  "stamp": 1784786400.125,
  "angle_min": -3.14159,
  "angle_increment": 0.00873,
  "stride": 2,
  "range_min": 0.05,
  "range_max": 12.0,
  "ranges": [1.42, 1.41, null, 2.08]
}
```

首版使用 JSON，便于调试。只有在实测带宽或 CPU 不达标时，才改为二进制 `Float32Array`，不要提前增加协议复杂度。

`/ws/scan` 必须独立于 `/ws/status`，传感器拥塞不能阻塞控制状态和急停反馈。

## 6. 浏览器渲染

使用原生 Canvas 2D，不引入 Three.js 或大型可视化框架。

页面布局要求：

- 在系统模块与站点控制之间加入全宽“雷达视图”区域。
- Canvas 使用固定宽高比和响应式最大尺寸，手机端不横向溢出。
- 显示车辆中心、前进方向、距离环和实时扫描点。
- 提供量程选择，例如 5 m、10 m、20 m。
- 提供暂停/继续控制，按钮使用图标并带 tooltip。
- 雷达无数据超过 1 秒时显示明确的“雷达无数据”状态。
- Canvas 尺寸变化时使用 `ResizeObserver`，并处理 `devicePixelRatio` 保持清晰。

渲染要求：

- WebSocket 回调只替换 `latestScan`。
- `requestAnimationFrame` 每次只渲染最新帧。
- 页面不可见时停止绘制；恢复可见后继续。
- WebSocket 断开后按现有状态连接方式重连，但不能创建多个并行连接。
- 点数量、标签和 hover 不能改变 Canvas 布局尺寸。

## 7. 雷达验收标准

功能验收：

- 启动雷达后 2 秒内出现点云。
- 停止雷达或拔掉雷达后 1 秒内显示无数据。
- PC 和手机同时打开时均可使用。
- 手机旋转、窗口缩放和页面切后台后恢复正常。
- WebSocket 重连不会重复绘制或持续增长内存。
- A/B/C、取消、急停和模块按钮行为保持不变。

性能验收：

```text
点数上限：360 点/帧
发送上限：10 帧/秒
单客户端雷达流量目标：低于 100 KB/s
station_web 额外 CPU 目标：平均低于一个核心的 5%
连续运行：30 分钟无明显内存增长
```

验证时至少检查：

```bash
ros2 topic hz /scan
ros2 topic info -v /scan
systemctl status station-web.service --no-pager
journalctl -u station-web.service -n 100 --no-pager
```

## 8. 相机后续方案

相机功能放在雷达验收后的独立任务中。

禁止方案：

- 不把 `sensor_msgs/Image` 转成 JSON 数组。
- 不使用 base64 把每帧塞进 WebSocket JSON。
- 不在 Python 中对每个客户端重复 JPEG 编码。
- 不默认开启高分辨率、高帧率和深度图。

第一阶段候选：

- 订阅一个 `sensor_msgs/msg/CompressedImage` 话题。
- 通过 HTTP multipart MJPEG 直接透传 JPEG bytes。
- 浏览器使用 `<img>` 或轻量画面组件渲染。
- 初始目标为 640x480、5 到 10 FPS。
- 一个 ROS subscription 和一份最新压缩帧供全部客户端共享。

可先验证 `/aruco_single/result/compressed` 是否持续产生 JPEG 帧，用它完成带标记结果的低成本演示。若需要原始相机画面，再评估 `image_transport/compressed`，并测量编码 CPU。

第二阶段候选：

- 当需要更低延迟、更多客户端或更高帧率时，使用板卡硬件 H.264 编码与 WebRTC。
- 浏览器用 `<video>` 解码，板卡只编码一次并分发。
- 先验证 RDK X5 当前相机驱动和 GStreamer 编解码链路，再确定实现，不在 Python 中手写视频协议。

## 9. 预计修改文件

雷达任务原则上只修改：

```text
board/simple_follower_ros2/simple_follower_ros2/station_web.py
board/simple_follower_ros2/simple_follower_ros2/web/index.html
board/simple_follower_ros2/simple_follower_ros2/web/app.js
board/simple_follower_ros2/simple_follower_ros2/web/app.css
```

建议增加针对扫描抽样、非法 range 清洗和帧过期的 Python 单元测试。不要改动 `station_demo.py` 的导航和精停逻辑，除非实现确实无法隔离且有单独验证。

## 10. 开发和部署流程

```powershell
cd C:\Users\ZSY\Desktop\agv开发\S100_AGV
git status
```

完成本地语法检查后：

```powershell
.\scripts\deploy-to-board.ps1 -Build
```

部署脚本会先在板卡 `~/s100-backups/` 创建源码备份，不会自动重启 ROS 服务。按需要人工重启 Web 服务：

```bash
sudo systemctl restart station-web.service
journalctl -u station-web.service -f
```

实车测试完成后提交并同步本地备份：

```powershell
git add --all
git commit -m "feat(web): render live lidar scan"
git push local-backup main
```

## 11. 新任务启动提示

```text
读取 AGENTS.md 和 docs/HANDOFF_2026-07-23_SENSOR_VISUALIZATION.md。
本任务只实现网页端 /scan 雷达渲染，不实现相机流，不修改 NAV 和视觉精停状态机。
按交接文档实现独立 /ws/scan、最新帧缓存、最多 360 点和 10 Hz 限流，前端使用 Canvas 2D。
完成后部署到 192.168.100.1，分别用 PC 和手机验证，并测量 CPU、带宽、重连和 30 分钟内存稳定性。
```
