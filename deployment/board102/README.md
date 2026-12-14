# 102 板项目快照与新板部署

2026-12-14 基线取自 102 板正式站控 `impl-3931516284ae7a2d`。包含定位健康度、四阶段停靠记录、沿线 TF 与里程计单次错拍处理、ArUco 黑框拟合 `LINES`、直线停靠、校时、外部 PLC 接口和性能监控开关。现场采集时性能监控关闭。

使用 PC 的 `lidar_web/releases/board102-20261214/S100-board102-20261214.tar.gz` 部署。旁边的 `source.tar.gz` 和 `site-private.tar.gz` 分别用于源码归档和现场恢复。后者含 102 历史任务、活动和 PLC 握手快照，仅在本机保存。安装包使用清空任务队列的独立数据库。

适用于搭载同款底盘、STM32 固件、N10Plus UART 雷达及 Astra 相机的 WHEELTEC RDK X5。使用厂家 Ubuntu 22.04 arm64 / ROS 2 Humble 镜像，保留 `wheeltec` 用户和 `/home/wheeltec/wheeltec_ros2/install`。包内包含项目使用的驱动、两层 ROS overlay、站控、返航观察进程、systemd 单元、udev 规则及现场数据。操作系统、STM32 固件和整套厂家 SDK 由基础镜像和车辆提供。

## 新板安装

部署包同时冻结了 102 的 aiohttp 3.13.2 及其用户目录依赖、OpenCV 4.10.0、NumPy 1.26.4 和 Pillow 11.1.0。安装预检在解包目录实际导入这些版本。GPIO、ROS 和系统动态库由同型号厂家镜像提供。

1. 在新板配置独立主机名和 IP。两辆车分别接入隔离的 ROS 网络时可以沿用 102 的 ROS 设置。若在同一局域网同时开两套车，先隔离车辆的 DDS 通信和 PLC 任务入口，防止同名话题串车。站控沿用 102 的现场免登录设置，只接入受控车辆网络。
2. 把发布目录的 `.tar.gz` 和 `.sha256` 拷到新板同一个目录，保持车辆静止。确认校验通过后解压。
3. 运行以下命令。在新板重启前接好底盘、雷达、相机及 GPIO，使用与 102 一致的 USB 接线。安装脚本在新板生成时钟服务 TLS 密钥。102 的时钟参考主机为 `192.168.1.100`，如现场地址不同，调整 `80-s100-startup-clock.conf` 并执行 `systemctl daemon-reload`。

```bash
sha256sum -c S100-board102-20261214.tar.gz.sha256
tar -xzf S100-board102-20261214.tar.gz
cd S100-board102-20261214
sudo bash install.sh check
sudo bash install.sh install
sudo reboot
```

4. 重启后在同一解包目录运行 `sudo bash install.sh verify`。它核对运行版本、监控开关、两个设备别名、轮速与激光新鲜度、启用模块的启动参数和当前地图。打开 `http://新板IP:8088`，切到 TOPOLOGY，按实际车位设置初始位姿，开启相机后再运行一次 verify，比对 AMCL 和相机参数。静止检查 TF、点云贴合、IMU、视觉标签及 PLC 地址和目标车绑定，再预览路线。工位、标签或相机安装位置变化时，需要现场重标定。
5. 安装面向干净的厂家镜像。中途失败且未启动项目时，可修正缺失依赖后重跑 install。镜像已有项目数据时先独立备份，另用干净镜像部署。项目服务由新板下次启动加载，静态 check 不启动 ROS 节点。

## 与 102 对照

- 实际底盘节点使用 `mini_mec`，STM32 串口 `/dev/wheeltec_controller`，115200 baud，四项里程计比例为 1.0。雷达服务显式选择 `ls_N10Plus_uart`，相机服务选择 `astra`。启动覆盖项决定实际型号。
- 当前地图 `site_20261214_1305` 第 1 版，拓扑第 28 版。矩形回环按 N1 → N2 → N3 → N4 → N1 运行，N2、N4 为码头。保留 28 条地图版本记录、全部拓扑、停靠标定、传送带动作模板和现场门限。直线入口横向限值 6 cm、目标姿态限值 25°、粗导航捕获横向限值 3 cm，返航融合位姿有效期 250 ms。
- `files.json` 对应离线包内逐文件校验值。`launch-parameters.json` 来自 102 上六类进程实际打开的 ROS 参数文件。底层控制器固件和物理轮径、轮距、传感器安装误差需由现场确认。
- `baseline.json` 给出站控路径、地图、拓扑和监控状态。`board-manifest.json` 记录站控 113 项运行文件的 SHA-256。正式进程的 `/api/v1/capabilities` 应返回 `impl-3931516284ae7a2d`。观察服务随系统启用，监控关闭标记使其保持 inactive。
- 沿线配对门限为 50 ms。满足条件的单次滞后一帧会先输出零速，最多等 150 ms。记录 `drive_pair_wait` 后，新的 TF 和里程计通过时间与位姿复核才记录 `drive_pair_recovered`。连续失配或超时触发停车。
