# 102 板项目快照与新板部署

当前源码基线已更新为 2026-12-12，站控 `impl-933ae67af54fc974`，ArUco 黑框边线拟合 `LINES`。本目录的服务配置、车辆参数和设备规则随此次板端采集更新。有效服务路径和逐文件校验依据见基线记录。 [2026-12-12 基线](../../baselines/2026-12-12/README.md)

下方安装流程、`install.sh`、`board-manifest.json`、`files.json` 与校验工具对应 2026-12-10 离线部署包，板端身份为 `impl-59c80e34956cbe5d`。该离线包恢复 12 月 10 日版本。恢复当前版本时，还需应用 12 月 12 日源码和对应现场数据、构建 ArUco 三个包，并核对基线中的有效 overlay 路径。本次现场数据归档位于 PC 的 `lidar_web/releases/board102-20261212`。

适用于搭载同款底盘、STM32 固件、N10Plus UART 雷达及 Astra 相机的 WHEELTEC RDK X5。使用厂家 Ubuntu 22.04 arm64 / ROS 2 Humble 镜像，保留 `wheeltec` 用户和 `/home/wheeltec/wheeltec_ros2/install`。包内包含项目使用的驱动、两层 ROS overlay、站控、返航观察进程、systemd 单元、udev 规则及现场数据。操作系统、STM32 固件和整套厂家 SDK 由基础镜像和车辆提供。

## 新板安装

部署包同时冻结了 102 的 aiohttp 3.13.2 及其用户目录依赖、OpenCV 4.10.0、NumPy 1.26.4 和 Pillow 11.1.0。安装预检在解包目录实际导入这些版本。GPIO、ROS 和系统动态库由同型号厂家镜像提供。

1. 在新板配置独立主机名和 IP。两辆车分别接入隔离的 ROS 网络时可以沿用 102 的 ROS 设置。若在同一局域网同时开两套车，先隔离车辆的 DDS 通信和 PLC 任务入口，防止同名话题串车。站控沿用 102 的现场免登录设置，只接入受控车辆网络。
2. 把发布目录的 `.tar.gz` 和 `.sha256` 拷到新板同一个目录，保持车辆静止。确认校验通过后解压。
3. 运行以下命令。在新板重启前接好底盘、雷达、相机及 GPIO，使用与 102 一致的 USB 接线。安装脚本在新板生成时钟服务 TLS 密钥。102 的时钟参考主机为 `192.168.1.100`，如现场地址不同，调整 `80-s100-startup-clock.conf` 并执行 `systemctl daemon-reload`。

```bash
sha256sum -c S100-board102-20261210.tar.gz.sha256
tar -xzf S100-board102-20261210.tar.gz
cd S100-board102-20261210
sudo bash install.sh check
sudo bash install.sh install
sudo reboot
```

4. 重启后在同一解包目录运行 `sudo bash install.sh verify`。它核对站控和观察服务、两个设备别名、真实轮速与激光新鲜度、启用模块的启动参数，以及 Web 当前地图。打开 `http://新板IP:8088`，定位模式确认初始位姿，开启相机后再运行一次 verify，可同时比对 AMCL 和相机参数。保持底盘静止确认 TF、轮速、视觉标签及 PLC 地址/目标车绑定后，再进行首轮现场任务。工位、标签或相机安装位置变化时，需要现场重标定。
5. 安装面向干净的厂家镜像。中途失败且未启动项目时，可修正缺失依赖后重跑 install。镜像已有项目数据时先独立备份，另用干净镜像部署。项目服务由新板下次启动加载，静态 check 不启动 ROS 节点。

## 与 102 对照

- 实际底盘节点使用 `mini_mec`，STM32 串口 `/dev/wheeltec_controller`，115200 baud，四项里程计比例为 1.0。雷达服务显式选择 `ls_N10Plus_uart`，相机服务选择 `astra`。启动覆盖项决定实际型号。
- 地图 `site_20261202_0951` 第 2 版、拓扑第 19 版、停靠标定、视觉入口 6 cm、粗导航捕获 3 cm、返航位姿新鲜度 250 ms，以及输送机动作模板均随离线包交付。PLC 正在执行的握手状态与任务历史不迁移。
- `files.json` 对应离线包内逐文件校验值。`launch-parameters.json` 来自 102 上六类进程实际打开的 ROS 参数文件。底层控制器固件和物理轮径、轮距、传感器安装误差需由现场确认。
- Git 分支包含运行源码、底盘配置、建图、服务设置与安装校验工具。生产清单 `board-manifest.json` 中计入哈希的 6 个历史备份文件仅随本地部署包保留。Git 源码清单重算为 `impl-99150d47eb6f5e7a`，离线包恢复的板端标识为 `impl-59c80e34956cbe5d`。部署时使用离线包，现场地图数据库和标定不从 GitHub 下载。
