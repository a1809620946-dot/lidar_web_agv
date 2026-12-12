# 2026-12-12 102 板正式源码基线

本基线按用户指定，以 102 板运行的黑框边线拟合角点版本为准，采集时间为 2026-12-12。源码和运行配置共 346 项，均记录板端原路径、字节数和 SHA-256。站控运行文件 110 项与板端实现清单一致。

## 版本身份

| 项目 | 采集值 |
|---|---|
| 板卡 | `wheeltec@192.168.1.102` |
| 站控实现 | `impl-933ae67af54fc974` |
| 站控源码摘要 | `933ae67af54fc974bc9ec0cd46ce74c854c32c836feb182bead28d226eea9574` |
| 正式 Python 包 | `/opt/s100/releases/entry-yaw-933ae67af54fc974/simple_follower_ros2` |
| ArUco 检测器 | `aruco_ros/single`，默认 `corner_refinement=LINES` |
| `simple_single.cpp` SHA-256 | `fdae4f6c4c83ca9bdb4b9c582013944a9da599957a17f0fb204f1a7c73357d8f` |
| 已部署 `single` SHA-256 | `eb60d33e6c063af55d16cafb48d384309001ed6350889ea1bb33827c6d7ba810` |
| 性能监控开关 | 采集时关闭，现场存在 `return-monitor.disabled` |

当前自导航到拓扑节点、PLC 外部控制接口、码头入口姿态门限及其他诊断门限、返航观测与性能监控开关一起构成本次基线。

## 文件依据

- `source-manifest.json` 保存 346 项板端源文件及配置的校验值、采集时间和有效站控服务信息。
- `implementation_manifest.json` 保存站控自身 110 项运行文件的实现身份和校验值。
- `verification.json` 保存本次静态检查、回归结果以及 12 月 11 日上线采样的汇总统计。
- `board/aruco_ros-humble-devel` 保存三个 ArUco ROS 包完整源码和原许可证。
- `deployment/board102` 保存当前 systemd、sudoers、设备规则、车辆配置、建图 overlay 及校时程序。

PC 本地归档目录为 `lidar_web/releases/board102-20261212`。其中 `source.tar.gz` 保存公开源码和配置，`site-private.tar.gz` 保存 38 项现场数据及已部署检测器文件，`capture.json` 保存完整采集清单，`SHA256SUMS` 保存包校验值。现场数据库采用 SQLite 在线备份，并通过完整性和外键检查。当前地图为 `site_20261211_1654` 第 2 版，地图、标定和现场数据库随本地归档保存。

源码包 SHA-256 为 `6701090a15302a770f6020114d4fa9a0709be049f387c9fa3dd4640df7e8445a`。

## 有效运行路径

站控最终由 `99-zzzzzzz-entry-yaw.conf` 选择上述正式 Python 包。`/etc/s100/project-overlay.bash` 依次加载以下 overlay。

```bash
source /opt/s100/releases/impl-9198df038916d98d.6yb0Xz/install/local_setup.bash
source /opt/s100/releases/return-brake-20261128.zJgh9s/install/local_setup.bash
```

站控包元数据和 launch/parameter 来自 `return-brake-20261128.zJgh9s/src/simple_follower_ros2`，导航配置来自 `impl-9198df038916d98d.6yb0Xz/src/wheeltec_robot_nav2`。返航观察服务使用 `monitor-switch-9085b1d50836c168`，其 `return_observer.py`、`return_timing.py`、`monitor_switch.py` 与本基线站控包内文件逐字节一致。建图使用 `mapping-wheel-odom-20261130` overlay。

## 黑框边线拟合

`simple_single.cpp` 在检测模式设置完成后应用 `CORNER_LINES`。检测库在原始图像分辨率拟合四条黑框边线，并以交点细化角点。参数 `corner_refinement` 为启动时只读参数，默认值为 `LINES`。

12 月 11 日正式切换后的 60 秒静止采样共 1777 帧，法线范围为 −13.71°～10.11°，大于 40° 的相邻跳变为 0，视觉姿态门限通过率 100%，输出约 29.62 Hz。285 张现场图回放全部识别并通过当时入口门限。48 份已知角度样本全部识别且门限判断正确，绝对角误差中位数约 0.97°，最大约 7.79°。

该采样仍有约 22.11° 的相邻角度跳变。切换前后测距中位数由 0.799 m 变为 0.846 m，相差 4.7 cm。连续实车停靠、倒车和回环成功率仍待现场验证。

## 本次验证与已知问题

- 站控实现身份检查通过，110 项运行文件一致。
- Python 语法检查 210 项通过，Web 顶层 JavaScript 语法检查 8 项通过。
- PC 回归覆盖 37 个测试模块，817 项通过、1 项失败、20 项跳过，另有 57 项子测试通过。
- 板端隔离 ROS 域静态测试 18 项通过，覆盖监控开关、校时和入口姿态门限。
- 为匹配已上线交接链路，现有 `test_dock_mission_chain.py` 测试夹具补充配对融合 TF 与地图 TF 时间戳，里程计源时间保持独立，以继续覆盖过期检查。

剩余失败为 `test_handover_yaw_is_aligned_without_forward_motion`。该用例使用旧前进策略、0.25 rad 交接姿态偏差和固定标签法线，最终触发 `DOCK_FAILED` / `ALIGNMENT_REQUIRED`，残余角度约 3.2°，目标容差为 ±3.0°。此失败作为归档版本的已知仿真结果保留。仿真和板端静态测试对连续实车成功率的覆盖仍需补充现场验证。

## 本地开发内容保留

归档前两个本地工作副本的未提交文件已经保存为 `main-work.zip`、`main-work.patch`、`release-work.zip`、`release-work.patch` 及对应清单，位于 PC 本地归档目录。主开发仓原工作分支与精确暂存的 WIP 可用于继续未上线开发，当前基线分支名为 `release/board102-20261212`。
