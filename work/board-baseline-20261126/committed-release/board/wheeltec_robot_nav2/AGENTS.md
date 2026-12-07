# AGENTS.md — WHEELTEC S100_diff Nav2 项目 AI 协作规则

## 第一条（铁律）：改代码前必须先备份

**修改任何源代码之前，必须备份原始文件。** 不先备份不允修改。

备份命令模板：
```bash
cp <源文件路径> <源文件路径>.bak.$(date +%Y%m%d)-<简短描述>
```

备份完成后，用 `diff` 确认备份内容与当前源码一致（即确认备份的是原始版本，不是修改版本）：
```bash
diff <备份文件> <当前待修改文件>
# 无输出 = 备份成功，两者一致
diff <备份文件> <当前已修改文件>
# 有预期差异 = 正确，只有我们改的行变了
```

**判断备份是否正确**：备份文件的内容必须等于修改前的源码。如果备份发生在我已经修改之后则无效，需要从聊天记录中重建原始版本。

## 第二条：不碰 AMCL 参数（改了必崩 SIGSEGV）

`param_S100_diff.yaml` 中 `amcl:` 段以下参数绝对不能改动：
```
z_rand, z_hit, z_max, z_short
recovery_alpha_fast, recovery_alpha_slow
update_min_a, update_min_d
laser_max_range
```

原因：板卡 nav2_amcl 存在 use-after-free 漏洞，修改这些参数后 AMCL 在 composable node 加载时触发 SIGSEGV 崩溃（报错含 `Magick: abort due to signal 11`）。

可以改的 AMCL 参数（已验证不崩）：
```
set_initial_pose, initial_pose.x/y/z/yaw
```

## 第三条：坐标系命名铁定不变

| 帧名 | 发布者 | 备注 |
|------|--------|------|
| `map` | AMCL（收到 /initialpose 后） | 导航全局帧，没初始位姿就不存在 |
| `odom_combined` | EKF | 本项目的里程计帧，不是 `odom` |
| `base_footprint` | 静态 TF | 机器人底盘投影 |
| `base_link` | 静态 TF | URDF 根 link |
| `laser` | 静态 TF | 激光雷达 |
| `odom` | **不存在** | nav2 默认 behavior_server.global_frame 是 odom，已改成 odom_combined |

## 第四条：symlink-install，改 yaml/launch/rviz 不用重编

```bash
colcon build --packages-select wheeltec_nav2 --symlink-install
```

之后改 `param/`、`launch/`、`rviz/` 下任何文件直接重启 launch 生效。

改 C++ 代码需要重新 `colcon build`。

## 第五条：板卡端项目关键路径

```
工作空间: /home/wheeltec/wheeltec_ros2
nav2 包:  src/wheeltec_robot_nav2
底盘包:  src/turn_on_wheeltec_robot
雷达包:  src/wheeltec_lidar_ros2
URDF包:  src/wheeltec_robot_urdf
车型:    S100_diff
建图:    Cartographer（wheeltec_cartographer）
SLAM:    slam_toolbox（wheeltec_slam_toolbox）
IMU滤波: src/turn_on_wheeltec_robot/src/Quaternion_Solution.cpp + ImuProcessor.cpp
EKF配置: src/turn_on_wheeltec_robot/config/ekf.yaml / ekf_nav.yaml
导航参数: src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml
启动文件: src/wheeltec_robot_nav2/launch/wheeltec_nav2.launch.py
日志目录: /home/wheeltec/.ros/log/
```

## 第六条：给 PC 端 AI 的交接文档

完整交接文档：`src/wheeltec_robot_nav2/Foxglove_PC导航配置指南.md`

每次有新的重要结论（如崩溃教训、某参数不能改、某配置必须设某个值），必须追加到该文档末尾。

## 第七条：每次会话结束前，把重要改动写入当天日志

日志目录：`/home/wheeltec/doc_ros/`
命名：`YYYY-MM-DD.md`

内容包括：改了什么、为什么、效果如何、备份在哪、下一步计划。