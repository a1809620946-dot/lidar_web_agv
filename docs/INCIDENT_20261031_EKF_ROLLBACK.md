# 2026-10-31 静止定位试验回退（EKF 航向）

> 状态：**已回退**。本文件只记录事故与回退，不是待实施方案。
> 完整现场日志见 `lidar_web/docs/13_回退_20261031.md`。

## 1. 做了什么

车静止时 `odom_combined` 航向约 `0.07 rad/min` 漂移，AMCL 跟随，9 分钟后
位姿偏离 n1 约 0.39 m。为消除漂移，曾把厂商
`turn_on_wheeltec_robot/config/ekf.yaml` 的 `imu0_config` 15 项全部设为
`false`，只保留 `odom0_config` 的 `vx/vy/vyaw`（纯轮式航向）。

## 2. 出了什么问题

2026-10-31 13:09:18 的 `n1→n3` 任务，13:09:41 到达路径点 2，之后在路径点 3
反复“对准 → 偏离 → 重新对准”，13:11:11 报 **“路径点 3 执行超时”**。
现场反馈该修改带来了更大的问题。车停下时 AMCL 约
`(2.289, -0.006, -1.531)`，距 n3 约 0.9 m。

## 3. 回退动作

```text
① 确认 state=IDLE、route_active=false、/cmd_vel 无消息
② 恢复 ekf.yaml.bak.20261031-drift（IMU yaw + vyaw）
③ 恢复修改前 station_demo.py（src + build）
④ 重启 s100-base、s100-localization、station-web
⑤ 恢复 TOPOLOGY，设置初始位姿 (2.289, -0.006, -1.531)
⑥ 回退提交 9be0b46、0707270
```

回退后运行时 `imu0_config`：

```text
[False, False, False, False, False, True, False, False, False,
 False, False, True, False, False, False]
```

服务均 active；无活动任务；`/cmd_vel` 无消息；`pose_confirmed=true`。

## 4. 不要重复这个方案

- 不要再用“关闭 IMU 航向、只保留轮式 vyaw”的方案直接上实车。
- 静止零漂移不能证明运动可用；必须加原地转 30–45° + 直行 1–2m 验证。
- 后续优先级：IMU 零偏补偿 + 轮式 vyaw 冗余、地图/AMCL 质量、初始位姿精度；
  任何改动保留一键回退。
- 静止漂移问题**仍未解决**；`n1` 起点 0.39m 容差失败可能再次出现。

## 5. 板卡备份

```text
~/wheeltec_ros2/src/turn_on_wheeltec_robot/config/ekf.yaml.bak.20261031-drift
~/wheeltec_ros2/src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml.bak.20261031-drift
```
