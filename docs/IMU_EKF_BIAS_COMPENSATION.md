# S100 IMU/EKF 去偏与静止校准手册

> 版本：2026-10-31（15:33 主动切换后的 10 min 静止验收已通过）
> 适用：WHEELTEC S100_diff / RDK X5 / ROS 2 Humble
> 状态：**已主动切换：EKF 订阅 `/imu/data_ekf`，静止 10 min 航向最大偏差
> 0.125°（目标 `< 0.5°`）。** 受控运动验收仍未执行，需要现场运动授权；
> 轮式尺度与 AMCL 仍是独立的后续任务。

---

## 1. 目的与边界

本手册只处理 IMU 陀螺 z 零偏导致的 EKF 静止航向漂移：

- 原始 `/imu/data_raw` 不改；
- 显式校准得到 gyro-z bias 和协方差 `R_gz`；
- 校准后 bias 冻结，只有再次人工触发才允许更新；
- **剩余零偏在“车轮不动 + 无 cmd + 陀螺稳定”时才允许缓慢跟踪**
  （`StationaryResidualTracker`，上限 `±3e-4 rad/s`，一旦检测到运动立即冻结）；
  一次 5 s 校准不足以支撑 10 min 指标：实测本 IMU 的零偏在数分钟内会漂移
  约 `4e-5 rad/s`，相当于 `1.4°/10min`；
- EKF 只融合修正后的 gyro z，不再融合带历史漂移的 IMU 绝对 yaw，
  也不使用当前不可信的轮式 `vyaw`；
- 修正数据失效时拓扑任务被拒绝或停止，不自动回退到原始 IMU/轮式航向。

不在本手册范围：AMCL 参数、地图、轮式里程计尺度、`WaypointPilot` 控制策略、
ArUco 精停和机械对接。轮式尺度与 AMCL 多峰仍是后续独立任务。

---

## 2. 数据流

```text
/imu/data_raw ──► imu_bias_filter ──► /imu/data_ekf ──► EKF gyro z
                       ▲  ▲                              ▲
                       │  └──── /cmd_vel（校准排他）      │
                       └─────── /odom（校准辅助）         │
                                                          │
/odom vx/vy ─────────────────────────────────────────────┘

IMU 绝对 yaw：不进入 EKF
轮式 vyaw：当前不进入 EKF
修正 gyro z：进入 EKF
运行时 bias：冻结
```

EKF 目标配置（完整 15 项，由 `imu_ekf_config` 校验，不手工改）：

```yaml
imu0: /imu/data_ekf
imu0_config: [false, false, false,
              false, false, false,
              false, false, false,
              false, false, true,
              false, false, false]
odom0_config: [false, false, false,
               false, false, false,
               true,  true,  false,
               false, false, false,
               false, false, false]
imu0_twist_rejection_threshold: 1.0e7
```

即 IMU 绝对 yaw（索引 5）关闭、修正 gyro z（索引 11）开启、轮式 vyaw 关闭、
轮式 vx/vy 保留；`imu0_differential` 保持 `false`。

**`imu0_twist_rejection_threshold` 必须从厂商的 `1.542` 放开到 `1.0e7`。**
厂商值是按“还融合绝对 yaw”调的；只留角速度时 `R_gz≈4e-7`、状态协方差被压到
同一量级，真实转动的马氏距离约 `5e5`，会被整帧丢弃。实测：车手转 123°，
EKF 只记 29°（比例 0.235），控制器因此反复“对准—偏离”并超时。
放开后同样的手转测试 EKF 记 66.78°、轮式记 66.83°，比例 0.946 / 0.947。
详见 `lidar_web/docs/18`。

---

## 3. 安全原则

1. 校准只能由操作者确认车辆物理静止后显式触发。
2. 未校准时 `ready=false`，节点不发布 `/imu/data_ekf`，拓扑任务不得启动。
3. 校准完成后，无论静止还是运动，bias 和 `R_gz` 都冻结；只有“静止”判据
   成立时才允许 `residual_z` 缓慢跟踪，且被限制在 `±3e-4 rad/s`。
4. 不自动回退到原始 IMU 或轮式 `vyaw`；修正数据失效时任务停止。
5. 先影子验证，再切 EKF；不要同时改 AMCL 或控制器。
6. 部署脚本不会重启服务；重启 base 属于独立维护步骤。

---

## 4. 部署与只读检查

在 PC 仓库根目录：

```powershell
cd C:\Users\ZSY\Desktop\agv开发\S100_AGV
.\scripts\deploy-to-board.ps1 -WebOnly -Build
```

部署后检查三个入口：

```bash
source /opt/ros/humble/setup.bash
source ~/wheeltec_ros2/install/setup.bash
ros2 pkg executables simple_follower_ros2 | grep -E \
  'imu_bias_filter|imu_ekf_config|drift_probe'
```

只读检查厂商文件，不写任何东西：

```bash
ros2 run simple_follower_ros2 imu_ekf_config --check
```

输出包含两个目标路径、当前/目标 SHA256、15 项语义差异。锚点不唯一、YAML
结构异常或已有半套补丁时返回非零并拒绝继续。

---

## 5. 手工影子验证（EKF 仍订阅原始 IMU）

1. 保持车辆物理静止，确认没有任务、没有手动驾驶占用。
2. 手工运行去偏节点（**不要**先打补丁，避免和厂商 launch 重复）：

   ```bash
   ros2 run simple_follower_ros2 imu_bias_filter
   ```

3. 另开终端确认未校准时 `ready=false`：

   ```bash
   ros2 topic echo /imu/bias_ready --once     # data: false
   ros2 topic info /imu/data_ekf              # publisher 1, 暂时没有消息
   ```

4. 显式触发校准：

   ```bash
   ros2 service call /imu_bias/calibrate std_srvs/srv/Trigger
   ```

   服务立即返回，约 5 s 连续窗口后 `ready=true`。

5. 检查诊断和修正数据：

   ```bash
   ros2 topic echo /imu/bias_ready --once
   ros2 topic echo /imu/data_ekf --once
   ros2 topic echo /imu_bias/diagnostics --once
   ```

   `/imu/data_ekf` 的 `header`、`frame_id`、orientation、其他轴和线加速度应与
   原始帧一致，只有 `angular_velocity.z` 与
   `angular_velocity_covariance[8]` 改变。

6. 采集至少 60 s：

   ```bash
   ros2 run simple_follower_ros2 drift_probe -- \
     --seconds 60 --output ~/s100_data/diagnostics/shadow-$(date +%H%M).json
   ```

   静态通过标准：修正后 gyro z 均值绝对值 `< 0.0002 rad/s`、输出帧率
   `>= 15 Hz`、bias 不变、heartbeat 和修正 IMU 均新鲜。

7. 影子阶段 EKF 仍用原始 IMU，所以 `odom_combined` 仍会漂；这是预期，
   不能据此判断去偏节点失败。看 `/imu/data_ekf` 的均值和诊断，不看
   `odom_combined` 的绝对漂移。

---

## 6. 切换到 `/imu/data_ekf`（维护窗口）

前置条件：影子静态验证通过；车辆静止；无任务；无控制者；现场有人可操作
实体急停。以下步骤会重启 base，必须单独执行。

1. 停止手工影子节点，确认没有残留进程：

   ```bash
   pgrep -af imu_bias_filter
   ```

2. 停止 TOPOLOGY profile / 取消任务，确认 `/api/v1/status` 中
   `route_active=false`、`control_owner=null`。

3. 打补丁并核对 manifest：

   ```bash
   ros2 run simple_follower_ros2 imu_ekf_config --apply \
     --backup-dir ~/s100_data/diagnostics/imu-ekf-$(date +%Y%m%d-%H%M%S)
   cat <backup-dir>/manifest.json
   ```

4. 通过 Web「模块管理 → 底盘 → 重启」或既有模块接口重启 base；
   厂商 launch 会在 EKF 前拉起 `imu_bias_filter`。**不要**新增 systemd 服务。
   `turn_on_wheeltec_robot` 的 install/share 下两个目标文件是 src 的符号链接
   （本板 2026-10-31 已核实），所以补丁工具改 src 后无需重建厂商包。

5. **base 重启后先等 60 s 再校准**：本 IMU 在驱动重启后的前 1～2 min
   零偏会从约 `0.00107` 收敛到 `0.00133 rad/s`，立刻校准会留下
   `2.7e-4 rad/s`（≈`0.9°/min`）的残差。等 IMU 稳定后显式调用校准服务，
   等待 heartbeat `ready=true` 且 `/imu/data_ekf` 持续输出。

   校准后 60～120 s 内 `residual_z` 会继续向真实零偏收敛（`tau=20 s`），
   这不是漂移，是跟踪器在工作；`/imu_bias/diagnostics` 里可以看到
   `residual_z`、`residual_tracking`、`residual_enabled`。

6. 重启 station-web 以加载任务门控，再启动 TOPOLOGY profile。

7. 在拓扑页重新设置**当前真实**初始位姿，不能照搬历史坐标；确认
   scan-fit 墙线贴合。

8. 确认只有一个 EKF、一个去偏节点、一个 `/odom_combined` 发布者、无重复 TF。

---

## 7. 运行时状态

`/api/v1/status` 和 `/ws/status` 新增：

| 字段 | 含义 |
|---|---|
| `imu_bias_ready` | 心跳中最近一次 `ready` 为 true（只表示已校准，不表示车静止） |
| `imu_bias_fresh` | `/imu/bias_ready` 年龄 `<= 2.0 s` 且最近 `ready=true` |
| `imu_data_fresh` | `/imu/data_ekf` 年龄 `<= 0.5 s` |

`/imu_bias/diagnostics` 现在额外给出：

| 键 | 含义 |
|---|---|
| `residual_z` | 在冻结 bias 之上追加扣除的残余零偏（上限 `±3e-4 rad/s`） |
| `residual_tracking` | 当前样本是否满足静止判据（为 true 时才会更新 `residual_z`） |
| `residual_enabled` | 跟踪器总开关（参数 `residual_enabled`，默认 true） |

拓扑任务启动：`_poll_pending_start` 在 TF 检查之前要求
`imu_bias_fresh && imu_data_fresh`；未就绪时等待到 `POSE_WAIT_SECONDS`
超时，报错明确指出“保持静止并执行 IMU 校准/检查 imu_bias_filter”。

任务运行：`_spin_route` 每次更新先检查健康；心跳超过 2 s、`ready` 失效或
修正 IMU 超过 0.5 s 时立即发布零速并 `_abort_route`，不自动恢复任务。

---

## 8. 验收标准

### 8.1 静态

- 连续静止 10 min；
- `odom_combined` 航向全程最大偏差 `< 0.5°`；
- 修正 gyro z 无断流，bias 无变化；
- `map→base` 航向全程最大偏差 `< 1°`、位置漂移 `< 0.05 m`；
- scan-fit 平均墙距 `< 0.10 m`、命中率 `> 90%`；
- AMCL yaw 标准差 `< 0.05 rad`。

> 2026-10-31 15:33 已按上述命令实测：航向最大偏差 `0.125°`、TF `0.131°`、
> 位置 `0 m`，EKF/TF 两项 PASS；AMCL 项因静止不重发而“未执行”，见 §11.4。

**分开判定**：EKF 达标但 AMCL/scan-fit 不达标，只能说明 IMU/EKF 阶段通过，
转入后续 AMCL/轮式尺度工作，不得跑完整拓扑任务；EKF 不达标立即回退。

### 8.2 受控运动（需现场授权）

- `±45°`、`±90°` 转动：EKF 角度与地面基准误差 `< 3°`，停止命令后不得持续旋转；
- 1 m 低速直行：无异常旋转，航向变化 `< 2°`；
- 静止时停止去偏节点：状态字段失效、拓扑启动被拒绝；恢复节点并重新校准后
  才能继续；
- 首版不在真实运动中故意杀死去偏节点；运行中停止逻辑由单元测试覆盖。

在轮式尺度、AMCL 健康和上述验收全部通过之前，不执行完整 `n1→n3`，更不
进入精确停靠。

---

## 9. 故障处理

| 现象 | 处理 |
|---|---|
| `imu_bias_ready` 长期 false | 确认车辆静止；调用 `/imu_bias/calibrate`；看诊断 `last_reason` |
| `last_reason=cmd_vel_nonzero` | 有非零 `/cmd_vel`；停止手动驾驶/任务后重新校准 |
| `last_reason=gyro_motion` / `odom_*_motion` | 校准窗口内检测到运动；停稳后重新校准 |
| `last_reason=imu_stale` / `odom_stale` | 原始 IMU 或 `/odom` 断流；先修数据源 |
| `last_reason=mad_exceeded` | 窗口噪声过大；检查 IMU 固定和供电，重新校准 |
| `last_reason=bias_out_of_range` | bias 超过 `0.01 rad/s`，判为异常；不继续使用 |
| `/imu/data_ekf` 断流 | 节点退出或原始 IMU 断流；任务门控应已拒绝/停止任务 |
| 只有 `odom_combined` 仍漂 | 影子阶段正常；切换后仍漂才回退 |

---

## 10. 回退

触发条件：EKF 静止漂移超阈值、旋转方向错误、停止后继续转、短运动无法闭环、
去偏节点反复退出、修正话题断流、补丁不完整、无法确认唯一 EKF/TF 发布链，
或现场人员判断风险不可接受。

1. 停止任务和 profile，确认零速、无控制者。
2. 回滚厂商文件：

   ```bash
   ros2 run simple_follower_ros2 imu_ekf_config --rollback \
     --backup-dir <本次 backup-dir>
   ```

   若哈希保护拒绝（文件已被后续修改），**停止并人工审查，禁止强盖**。
3. 若回滚失败，从 manifest 对应 `.orig` 备份恢复两个文件。
4. 通过既有模块接口重启 base，重启 station-web，再启动 TOPOLOGY。
5. 重新设置当前真实初始位姿。
6. 验证厂商 EKF 输入恢复、没有残留去偏发布者、没有重复 EKF/TF。
7. 保存回退前后 JSON；文档只写事实，不把回退写成修复。

---

## 11. 实测记录（2026-10-31 14:34–14:40 CST，只读/静态）

### 11.1 基线：60 s，EKF 仍用 `/imu/data_raw`

| 量 | 实测 |
|---|---|
| `/odom` 位移/航向变化 | `0 / 0 / 0`（1210 帧） |
| `/odom_combined` 航向漂移 | **+5.087° / 60 s** |
| TF `map→base_footprint` 航向漂移 | **+4.942° / 60 s** |
| `/imu/data_raw` gyro z 均值 | **+0.001373 rad/s** |
| `/imu/data_raw` gyro z 标准差 | 0.000478 rad/s |
| `/imu/data_raw` 帧率 | 20.07 Hz |
| `/amcl_pose` | 0 帧（静止时 AMCL 不重发） |

### 11.2 影子：60 s，手工去偏节点，EKF 仍未切换

| 量 | 实测 |
|---|---|
| 校准 bias | **+0.0013322 rad/s** |
| `R_gz` | **4.076e-7** |
| `/imu/data_ekf` gyro z 均值 | **-4.79e-5 rad/s**（目标 `< 2e-4`） |
| `/imu/data_ekf` 标准差 | 0.000470 rad/s |
| `/imu/data_ekf` 帧率 | **20.17 Hz**（目标 `>= 15`） |
| `/imu/data_ekf` 样本数 | 1185 / 60 s |
| heartbeat / 修正 IMU 新鲜 | true / true |
| `/odom_combined` 漂移 | +4.780° / 60 s（EKF 仍用原始 IMU，预期） |
| TF 漂移 | +4.683° / 60 s（同上） |

结论：去偏节点静态行为符合计划；EKF 尚未切换，因此 `odom_combined` 仍按
原始 IMU 漂移。运动验收未做。

### 11.3 离线测试

```text
python -m pytest test -q \
  --ignore=test/test_flake8.py \
  --ignore=test/test_pep257.py \
  --ignore=test/test_copyright.py
195 passed, 1 warning, 23 subtests passed
```

### 11.4 主动切换后的 10 min 静止验收（2026-10-31 15:33–15:43 CST，PASS）

```bash
ros2 run simple_follower_ros2 drift_probe -- --seconds 600 \
  --output ~/s100_data/diagnostics/active-20261031-153320.json
```

| 量 | 实测 | 目标 |
|---|---|---|
| `/odom` 位移 / 航向 | `0 / 0 / 0`（12009 帧） | 车必须静止 |
| `/odom_combined` 航向净漂移 | **-0.0153° / 600 s** | — |
| `/odom_combined` 航向**最大偏差** | **0.1253°** | `< 0.5°` ✅ |
| TF `map→base` 航向净漂移 / 最大偏差 | **-0.0210° / 0.1309°** | `< 1°` ✅ |
| TF 位置漂移 | `0 m` | `< 0.05 m` ✅ |
| 原始 gyro z 均值 | `+0.0013993 rad/s` | 零偏明显 |
| 修正 gyro z 均值 | **`-3.5e-7 rad/s`** | — |
| 修正帧率 | `20.01 Hz`（12008 帧） | `>= 15 Hz` ✅ |
| 校准 bias / `R_gz` | `0.0013322 / 4.0759e-7` | 冻结 |
| 修正 gyro 均值对应的积分漂移 | 约 `-0.001° / 10 min` | — |
| health | heartbeat / IMU / ready 全 true | ✅ |

`max_yaw` 的 0.125° 出现在开头几十秒，是跟踪器从 `residual_z=0` 收敛到
`+9.3e-5` 的过程；净漂移已经只有 `-0.015°`。`localization_pass=false`
是因为 `/amcl_pose` 在静止时本来就不重发，属预期，不能写成“AMCL 漂移”。

同一轮里做过的对照（都在车静止、EKF 已切到 `/imu/data_ekf` 的前提下）：

| 时间 | 校准 bias | 修正 gyro 均值 | 10 min 航向 |
|---|---:|---:|---:|
| 15:17（切换后第一次校准，5 s 窗口） | `0.0013322` | `+4.29e-5` | **+1.470°** |
| 15:33（加 `residual_z` 跟踪后） | `0.0013322` | `-3.5e-7` | **-0.015°** |

15:09 那次“重启 base 后 60 s 就校准”得到 `bias=0.0010658`，修正均值
`+2.93e-4`，60 s 漂 `1.03°/min`——这就是“重启后先等 60 s”这条运行规则的
实测依据。

### 11.5 离线测试（加入 residual 跟踪后）

```text
python -m pytest test -q (排除 flake8/pep257/copyright)
201 passed, 1 warning, 23 subtests passed
```

---

## 12. 文件索引

| 文件 | 作用 |
|---|---|
| `board/simple_follower_ros2/simple_follower_ros2/imu_bias.py` | 校准状态机、稳健统计、静止残余跟踪、消息复制、健康监控 |
| `board/simple_follower_ros2/simple_follower_ros2/imu_bias_filter.py` | ROS 节点、话题/服务、诊断 |
| `board/simple_follower_ros2/simple_follower_ros2/imu_ekf_config.py` | 厂商 EKF/launch 检查、补丁、回滚 |
| `board/simple_follower_ros2/simple_follower_ros2/drift_probe.py` | 只读漂移探针 |
| `board/simple_follower_ros2/test/test_imu_bias.py` | 校准/冻结/异常/协方差/健康测试 |
| `board/simple_follower_ros2/test/test_imu_ekf_config.py` | 补丁幂等/锚点/原子回滚测试 |
| `board/simple_follower_ros2/simple_follower_ros2/station_demo.py` | 任务启动/运行门控、状态字段 |
| `board/simple_follower_ros2/simple_follower_ros2/web_backend/state.py` | 三个状态字段默认值 |
| `lidar_web/docs/15_IMU_EKF去偏_20261031.md` | 实施与实测记录 |
