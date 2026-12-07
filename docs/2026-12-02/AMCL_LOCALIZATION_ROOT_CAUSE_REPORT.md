# AMCL 定位静止位置跳变根因排查报告

**日期**：2026-12-02  
**排查人员**：Claude（通过 SSH 直连板端 192.168.1.102）  
**涉及地图**：site_20261202_0951 修订 2 / 拓扑修订 2  
**排查结论**：根因已确认，A/B 修复已完成，板端验证通过

---

## 一、背景与问题陈述

### 1.1 现象

| 任务时间 | 现象 |
|---------|------|
| 09:14、09:15 | 出发旋转阶段 MOTION_FEEDBACK_STALE，控制位姿陈旧 0.625 s / 0.683 s（超 0.5 s 门限） |
| 09:30 | 视觉位姿跳变 → position_jump_wait 循环 → LOST |
| 09:49 | 横向偏差 8.41 cm（旧地图，换图前） |
| 10:27、10:33 | 新图 rev1 标签观测角偏差 31.47°，横向误差 −9.32 cm |
| 13:33 | n10 → e16 后里程计平移 < 0.1 mm，地图定位修正 13.81 cm，车体距 e16 中线 15.81 cm，触发离站保护 |

### 1.2 核心问题

**车辆停止在 n1，调用 `/request_nomotion_update` 一次，AMCL 位姿单步移动了 5.9 cm（四步累计 6.8 cm）。全程车辆静止。**

---

## 二、板端环境确认

| 项目 | 值 |
|-----|-----|
| 操作系统 | Ubuntu 22.04 |
| ROS 版本 | Humble |
| AMCL 实现 | nav2_amcl，wheeltec_ros2 |
| AMCL 进程 | PID 7674，启动于 13:50（排查时） |
| 参数文件 | `/tmp/launch_params_pazhbsoo`（由 s100-localization.service 生成） |
| 参数源 | `/opt/s100/releases/impl-9198df038916d98d.6yb0Xz/src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml` |
| 地图文件 | `/home/wheeltec/s100_data/maps/site_20261202_0951/2/map.pgm`（246×435，res=0.05，origin=(−4.38,−20.5)）|
| station_web | `/opt/s100/releases/return-brake-20261128.zJgh9s/`（editable install → build/） |

---

## 三、问题定位过程

### 3.1 地图与外参核查（排除）

- `/map` 话题取值只有 `{0, 100}`，`convertMap()` 的 `==100` 判据完全正确，3076 个占用格全部识别。
- rev1→rev2 origin 从 `(−4.27,−20.4)` 变为 `(−4.38,−20.5)`（平移约 11 cm），但 active_map.yaml 已正确指向 rev2。
- 激光外参 `base_link→laser`：`(0.0316, 0.0001, 0.0950)`，`map→laser` 与 `amcl_pose + 外参` 完全自洽。
- **严格 3-DOF 刚体搜索**：最优修正仅 dx=+4 cm，dy=−2 cm，dth=−0.8°，残差 8.10 → 7.04 cm 再降不下去。**没有系统性刚体偏移，外参无误。**
- 扫描镜像/旋转假设全部试过，均不改善。

### 3.2 扫描与地图几何（排除）

分位数统计（近场对齐非常好）：

| 指标 | 值 |
|-----|-----|
| 残差中位数 | **0 cm** |
| 75 分位 | **5 cm** |
| 均值 | 13.9 cm（被 5–10 m 远距离束拖高） |

5–10 m 的 17 条束残差约 18 cm——地图远端表达不佳，导致这组束的 pz³ 接近常数，贡献极弱，属优化项，非根因。

### 3.3 AMCL 粒子云分析（确认根因）

AMCL 更新逻辑（`shouldUpdateFilter`）：

```cpp
bool update = fabs(delta.v[0]) > d_thresh_ ||   // update_min_d = 0.25 m
              fabs(delta.v[1]) > d_thresh_ ||
              fabs(delta.v[2]) > a_thresh_;       // update_min_a = 0.2 rad
update = update || force_update_;
```

车辆静止时 delta 恒为 0，`force_update_` 仅在 `nomotion_update` 时置位一次。

**问题链**：

1. 行进中每 25 cm 才更新一次，运动噪声（alpha1~alpha4=0.05, alpha5=0.2）把粒子云持续撑开。
2. 车停稳后 `shouldUpdateFilter()` 返回 false，粒子云**冻结**在弥散态——实测 20 s 内 `net=0.00 cm`，粒子散布 std≈(3.5, 9) cm。
3. 离站流程 `_poll_departure_update()` 只 `call_async` **一次** `nomotion_update`，收到"晚于请求时间的新 AMCL 位姿"就立即放行——等于对弥散云做**一次重采样**，均值随机挪 2–6 cm。

**精确权重验证**（用 AMCL 的 `p = 1 + Σ pz³` 公式，stride=4，对 501 个粒子逐一评分）：

```
min=11.02  max=18.35  ratio=1.66  ESS=495.4/501
```

权重比仅 1.66，重采样基本等于在先验里随机抽取，均值必然漂移。

---

## 四、决定性对照实验

| 配置 | 静止 N 秒结果 | 粒子云 std |
|-----|------------|----------|
| `update_min 0.25/0.2`（原值） | 20 s 内 net=0.00 cm（冻结），强制更新单步 2–4 cm | ≈(3.5, 9.0) cm |
| `update_min 0/0` | 15 s 内收敛，粒子云 std=(0.00, 0.08) cm | 0.3 cm 跨度 |
| **`update_min 0.02/0.02`（修复值）** | **45 s 内 0.00 cm 漂移，0.00 cm 最大步长** | **完全收敛，CPU 仍 4.4%** |
| 修复后零速更新 | **单步 0.00 cm** | — |

---

## 五、根因结论

> **根因：AMCL `update_min_d=0.25` / `update_min_a=0.2` 导致粒子云在车辆停止后长期冻结于弥散态（std ≈ 9 cm）。离站静态更新仅发一次 nomotion update 且无收敛判据，单次重采样在弥散云上输出随机位置，造成 2–6 cm 量级的虚假位移，触发 DEPARTURE_LOCALIZATION_SHIFT。**

这是唯一根因。地图、外参、TF 链路均正常，11 月 28 日的 TF 修复仍然有效。

---

## 六、修复方案

### 修复 A：AMCL 更新门限

**文件**：`impl-9198df038916d98d.6yb0Xz/src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml`

```diff
-    transform_tolerance: 1.0
-    update_min_a: 0.2
-    update_min_d: 0.25
+    transform_tolerance: 0.2
+    update_min_a: 0.02
+    update_min_d: 0.02
```

- `update_min_d/a 0.02`：每 2 cm 或 1.1° 更新一次，让粒子云持续跟踪真实位置。
- `transform_tolerance 0.2`：原值 1.0 s 过大，会让陈旧的 `map→odom` 通过时效检查，与 09:14/09:15 的 `MOTION_FEEDBACK_STALE`（0.625/0.683 s）同属一条隐患链。

### 修复 B：离站静态更新收敛判据

**文件**：`return-brake-20261128.zJgh9s/src/simple_follower_ros2/simple_follower_ros2/station_demo.py`

在 `_poll_departure_update()` 放行前加粒子云散布检查：

```python
# Convergence gate added 2026-12-02: require particle spread < 3 cm
pc = self.last_particle_cloud
if pc is None or len(pc.particles) < 100:
    return  # wait for cloud
_pos = np.array([[p.pose.position.x, p.pose.position.y] for p in pc.particles])
_std = _pos.std(axis=0).max()
if _std > 0.03:  # 3 cm: not converged yet
    return
```

同时新增 `/particle_cloud` 订阅（Best Effort QoS），缓存最新帧到 `self.last_particle_cloud`。

### 备份文件

| 文件 | 备份 |
|-----|------|
| `param_S100_diff.yaml` | `param_S100_diff.yaml.bak-20261202` |
| `station_demo.py` | `station_demo.py.bak-20261202`（src/ 和 build/ 均已备份） |

---

## 七、板端验证结果

```
=== 修复后参数核查 ===
update_min_d: 0.02 ✓
update_min_a: 0.02 ✓
transform_tolerance: 0.2 ✓

=== 进程重启 ===
s100-localization.service  已重启，AMCL PID 更新
station-web.service        已重启，新进程加载修改后的 station_demo.py
egg-link → build/ → "Convergence gate" ✓

=== 45s 静止测试 @update_min 0.02 ===
total drift=0.00cm  max step=0.00cm  std=(0.00,0.00)cm  AMCL CPU=4.4%

=== 零速更新跳变 ===
update1: 0.00cm  update2: 0.00cm  ...  全部 0.00cm
```

---

## 八、遗留观察项

### 8.1 n1 坐标偏差（需现场确认）

修复后 AMCL 收敛于 **(2.2536,−0.1005)**，距拓扑 n1 (2.280,−0.190) 约 **9.3 cm**（x 差 2.6 cm，y 差 9.0 cm）。

两种可能：
1. 车实际停短了 9 cm（机械精度问题）；
2. n1 坐标在 rev2 地图上标定有 9 cm 偏差。

**建议**：在现场用固定墙面或立柱量一次车体实际位置，与 AMCL 的 9.3 cm 偏差对比判断。

### 8.2 5–10 m 远距离束残差（优化项）

17 条 5–10 m 束残差约 18 cm，在似然函数中贡献接近常数（pz³ ≈ 0.003），稀释区分度。可考虑将 `laser_max_range` 收到 8 m，或打开 `do_beamskip`。这是优化项，不影响当前修复效果。

### 8.3 09:30 视觉位姿跳变（待追查）

09:30 任务收到约 45 ms 前的标签观测，`position_jump_wait` 循环后 LOST，属于视觉定位延迟问题，与本次 AMCL 根因独立。建议单独立项追查相机时间戳延迟。

### 8.4 10:27/10:33 标签角度偏差（待追查）

标签观测角 +28.97° vs 目标 −2.5°，相差 31.47°，发生在旧 rev1 地图下，与新地图无关。结合 10:33 的 −9.32 cm 横向误差，建议核查 aruco 外参标定。

---

## 九、后续建议

1. **立刻**：用当前修复后的配置跑一轮完整任务（n1→n2→n12，含精停），确认无 DEPARTURE_LOCALIZATION_SHIFT。
2. **近期**：现场量 n1 实际位置，决定是否修订拓扑坐标。
3. **近期**：追查 09:30 视觉延迟和 10:27 aruco 角度偏差。
4. **中期**：考虑 `laser_max_range` 收紧到 8 m 以提升似然区分度。
5. **中期**：在 CI 中加入粒子云收敛质量的回归测试，防止门限被意外修回大值。

---

*本报告由 Claude 通过 SSH 直连板端，完整实验数据基于板端实时测量生成。*
