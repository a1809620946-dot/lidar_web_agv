# 修复执行日志 2026-12-02

## 修复 A：AMCL 参数调整

### 操作时间
2026-12-02 16:32 CST

### 修改文件
```
/opt/s100/releases/impl-9198df038916d98d.6yb0Xz/src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml
```
（install/ 下是同一文件的软链，自动同步）

### 变更内容
```diff
-    transform_tolerance: 1.0
-    update_min_a: 0.2
-    update_min_d: 0.25
+    transform_tolerance: 0.2
+    update_min_a: 0.02
+    update_min_d: 0.02
```

### 备份
```
param_S100_diff.yaml.bak-20261202
```

### 生效方式
重启 `s100-localization.service`（2026-12-02 16:40 CST）

### 验证
```
ros2 param get /amcl update_min_d  → 0.02 ✓
ros2 param get /amcl update_min_a  → 0.02 ✓
ros2 param get /amcl transform_tolerance → 0.2 ✓
```

---

## 修复 B：station_demo 收敛判据

### 操作时间
2026-12-02 16:36 CST

### 修改文件
```
/opt/s100/releases/return-brake-20261128.zJgh9s/src/simple_follower_ros2/simple_follower_ros2/station_demo.py
/opt/s100/releases/return-brake-20261128.zJgh9s/build/simple_follower_ros2/simple_follower_ros2/station_demo.py
（src/ 和 build/ 内容相同，editable install 直接读 build/）
```

### 备份
```
station_demo.py.bak-20261202（src/ 和 build/ 均已备份）
```

### 变更摘要

1. **新增 import**
   ```python
   from nav2_msgs.msg import ParticleCloud
   ```

2. **新增订阅**（`__init__` 中，紧接 amcl_sub 之后）
   ```python
   self.particle_cloud_sub = self.create_subscription(
       ParticleCloud, '/particle_cloud', self.particle_cloud_cb, scan_qos)
   self.last_particle_cloud = None
   ```

3. **新增回调**（`amcl_cb` 之后）
   ```python
   def particle_cloud_cb(self, message):
       """Cache latest particle cloud for convergence check."""
       self.last_particle_cloud = message
   ```

4. **收敛判据**（`_poll_departure_update` 中，`pilot.departure_update_result` 调用前）
   ```python
   # Convergence gate added 2026-12-02: require particle spread < 3 cm
   pc = self.last_particle_cloud
   if pc is None or len(pc.particles) < 100:
       return  # wait for cloud
   import numpy as _np
   _pos = _np.array([[p.pose.position.x, p.pose.position.y] for p in pc.particles])
   _std = _pos.std(axis=0).max()
   if _std > 0.03:  # 3 cm: not converged yet
       return
   ```

### 生效方式
重启 `station-web.service`（2026-12-02 ~16:42 CST）

### 验证
```
egg-link 解析路径 → build/ → "Convergence gate" 存在 ✓
新 PID = 34624（原 PID = 3762）✓
```

---

## 验证测试结果

### A 验证：45 秒静止测试（update_min_d/a = 0.02）
```
total drift   = 0.00 cm
max step      = 0.00 cm
std (x, y)    = (0.00, 0.00) cm
AMCL CPU      = 4.4%
```

### A 验证：连续 6 次零速更新跳变
```
update1: 0.00cm  update2: 0.00cm  update3: 0.00cm
update4: 0.00cm  update5: 0.00cm  update6: 0.00cm
max jump = 0.00 cm  ← 修复前最大 3.76 cm
```

### B 验证：收敛判据代码存在性
```
grep -c "Convergence gate" build/.../station_demo.py → 1 ✓
```

---

## 回滚方法

如需回滚，执行以下命令：

```bash
# A：恢复 AMCL 参数
cp /opt/s100/releases/impl-9198df038916d98d.6yb0Xz/src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml.bak-20261202 \
   /opt/s100/releases/impl-9198df038916d98d.6yb0Xz/src/wheeltec_robot_nav2/param/wheeltec_params/param_S100_diff.yaml
sudo systemctl restart s100-localization.service

# B：恢复 station_demo
cp /opt/s100/releases/return-brake-20261128.zJgh9s/src/simple_follower_ros2/simple_follower_ros2/station_demo.py.bak-20261202 \
   /opt/s100/releases/return-brake-20261128.zJgh9s/src/simple_follower_ros2/simple_follower_ros2/station_demo.py
cp /opt/s100/releases/return-brake-20261128.zJgh9s/build/simple_follower_ros2/simple_follower_ros2/station_demo.py.bak-20261202 \
   /opt/s100/releases/return-brake-20261128.zJgh9s/build/simple_follower_ros2/simple_follower_ros2/station_demo.py
sudo systemctl restart station-web.service
```
