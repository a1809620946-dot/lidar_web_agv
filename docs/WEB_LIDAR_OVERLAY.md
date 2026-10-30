# 拓扑实时对齐（网页版 2D Pose Estimate）

> 版本：2026-10-30 · 适用 `station_web`（RDK X5，`http://192.168.100.1:8088`）
> 目标：在拓扑页看见**激光点云 + 车体位姿**，先对齐地图，再标点。
> 不引入 rosbridge、不新增端口/服务、不改控制链路。

---

## 1. 用之前

1. 板卡上 **底盘 + 雷达** 已启动（`/api/v1/status` 里 `base_available`、`lidar_available` 为真）。
2. 已启动 **localization** profile（模式必须是 `LOCALIZATION` 或 `TOPOLOGY`，
   `amcl_available=true`）。
3. 浏览器打开工作台 → 「拓扑编辑器」页签。

> 没启动 localization 也没关系：拓扑页会显示黄色门控条，点「启动 localization」即可
> （只启动服务，不会让车移动）。底盘/雷达没起时，门控条会直接说明缺哪一项。
> 重启 `station_web` 后模式会回到 `IDLE`，AMCL 位姿缓存也会清空：
> 需要重新启动 localization profile，再按第 2 节设一次初始位姿。

---

## 2. 操作（约 1 分钟）

```text
① 打开「实时对齐」
      └─ 画布左上角出现图例：● 激光  ▲ 车体  + 状态 + 点数/线数
② 看车箭头与墙是否重合
      ├─ 重合 → 直接标点
      └─ 不重合 → ③
③ 点「设置初始位姿」
      ├─ 若工具栏下有黄色门控条：先点「启动 localization」，等门控条消失
      ├─ 在地图上“点住车实际所在位置”
      └─ 拖出车头方向（拖动 < 4 px 会提示重拖）
④ 浮条显示 (x, y, yaw°) → 点「确认」
      └─ 服务端发 /initialpose，等待新的 /amcl_pose
⑤ 出现“已对齐” → 点云应与墙体重合 → 开始加点/连线/保存
```

辅助按钮：

| 控件 | 作用 |
|---|---|
| 点云：全量 / 半量 | 全量发送 540 线（≈39 KB/s）；半量隔点绘制，低端平板用 |
| 定位到车 | 一次性把视图平移到车当前位置（不改缩放） |
| 跟随车 | 视图持续跟随车；标定时建议关闭 |

**取消**：确认条上的「取消」或 `Esc`。取消不会发任何请求。

---

## 3. 状态提示对照

| 图例文字 | 含义 | 处理 |
|---|---|---|
| 等待视觉流数据… | WebSocket 尚未收到帧 | 等 1 s；仍无则看诊断页 |
| 视觉流断开，正在重连… | 网络/板卡断开，指数退避重连（0.5→10 s） | 等；检查 WiFi |
| 等待雷达数据 | 没有 `/scan`，或超过 1 s 未更新 | 启动雷达 |
| 无位姿：用「设置初始位姿」拖出车的位置与朝向 | 定位已就绪，但还没有 AMCL 位姿 | 按第 2 节第 ③ 步操作 |
| 定位未启动：先启动 localization | 当前模式不是 LOCALIZATION/TOPOLOGY | 点黄色门控条的「启动 localization」 |
| AMCL 尚未就绪，请稍等… | 服务刚起，AMCL 还在初始化 | 等几秒 |
| 位姿 30 s 未更新（静止时可能正常） | AMCL 停车时不主动重发，属正常 | 需要时重设一次 |
| 雷达帧是 laser_link（与 laser 相差 180°），已拒绝绘制 | 话题帧名被改错 | 改回 `laser`；不要用 URDF 的 `laser_link` |
| 数据延迟（超过 2.5 s） | 客户端超过 2.5 s 没收到帧 | 检查网络/板卡负载 |

黄色**门控条**（工具栏下方）说明当前为什么不能设位姿；确认条里的红字
`#wbPoseError` 给出具体原因（409 模式不对、10 s 没等到 AMCL 等）。
两者都不会被页面顶部的状态提示覆盖。

---

## 4. 坐标与激光帧（关键）

`/scan` 的 `frame_id` 是 **`laser`**，不是 URDF 的 `laser_link`：

| 变换 | 平移 | yaw |
|---|---|---|
| `base_link → laser` | `(0.089, 0.001, 0.083)` | **0** |
| `base_link → laser_link` | `(0.156, 0.000, 0.118)` | **π（180°）** |

投影公式（`web/geometry.js`，已有单元测试锁定）：

```text
lx = r·cos(a) + 0.089
ly = r·sin(a) + 0.001
map_x = x + cos(yaw)·lx − sin(yaw)·ly
map_y = y + sin(yaw)·lx + cos(yaw)·ly
```

**绝不要**给 `laser` 再加 180°。若收到 `frame_id=laser_link`，前端会拒绝绘制并给出提示，
避免“点云画在车后面”这种看起来像 bug、实际是坐标错的假象。

---

## 5. 性能与限制

| 项 | 实测/预算 |
|---|---|
| 视觉流 | 1 条 `/ws/visual` 同时服务三维视图与拓扑叠加层 |
| 点数 | 540 线全量；有效返回约 265～270 点（其余为无回波 `null`） |
| 帧率 | 9.2 fps / 客户端（服务端上限 10 Hz） |
| 带宽 | 3.79 KB/帧，约 35 KB/s / 客户端（双客户端 70 KB/s） |
| 板卡 CPU | 双客户端推流增量 **4.6% 单核**（2.3%/客户端）；基线 34% 是雷达+AMCL 的 ROS spin 成本 |
| 延迟 | 校正时钟差后 p50 67 ms / **p95 114 ms** |
| 内存 | 5 分钟 RSS 85.1 MB，增长 0 MB |
| 客户端上限 | 2（一页只占 1 个；第二个设备仍可接入） |
| 页面隐藏/切走 | 最后一个订阅者退出即断开，板卡侧客户端数归零 |

限制：

- 只做 2D 标定所需：无 3D 点云、TF 树、costmap、路径。
- 点云按 AMCL 位姿投影；AMCL 没位姿时不画点云（避免画在错误位置）。
- 现场杂物/人/未建图区域会产生“落在空地”的点，属正常，不是坐标错误。

---

## 6. 故障排查

| 现象 | 先看 |
|---|---|
| 叠加层一直“等待雷达数据” | 模块页启动雷达；`ros2 topic hz /scan` |
| 按钮「设置初始位姿」灰色 | 没有活动地图，或页面还没加载完图 |
| 确认条红字 409 `mode_denied` | 当前不是 LOCALIZATION/TOPOLOGY：点门控条的「启动 localization」 |
| 确认条红字“10 s 内没有收到新的 AMCL 位姿” | `amcl_available` 是否为真；localization 是否真的起了 AMCL |
| 点云整体偏移/旋转 | 先确认用的是 `laser` 帧；再重设初始位姿；最后看地图 revision 是否为活动图 |
| 页面关掉后客户端不归零 | 诊断页 `visual.clients`；等 1–2 s（WS 关闭是异步的） |

---

## 7. 验收与回归

```powershell
# 浏览器端到端（会打开/关闭叠加层、拖拽设位姿但不确认发送）
node scripts\ui_smoke_test.mjs --url http://192.168.100.1:8088 --screenshot out.png

# 完整负载 soak（CPU/内存/重连/控制响应；不发 /cmd_vel）
node scripts\visual_soak_test.mjs --seconds 300 --clients 2 --require-scan `
  --json soak.json

# 单元/契约
cd board\simple_follower_ros2
python -m pytest test\test_visual_streams.py -q
node --test test\test_lidar_web_frontend.mjs test\test_teleop_frontend.mjs test\test_teleop_runtime.mjs
```

`ui_smoke_test.mjs` 现在会额外断言：

- 三维 + 拓扑只产生 **1 条** `/ws/visual`；
- 板上 `visual.clients == 1`；
- 关闭叠加层并暂停三维后 `visual.clients == 0`；
- 拖拽能生成带 yaw 的确认条，取消后 **不产生** `/api/v1/localization/initial-pose` 请求；
- localization 未启动时，拓扑页显示门控原因，点“确认”得到**内联报错且不发请求**
  （该 3 项在 localization 已启动时按条件跳过，因此 IDLE 下为 25 项、运行中为 22 项）。

---

## 8. 安全边界

- 「设置初始位姿」只告诉 AMCL 车在地图哪里，**不会让车移动**。
- 本功能不发布 `/cmd_vel`、不创建任务、不改急停/手动驾驶逻辑。
- 实车运动仍需单独授权，并按现场规程有人看护。
