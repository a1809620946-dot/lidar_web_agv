# 网页建图（SLAM）：建图 → 保存 → 激活替换

> 版本：2026-10-31 · 适用 `station_web`（RDK X5，`http://192.168.100.1:8088`）
> 目标：不用 RViz、不用 SSH 拷文件，在网页里**建一张新图、存到板卡、替换当前定位地图**。
> 不引入 rosbridge、不新增端口、不改控制/急停/手动驾驶逻辑。

---

## 1. 用之前

1. **底盘 + 雷达**：开机后由 Web 服务自动启动（3 s 后）。若右上角显示红色「底盘/雷达未启动」，
   点旁边的 **「启动机器人」** 即可；也可以用「系统模块」手动启停。
   一屏确认：`http://192.168.100.1:8088/status`（纯 HTML，不需要登录）。
2. 用 `admin` 角色（auth 未启用时默认就是 admin）。
3. 车停在**有空间**的地方：建图要动车，先确认周围 ≥1 m 净空、实体急停拿在手上。

> 建图模式**不需要** localization/AMCL；开始建图会自动把 localization 停掉。

---

## 2. 操作（约 3 分钟）

```text
① 打开工作台 → 「建图与地图」页签
② 点「开始建图」
      └─ 模式变成 MAPPING，左边画布开始出图（车头箭头=当前位置）
③ 用「手动驾驶」低速走一圈（0.10 m/s / 0.35 rad/s）
      └─ 走完回到起点附近，让最后一段与第一段有重叠（建图质量更好）
④ 填地图名称 → 「保存到板卡」
      └─ 状态显示“已保存 xxx rN：到底下「地图版本」激活替换”
⑤ 点「停止建图」
      └─ 未保存时会二次确认（停止后未保存的图会丢）
⑥ 在「地图版本」里找到刚才那张图 → 「激活替换」→ 确认
      └─ 写 ~/s100_data/exports/active_map.yaml，并自动重启 localization
⑦ 到「拓扑编辑器」重新「设置初始位姿」
      └─ 新图的坐标系和旧图不同，拓扑点位必须在新图上重标
```

**下载备份**：每张地图卡片上的「下载」会拿到 `map.yaml + map.pgm` 压缩包，
可以存到 PC；需要时用同一页的「导入外部地图」传回去。

---

## 3. 界面上都有什么

| 区域 | 内容 |
|---|---|
| 实时建图 | `/map` 的实时渲染（PNG，原来是 1 MB 的 JSON 数组），车头箭头是 SLAM 的 `map→base_footprint`；底部显示 `seq / 地图尺寸 / 更新时间 / 空闲面积 / 墙格数` |
| 建图控制 | 「开始建图 / 停止建图」+ 各 profile 的启停；门控原因会直接写在标题下（底盘未就绪、雷达未就绪、急停、角色不够） |
| 保存地图 | 保存的是**候选项（candidate）**，不会自动替换活动地图；保存进度由状态字段驱动（`map_save_state`） |
| 导入外部地图 | 上传 PGM+YAML（P5 / maxval 255），同样先成为 candidate |
| 地图版本 | 每张图的缩略图、分辨率、时间、状态；「激活替换」「下载」；当前活动图高亮 |

---

## 4. 背后发生了什么

| 动作 | 后端 |
|---|---|
| 开始建图 | `POST /api/v1/profiles/mapping/start` → `systemctl start s100-slam.service`（只起 `slam_toolbox` + `map_saver` + lifecycle manager，**不再**起底盘/雷达） |
| 实时出图 | `slam_toolbox` 发 `/map` → `MapBuffer` 存格子 → `png` 编码后经 `/ws/map` 单客户端推送（1 Hz，约 10–40 KB/帧） |
| 保存 | `POST /api/v1/mapping/save` → 命令总线 → `/map_saver/save_map` → 写 `~/s100_data/exports/candidate-<名>-<ts>.{yaml,pgm}` → `import_map` 入 SQLite（同名地图自动变成 r2/r3…） |
| 停止 | `POST /api/v1/profiles/active/stop` → `systemctl stop s100-slam.service` |
| 激活替换 | `POST /api/v1/maps/{id}/{r}/activate` → 更新 SQLite + 重写 `active_map.yaml` + `pose_required=true` + 重启 localization（loading 新图） |
| 下载 | `GET /api/v1/maps/{id}/{r}/download` → zip(map.yaml, map.pgm) |
| 缩略图 | `GET /api/v1/maps/{id}/{r}/preview.png` → 服务端把 PGM 转 PNG |

服务/端口没变；建图只用到 `s100-slam.service`，它与 base/lidar 单元互不干扰。

---

## 5. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| 点「开始建图」按钮是灰的 | 底盘或雷达未就绪（看按钮下面的提示）；或不是 admin |
| 画布一直「等待 /map」 | 没在 MAPPING 模式；或地图流被另一个页面占用（同时只允许 1 个，刷新会自动重连） |
| 「保存到板卡」是灰的 | 只有 MAPPING 模式可保存；先开始建图 |
| 保存失败：服务未就绪 | `map_saver` 没起来（s100-slam 没 active 或刚好在重启），等 2 s 重试 |
| 激活返回 409 `profile_running` | 还在 MAPPING/TOPOLOGY/LEGACY_NAV；先停止 profile |
| 激活后定位不对/点位错位 | 新图要用新的初始位姿；旧拓扑图绑定旧图 revision，必须在新图上重标 |
| 车不动 | 手动驾驶需要 base 就绪、无任务、无急停；先在工作台「手动驾驶」拿控制权 |

---

## 6. 相关文档

- 拓扑对齐：[`WEB_LIDAR_OVERLAY.md`](WEB_LIDAR_OVERLAY.md)
- 模式/地图/门控实现记录：`docs/P1_P4_WORKBENCH.md`
- 本次修复记录：`C:\Users\ZSY\Desktop\agv开发\lidar_web\docs\08_Web建图_20261030.md`
