# 一体化工作台：精确停靠调试（V3）

更新：2026-11-02。**D1～D3 已实现；D4 板卡部署、构建与静态验收完成；实体标签、实车运动与停靠精度尚未验收。**

本轮对应 `lidar_web/docs/33_精停调试V3改进方案_20261102.md`（以下简称“方案 33”）。
页面的目标是让调试**原因可见、入口可配、结果不被刷掉**，并把“标签居中/机械对齐”从一句口号拆成可验证的几何量。它仍是一个**独立手动调试页**：NAV_DOCK、自动倒车回 n3、传送带自动交接都不在本轮开放。

## 1. 本轮改了什么

| 方案条目 | 实现 |
|---|---|
| 统一入口评估（D1） | 新增纯函数 `evaluate_docking_entry()`；页面、HTTP、控制线程共用同一份 `can_start/code/blockers/warnings/checks` |
| 1 m 启动距离 | `entry_max_range`（0.20～1.00 m）按 ρ=√(z²+x²) 判定，1.00 m 通过、1.01 m 拒绝 |
| 横向/角度可配 | `entry_max_lateral`（0.02～0.30 m）、`entry_max_yaw_deg`（5～30°），不再写死 0.20 m / 25° |
| 入口稳定 | `entry_stable_seconds`（0.3～2 s），同时至少 5 个不同 stamp 的连续有效观测 |
| 终态保持 | 控制线程保存 `result`；页面刷新、参数读取、新图像都不会把它改回“仅观察”，直到下一次明确启动 |
| 操作 ID | 启动/配置返回 `request_id` 与 `operation_id`；页面追踪`accepted → running → finished/rejected`；结果未知时提示禁止重复启动 |
| 参数分组 | 28 个字段分 5 组：标签与标定、启动范围、接近控制、最终停靠、保护与停止；有“保守跑通/近距对接”预设 |
| 配置迁移（D2） | 旧 17 字段文件读入后补齐 schema 2 默认值，原值保留；超出新范围的旧值**不夹紧**，标记待人工复核并阻止运动 |
| 同步叠加（D2） | 由 `tvec/旋转 + marker_size + 相机内参` 反算四角像素（不是从 JPEG 猜）；JPEG 响应带 `X-Frame-Stamp`，只有标签 stamp 与画面 stamp 一致才画框 |
| 静态标定（D2） | 记录（实测机械间隙，相机 z）点，至少 3 点且离散度 ≤12 mm 才有效；未标定时目标 z<0.15 m 被拒绝；配置改变后自动标记“需重标” |
| 影子控制器（D3） | `docking_controller.py`：候选 `(v,w)`、单轨模型、2 s 时域 + 稳定基策略 rollout、四角视野预测、无解停车；**只预测，不驱动** |
| 近距语义 | `target_gap` 与 `target_distance` 二选一；间隙模式必须有有效标定；相机 z 与机械间隙明确区分 |
| 停止一致性 | 精停终态统一走 `StationController.begin_stop`，基于新鲜 odom 确认停稳后才写“达标”；取消也走同一条停止链 |
| IMU 冻结 | 启动后进入 `preparing`，要求 IMU 健康且偏置冻结 ack 为 CONFIRMED，否则 5 s 超时拒绝 |
| 反馈 | 固定操作栏（手机可见）、阶段状态、全部阻塞原因/超限量、aria-live、参数分组、旧文案更新 |

## 2. 操作顺序

1. **标签与相机**：ArUco Original / ID 582，黑色外边长 100 mm，实际打印量黑色外边缘。标签固定在工位传送带下方、与工位轴线对齐；相机尽量与车载传送带轴线对齐。标签随车动、与相机刚性固定时，页面提供不了到工位的相对运动反馈，必须先纠正布置。
2. **打开页面**：`http://192.168.100.1:8088` → 一体化工作台 → 精确停靠调试（Ctrl+F5）。打开只观察，不运动。
3. **启动相机**：等 `camera_fresh` 为真、内参有效。画面约 4 fps；切页、隐藏页面或取消“实时预览”后停止拉流。无新鲜帧时清空旧画面并显示原因。
4. **核对参数**：ID/边长必须与检测器一致；保存后等“参数已保存并应用”。改 ID／边长后要停止并重新启动本页识别。相机安装偏置（右偏/右偏角）应先量取填写，否则“居中”按相机轴线而不是车体轴线计算。
5. **静态标定（可选，但近距必须）**：
   - 车辆物理停止、姿态对正；
   - 在每个已量取的机械间隙（如 80/40/20 mm）下点“记录当前点”；
   - 至少 3 点后点“保存标定”；
   - 页面显示“标定有效 / 未标定 / 配置已改变需重标”。离散度大于 12 mm 会判无效并提示复查尺寸/外参/姿态。
6. **静态核对方向**：实尺对比至少 0.4/0.6/0.8 m，确认标签右移时横向读数为正、正对时角度接近 0°。方向反了先查相机安装与坐标约定，不要调大阈值绕过。
7. **启动**：确认车在安全位置、拓扑模式、退出手动驾驶、停止 NAV2、外壳与传送带净空足够；勾选本次现场确认，点“开始精停测试”。固定操作栏会依次显示：请求已提交 → 准备检查中 → 等待标签/回中接近 → 低速对接 → 稳定确认 → 停车确认 → 达标，或任一明确的拒绝/停止原因。
   - **开始按钮不可用时，固定栏会直接写出原因**（未勾选现场确认、模式不对、入口不满足、参数未保存、正在提交、车辆不忙等），不再“点了没反应”。HTTP 预检拒绝也会写入 `journalctl -u station-web.service`（`docking start rejected: ...`），控制线程接受后会记录“精停调试已接受（run ...）”。
8. **停止**：随时可点“停止测试”或“急停”。停止走统一停止状态机；急停沿用现有复位流程。关闭网页不会取消已启动的测试。
9. **导出**：`GET /api/v1/docking/report` 返回最近一次运行的 JSON（配置、入口判定、事件、终态、影子选择）。文件在板卡 `~/s100_data/docking_runs.jsonl`，超过 512 KB 轮转为 `.1.jsonl`。

## 3. 参数（schema 2，28 字段）

### 标签与标定

| 字段 | 默认 | 范围 | 说明 |
|---|---:|---:|---|
| marker_id | 582 | 0～1023 | Original 字典编号；改后重启识别 |
| marker_size | 0.100 m | 0.03～0.30 | 黑色外边长，必须与打印件一致 |
| camera_offset_x | 0 m | ±0.30 | 相机相对车体轴线右偏；标签在画面中心时，标签相对车轴右偏该值 |
| camera_offset_yaw_deg | 0° | ±15 | 相机轴线相对车体轴线右偏角 |

### 启动范围

| 字段 | 默认 | 范围 | 说明 |
|---|---:|---:|---|
| entry_max_range | 1.00 m | 0.20～1.00 | 相机光心到标签中心的**三维距离 ρ**；等值通过 |
| entry_max_lateral | 0.20 m | 0.02～0.30 | 入口横向偏差；扩大前须验证扫掠净空 |
| entry_max_yaw_deg | 25° | 5～30 | 入口姿态偏差，不是最终允许误差 |
| entry_stable_seconds | 0.5 s | 0.3～2.0 | 同时至少 5 个不同 stamp |

### 接近控制

| 字段 | 默认 | 范围 | 说明 |
|---|---:|---:|---|
| linear_gain / angular_gain | 0.30 / 0.50 | — | 旧比例控制增益；新控制器影子运行时仅作对照 |
| max_linear / max_angular | 0.04 m/s / 0.15 rad/s | 0.005～0.04 / 0.02～0.15 | 首轮不提高旧默认速度 |
| final_max_linear | 0.01 m/s | 0.005～0.02 | 进入近端范围后的速度上限，且 ≤ max_linear |
| final_zone | 0.15 m | 0.05～0.30 | 距目标多少米开始近端限速 |

### 最终停靠

| 字段 | 默认 | 范围 | 说明 |
|---|---:|---:|---|
| target_distance | 0.40 m | 0.05～0.90 | **相机轴向 z**；软件可表达 0.05，但 0.15 以下必须近距标定 |
| target_lateral | 0 m | ±0.15 | 目标横向位置（右为正） |
| target_yaw_deg | 0° | ±20 | 目标标签法线角度 |
| target_gap | 0 m | 0～0.30 | 目标机械间隙；0 表示按 target_distance，非 0 时必须有有效标定 |
| distance/lateral_tolerance | 0.020 m | 0.003～0.08 | 到位容差 |
| yaw_tolerance_deg | 3° | 0.5～10 | 到位容差 |
| stable_seconds | 1.0 s | 0.3～5 | 至少 3 个不同新鲜 stamp |

### 保护与停止

| 字段 | 默认 | 范围 | 说明 |
|---|---:|---:|---|
| lost_timeout | 0.30 s | 0.10～0.30 | 观测过期立即零速，不靠拉长丢标时间盲进 |
| abort_timeout | 5 s | 1～15 | 持续没有有效条件则退出 |
| max_duration | 30 s | 5～120 | 单次测试最长时间 |
| front_stop_distance | 0.30 m | 0.15～0.60 | 雷达前方 ±40° 停车阈值 |
| fov_margin | 5% | 3%～15% | 四角距画面边缘的最小余量 |
| centering_band | 5% | 2%～10% | 围绕标定目标投影的水平居中带 |

参数保存在 `~/s100_data/docking_debug.json`（原子写入、记录 revision/hash）。旧 17 字段文件自动迁移为 schema 2，原文件备份为 `docking_debug.schema1.bak.json`。**超出新范围的旧值不会被静默修改**：页面显示“需要人工复核”并阻止启动，直到人工重新保存合法值。

## 4. 状态与原因

启动判定返回全部 `blockers`（可多条）和 `warnings`，常用代码：

| 代码 | 含义 |
|---|---|
| CONFIG_INVALID | 配置缺字段/越界/关系冲突 |
| SETTINGS_ERROR | 参数文件损坏或待人工复核 |
| TARGET_NOT_SEEN / OBSERVATION_STALE | 没有标签 / 观测过期 |
| ENTRY_RANGE_EXCEEDED | ρ 超过 entry_max_range，带 measured/limit/excess |
| ENTRY_LATERAL_EXCEEDED | 横向超限（例如 -0.230 m 对 ±0.200 m，超出 0.030 m） |
| ENTRY_YAW_EXCEEDED | 角度超限 |
| ENTRY_FOV_MARGIN | 四角距边缘不足 |
| ENTRY_UNSTABLE | 稳定时间/帧数不足 |
| TARGET_NEAR_UNVALIDATED | 目标 z 低于已验证下限（未标定时为 0.15 m） |
| TARGET_GAP_UNCALIBRATED | 间隙模式没有有效标定 |
| ESTOP / TELEOP / NAV_ACTIVE | 急停、手动驾驶、NAV2 占用 |
| DETECTOR_* / FRAME_MISMATCH / SIZE_MISMATCH | 检测器数量、参数、坐标系、尺寸不一致 |
| CAMERA_NOT_READY / SCAN_STALE / OBSTACLE | 相机、雷达、障碍 |
| IMU_NOT_READY / IMU_FREEZE_ACK | IMU 健康或冻结握手 |

页面阶段：观察中、准备检查中、等待标签、回中接近中、低速对接中、稳定确认中、停车确认中、达标、已停止、未启动、故障。终态原因保持可见，`outside_entry` 不会再显示成“仅观察”。

## 5. 当前控制能力（重要）

- **实际驱动车辆的仍是旧比例控制器**：`v=min(max_linear, linear_gain·dz)`，`w=-angular_gain·dx`，yaw 只作准入/到位判据；进入 final_zone 后 v 受 final_max_linear 限制。
- 因此本轮**不能宣称“标签始终居中、车体最终平行”已实现**。它解决了入口可配、原因可见、结果保持、近距标定与叠加同步，但没有改变转向律。
- 新候选轨迹控制器 `docking_controller.py` 运行在**影子模式**：每 0.5 s 预测一次，页面显示它选择的 v/w、预测终态和与旧命令是否一致；**不驱动车辆**。计算超过 50 ms 会停用影子并记录，绝不复用旧的非零命令。
- 影子控制器只被离线仿真验证：从入口横向 ±0.10 m、角度 ±10° 的工况能在自身模型内收敛到容差；横向 ±0.15 m 且角度 ±10° 的组合会出现“到达目标距离仍无法对齐”的明确拒绝（需要重新摆位），不允许在终点原地旋转或倒车。
- 旧入口写死 0.20 m / 25° 的问题已修复，但入口能否放宽仍取决于视野、扫掠与现场净空；放大参数不会绕过 FOV/障碍/控制权检查。

## 6. 接口

| 方法与路径 | 功能 |
|---|---|
| GET `/api/v1/docking` | 参数、字段范围/分组、入口评估（全部原因）、识别/误差/角点、标定、影子预测、本次结果 |
| PUT `/api/v1/docking/config` | 提交完整参数（也接受旧 17 字段，自动补齐）；202 仅入队 |
| GET `/api/v1/docking/camera.jpg` | 最新 JPEG，带 `X-Frame-Stamp`；过期 503，no-store |
| GET `/api/v1/docking/report` | 最近一次运行记录 JSON |
| POST `/api/v1/docking/detector/start`、`stop` | 启停本页识别子进程；仅空闲 |
| POST `/api/v1/docking/calibration/point` | body `{"gap_m":0.08}`，记录当前静止观测 |
| POST `/api/v1/docking/calibration/fit` | 拟合/保存标定模型 |
| POST `/api/v1/docking/calibration/reset` | 清除点与模型 |
| POST `/api/v1/docking/start` | 需 `confirm_motion=true` 与当前 revision；返回 request_id/operation_id |
| POST `/api/tasks/cancel`、`/api/emergency-stop` | 复用现有停止/急停，精停取消会走 begin_stop |

## 7. 验证记录（本地，2026-11-02）

- Python：`417 passed / 9 skipped`（排除三项 ament 格式/版权 lint，本机无 ament 依赖）。覆盖入口边界（1.00/1.01 m）、-0.230 m 拒绝与超限 0.030 m、配置迁移/越界复核、FOV、近距未标定、稳定帧、终态保持、冻结超时、运行中传感器失效、标定拟合、几何投影、影子控制器方向/曲率/无解/收敛。
- 前端：真实 Edge headless 运行 `node test/test_docking_browser.mjs`，10 组通过：28 字段、打开不运动、JPEG、脏编辑保持、保存确认、启动确认、离页停流、失联禁用、390 px 手机布局、viewer 只读、无 JS 异常。
- 截图：`lidar_web/docs/evidence/docking_v3_ui/docking-desktop.png`、`docking-mobile.png`（本地 fixture，非板卡）。
- 未做：实体标签、实车运动、停止距离、重复停靠精度（V16）。`test_docking_frontend.mjs` 需要 jsdom，本机未安装，本轮用浏览器测试替代。

### 7.1 板卡静态验收（2026-11-02 16:34～16:37）

- `scripts/deploy-to-board.ps1 -WebOnly -Build`：板卡备份 `~/s100-backups/source-20261102-163444.tar.gz`；`colcon build --packages-select simple_follower_ros2` 成功（13.9 s）。脚本本身不重启服务。
- 服务重载：`sudo` 需要密码、本会话不可交互，改用同用户终止 `station_web` 节点，`Restart=always` 在 2 s 后自动拉起；新实例 16:35:39 就绪，日志无 traceback。**重载把模式从 TOPOLOGY 重置为 LOCALIZATION**，需要人工切回拓扑模式；没有自动切换。
- `GET /api/v1/docking`：28 字段、5 分组、`schema_version=2`、`revision=1`、无错误；旧 17 字段文件已迁移，备份为 `~/s100_data/docking_debug.schema1.bak.json`（`target_distance=0.36` 等原值保留）。
- 板卡页面（真实 Edge headless，只读）：28 个输入、阶段“观察中”、全部阻塞原因可见（无检测器/无标签/相机偏置未填）、0 个 JS 异常；启动按钮保持禁用。
- 状态：`state=IDLE`、`estop_active=false`、`docking.active=false`、`result=null`；未启动检测器、未启动相机模块、未发起任何测试。`/camera/color/image_raw/compressed` 当时没有发布者，页面显示“等待新鲜画面，请确认相机已启动”，需要现场点“启动相机”。
- 未验收：冻结/停止全链路需要一次真实运行，未执行；相机 JPEG、四角叠加、标定与影子预测均未在板卡上跑过。

## 8. 部署与回滚

- 代码在仓库 `board/simple_follower_ros2/`；部署脚本 `scripts/deploy-to-board.ps1 -WebOnly -Build` **不会重启服务**，要新代码生效需单独重载 `station-web.service`。静态文件与后端必须同时更新，否则新页面会读到旧后端的状态结构。
- 本次已部署：备份 `source-20261102-163444.tar.gz`，构建成功，`station-web` 于 16:35:39 重载。`sudo` 不可用时可用同用户 `pkill -TERM -f 'lib/simple_follower_ros2/station_web'`，由 `Restart=always` 自动拉起；不要直接杀 `ros2 run` 包装进程，避免留下孤儿节点。
- 回滚：解回上一份源码包（例如 `source-20261102-150228.tar.gz`）并重载服务；配置回滚用 `docking_debug.schema1.bak.json` 覆盖后重载（旧程序无法读懂 schema 2 时不可强行加载）。
- 回滚/重启不会恢复测试、不会自动运动；需要重新确认相机/标定状态，并把模式切回 TOPOLOGY。
- **不要**只部署静态文件或只重启一半；不要为验证近距而缩小 `marker_size`、放大容差、关闭雷达保护或丢标盲进。

## 9. 下一步（需现场授权）

1. 板卡部署 + 重载 + D4 静态链路验收（本轮未做）。
2. 实体标签实尺、相机偏置量取、近距标定；确认 0.15 m 以下的机械/视野/停车余量。
3. 影子控制器离线工况矩阵与现场只读对照；批准后才讨论接入真实控制。
4. 按方案 V01～V16 逐项记录；没有 V16 的重复对接数据，不得宣称高精度停靠达标。

可复现离线页面：本包目录运行 `python test/docking_ui_fixture.py`，访问 `http://127.0.0.1:18088`（画面标注 LOCAL UI FIXTURE，不连接机器人），另一终端运行 `node test/test_docking_browser.mjs`。

## 10. 视觉倒车末段修复（文档100，2026-11-11）

- 控制与到位统一使用 `retreat_target` 换算出的车辆纵向/横向位移；原始标签 z/x 差保留用于诊断，不再要求车体位置和标签投影同时重复。纵向/横向容差仍为各 0.03 m，角度仍为 5°，连续新鲜帧保持 1.2 s；原始与滤波姿态均须达标。
- 纵向已经到位而实际横向未达标时，停车报告位置不符，不继续倒退追横向；不增加原地旋转或向前补偿。
- 停滞检测使用最近 3 s 的首尾 0.5 s 中值，替代历史最小值；并接入任务累计轮程，区分“轮式里程计未推进”和“视觉位置无进展”。trace `progress` 保存窗口、视觉改善、轮程、指令速度和原因。
- 本车 n2 的末段退出速度由 0.005 调整为 0.020 m/s，远段 0.030 m/s。入口：工作台 → 选择 n2 → 节点属性 → 码头返航 → 接近终点速度。网页新配置默认 0.020，已存配置通过 graph 正常保存更新；通用控制库的历史默认仍兼容旧配置。
- 停车后的地图/里程计位置和朝向复核保留。注意现有 `_position_error` 有 0.10 m 下限，配置 `tolerance_m=0.05` 的有效复核范围是 0.10 m，不能将其描述成 5 cm。
- 最新失败 `mission-16f8ee6170cf48eb` 在 0.005 m/s 段 15.603 s 只累计 0.0209 m 轮程，末尾不再推进；改动不把这段已有失败记录改为成功。0.020 m/s 倒车有效性及停车余量仍需实车验证。

## 11. 精停端点复核与倒车朝向来源（文档101，2026-11-11）

- 实测任务`mission-9179a432a1194c7f`在距离0.38114m、横向0.00841m时，标签角2.785°相对目标6.5°差3.715°，超过旧3°容差；用户确认已机械到位。实验角度容差调整为5°，目标距离0.377m、目标横向0.0036m、目标角6.5°保留。已保存参数和n2绑定配置均须通过API更新，不能只修改调试页或旧任务快照。
- `DockingRun`首次进入目标距离带后锁定零速，最多`max(3s, stable_seconds+1s)`复核；必须不同新鲜帧持续满足原有稳定时长才完成。持续不符仍失败；距离抖动不再重新向前顶，冻结标签时间戳不算新证据。
- 实测任务`mission-0e88cd2c7cae46a9`倒车轮程0，首帧因标签法向角变化9.46°换算出-10.27cm横向而失败；相对配对odom实际转角约-3.20°。近似同帧回放采用相对odom旋转后横向约-0.87cm，可正常给出倒车指令。这是回放，尚非实车结果。
- 任务视觉倒车继续使用标签z/x平移，相对旋转改为当前标签时间戳配对odom yaw减去冻结标签时间戳配对odom yaw；不使用map yaw差补偿，也不重新置零odom。任务路径不回落到标签法向角，配对数据无效会停车。
- `observation_filter.heading_source=paired_odom`。保留raw_yaw_deg/marker_yaw_change_deg；filtered_yaw_deg兼容字段表示用于旋转换算的等效标签角，不是新的光学测量；odom_yaw_change_deg和heading_disagreement_deg说明两类观测差异。纯函数/不传heading的离线调用仍保留旧标签角中值方式。
- 10cm横向边界、视觉车体纵横各3cm/朝向5°、末段0.020m/s，以及停车后map/odom复核保留。这里的5°倒车朝向是相对odom转角；精停5°仍为标签角相对保存的机械目标，二者含义不同。
