# 03　PLC 与站控联调

**现场问题**　PLC 读到 HR3=2，能马上让下一台设备进入车道吗？

此时板端读到了目标红外，传送带两路输出已关闭，车还停在工作台前。现场应由 PLC 确认机械臂已完成作业并退出干涉区，再给本趟下料放行。车端复查倒车条件、回到交接点并确认停车后，Bridge 才写 HR5=1。车道是否可供其他设备使用，还要看现场工位的安全条件。

本章以 PC 端 `bridge/v8/src` 的 R7「PLC 外部控制」和 11 号车 P0 包的 `simple_follower_ros2` 为准。下文以文件名和函数名定位源码。旧「AGV–PLC 桥接」页的双站流程使用另一套协议，阅读 R7 从 `external_plc.py` 开始。

## 1　先分清谁在控制什么

```text
PLC 扫描程序     ⇄   PC Bridge                 ⇄   板端站控                 →   执行机构
保持寄存器           读写、边沿判定、任务编排       路径、精停、互锁、返航         底盘和传送带
                Modbus TCP                  HTTP /api/v1
机械臂完成信号 → PLC                           板端直接采集 DI5、DI6 ← 红外传感器
```

| 页面设置 | 数据和动作实际发生在哪里 |
|---|---|
| PLC 模拟器，仿真小车 | PC 监听 `127.0.0.1`，页面用本地 Modbus 客户端写入。仿真中 N1、N2 是普通点，N3、N4 是码头，界面可模拟 DI。 |
| PLC 模拟器，连接实车 | 同一个本机从站接收 PC 指令，板端实际导航、启带、倒车。站点以活动拓扑为准。 |
| PLC 直连，通信调试 | PLC 是服务端，PC 是客户端。页面可以手写命令寄存器，**这些写入会真实到达 PLC**。此模式没有车辆任务线程。 |
| PLC 直连，连接实车 | PLC 写命令，Bridge 轮询并回写反馈，禁止从该页手写命令。板端按任务阶段决定动作能否执行。 |

R4 先给前置红外触发后的机械臂作业预留延时。R5 增加下料放行和返航停车反馈。R6 的单次调试允许任选码头、单独预选上下料，实际动作等待 PLC 发令。R7 再拆出取货放行、停车反馈，避免两种动作共用一对信号。各版验证范围可查 `bridge/v8/API与验证.md`。

## 2　按一次握手理解八个寄存器

下表用 Modbus 协议的零基偏移。设备手册若从 40001 编号，HR0 对应 40001，HR7 对应 40008。每个地址是一个 16 位保持寄存器。HR6 和 DO6 分属协议和物理输出，写 HR6 的含义是放行取货返航。

| 地址 | 直连实车写入方 | 值与生效时机 |
|---|---|---|
| HR0 | PLC | 非零新站号 N 对应拓扑 `nN`，0 用于复位。 |
| HR1 | PLC | 在码头收到 HR2=N 后发新方向。1 为上料，反转 DO6，检测后置 DI6。2 为下料，正转 DO7，检测前置 DI5。0 为复位。 |
| HR2 | Bridge | 普通点停车成功，或码头精停确认后进入等方向阶段，写 N。码头停带后清零。 |
| HR3 | Bridge | 目标红外触发并确认停带后写方向值，1 上料完成，2 下料完成。 |
| HR4 | PLC | 下料后本趟倒车放行，HR3=2 后给 0→1。 |
| HR5 | Bridge | 下料返航停车确认，成功写 1。 |
| HR6 | PLC | 上料后本趟倒车放行，HR3=1 后给 0→1。 |
| HR7 | Bridge | 上料返航停车确认，成功写 1。 |

以下以模拟器 N3 下料为例，初始命令均为 0。横向读每行，先问发生了什么，再看允许哪一步。

| 事件 | Bridge 阶段 | HR0～HR7 的一个有效快照 |
|---|---|---|
| 下发 N3 | NAV | `3 0 0 0 0 0 0 0` |
| 精停确认 | WAIT | `3 0 3 0 0 0 0 0` |
| 指令正转，等待前置 | BELT | `3 2 3 0 0 0 0 0` |
| DI5 触发且停带 | PERMIT | `3 2 0 2 0 0 0 0` |
| PLC 放行，满足延时后提交返航 | DELAY → RETURN | `3 2 0 2 1 0 0 0` |
| 本趟返航停车成功 | IDLE，单次为 FINISHED | `3 2 0 2 1 1 0 0` |

下料延时从 Bridge 处理停带、写 HR3=2 后起算，默认 1 秒，可设 0～300 秒。若 0.8 秒后收到放行，在默认配置下还需约 0.2 秒加轮询开销。若第 4 秒才收到放行，延时已经满足。设置 0 秒也要等放行。取货走 HR6、HR7，无前置延时。提交倒车前读到放行撤回，状态退回 PERMIT。倒车已提交后，清放行位无法中止倒车。

### 为什么一次 PLC 写入可能没有动作

- **程序看变化。** 直连实车初始化时 Bridge 清 HR5、HR7、HR2、HR3 并回读，首次命令值只作基准。忙时提前下发的站号、到站前收到的方向均被消费，之后需要重新发令。相同值重发先给 0，确认读到 0 再写。轮询循环每次等待约 150 ms，加上通信耗时，单扫描脉冲容易错过。
- **预选决定允许的范围。** 单次 `ARMED` 只接收预选码头的新站号，到站后还须匹配方向。完成进入 `FINISHED`，要重新预选或恢复常规。普通点在 HR2 确认后即可派下一站。
- **反馈有生命周期。** 直连常规模式已回到 IDLE，且 HR3 与停车位匹配时，HR0、HR1 双零可清 HR3。停车确认保留到接收新站号或重新初始化。再次测同站先复位 HR0、HR1 和对应放行位。把上一趟的高电平当成本趟同意，会提前放车。

读 `plc_client.py` 的 `PlcRegisters.initialize/_accept/take_permit`，再读 `external_plc.py` 的 `Registers.permit_changed` 和 `MissionSession.cycle`。直连每轮以 FC03 读八个字，用 FC16 一次写 HR2、HR3，用 FC06 单写 HR5 或 HR7，并读回核对。这样停车反馈不会覆盖夹在中间的 PLC 放行位。一次 FC16 只覆盖这一对字，跨 PLC、PC 和板端的整趟流程仍需逐步确认。

## 3　从寄存器追到板端代码

1. **发车前检查。** `Board.preview` 读活动图和能力，选择 `auto_entry`。普通点用 `NAV_ONLY`，码头要求 `external_plc_dock=1`，用 `NAV_DOCK` 和 `external_plc=true`。板端 `web_backend/site_service.py::_prepare_auto_route` 核对位姿、激光、轮速、地图与拓扑版本。预览成功后带路线和码头摘要提交。直连时 `before_submit` 再读 HR0，避免预览期间换站。
2. **只认本次任务。** `Board.start` 创建 `request_id`，响应给出 `mission_id`。轮询核对请求、任务、目标和类型。码头到站要求车辆处于 `CONVEYOR_TASK`，任务归属一致且交接阶段为 `WAIT_DIRECTION`。此时精停已确认，同一笔任务仍在运行。
3. **命令和执行分开确认。** `POST /api/v1/missions/{mission_id}/external-transfer` 受理 `forward`、`backward` 或 `return`。HTTP 202 表示入队。板端 `station_demo.py::_tick_external_transfer` 每次检查互锁并读目标 DI。启动时若目标 DI 已高，可能直接停带确认。Bridge 要看到 `SENSOR_STOPPED`、`sensor_hit` 和匹配方向才回写 HR3。排查“没转就完成”先查遮挡、接线和初始电平。
4. **倒车前再检查。** Bridge 负责 PLC 放行和延时，板端 `_finish_plc_handoff` 核对交接阶段、DO6/DO7 软件输出状态、底盘互锁、定位和融合位姿，再检查后方雷达覆盖与净空。最终 `Board.poll` 要求本任务 `SUCCEEDED`、`stop_confirmed=1`、码头阶段 `AT_DOCK`，再由 Bridge 写对应停车位。板端接口没有独立读取 HR4/HR6，直接调用交接接口会失去 Bridge 这一层的 PLC 工艺判定。

## 4　互锁、故障和排查顺序

**精停确认后为什么还不能立即启带？** 站控停车证明需要 0.5 秒。传送带的 `ChassisMotionGuard` 还要求静止累计 0.8 秒、轮速接收年龄不超过 0.5 秒、近期 0.6 秒内没有非零运动命令。外部控制在 STARTING 阶段若只差静止时长，可等最多 2 秒。运行中触发互锁会终止流程。`InterlockedOutputs` 切换方向先断开反向输出，默认死区 0.1 秒。目标红外等待上限 35 秒，等方向和停带后等放行分别有 380 秒的板端限时。软件记录的输出关闭只能说明已执行停带指令，机械惯性和工件位置仍需实测。

| 现场现象 | 优先检查 | 恢复依据 |
|---|---|---|
| 有站号，无任务 | 是否新值、预选状态、路线预览、提交前 HR0 是否变化 | 查 Bridge 日志和 `request_id`。创建响应丢失时按请求号查询最近任务，确认本趟归属再处理，避免重复派车。 |
| 有 HR3，车不退 | 上下料方向、对应放行边沿、剩余延时、板端 `plc_return_precheck` | 先确认机械臂退出、目标信号正确。若已提交返航，继续看定位、里程计和后方雷达拒绝原因。 |
| Bridge FAULT 或断连 | 反馈寄存器是否被其他程序覆盖，板上任务是否仍在运行 | Bridge 尝试取消本次任务。断网时取消可能无法送达，先核对现场停车、停带、车端终态及 PLC 保留值，再重连。 |
| 站控 FAULT | 核对停车证据、底盘数据、急停、任务和遥控占用 | 停车未确认时保持零速。现场确认静止、解除占用且数据恢复后，由管理员点「复核停车」。`recheck_stop` 重新收集停车证据，通过后回到 IDLE，原失败记录保留。 |

操作员在自动传送带阶段按下停止会终止流程并禁止自动倒车。故障复盘时同时记录 HR0～HR7、Bridge 阶段、请求号、任务号、车端阶段、首个拒绝原因。若 HR2 之前已经精停失败，排查应回到交接位姿和视觉观测。

## 5　无车复现实验与面试准备

在独立测试环境运行，关闭占用本机联动锁的 Bridge 会话。两组命令分别在注明的源码目录执行。PC 使用 Python 3.11 以上，站控测试另需 pytest 和项目依赖。

```powershell
# bridge/v8/src
python -B -m unittest test_external_plc test_plc_client

# 含 simple_follower_ros2 和 test 的 P0 源码目录
python -B -m pytest -p no:cacheprovider -q --basetemp "$(Join-Path $env:TEMP ('s100-bridge-'+[guid]::NewGuid().ToString('N')))" test/test_external_dock.py test/test_conveyor_control.py test/test_conveyor_dock_integration.py test/test_conveyor_tasks.py test/test_plc_link_cancellation.py
```

本次复跑，Bridge 两个模块 49 项通过。板端五个测试模块在 PC 上运行，独立 P0 热补丁目录为 54 项通过，Git 发布分支的测试目录为 57 项通过。两处使用相同版本的站控运行文件，Git 目录多了三项回归。Bridge 使用本机 Modbus TCP 与模拟站控，板端使用模拟传感器、控制器和输出。R7 现场 PLC、车辆与机械臂三方带料联测仍缺验收记录。

**练习**　从 `test_plc_client.py` 的 `test_permission_revoked_during_delay_blocks_return` 开始。画出 HR3=2、HR4 上升、撤回、再次上升各时刻。先预测 `actions` 和 HR5，再运行测试核实。然后看 `test_no_parking_ack_without_stop_confirmation`，解释为什么控制器返回成功仍有可能不写停车确认。

**面试追问**　如果 PLC 重启后仍保持上次站号，怎样防止重复搬运？先讲清当前的初值基准、边沿判定、反馈回读和 HTTP 请求号。现有八个寄存器里缺少跨重启的业务流水号，遇到反馈丢失，操作员仍需对账。若下一版允许双方改协议，可以加入持久化任务序号及对应完成序号，用断电重连和重复报文测试验证幂等性。
