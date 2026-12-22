# ZSY11 实车基线 · 580aba6d3dd99e7e

本次从 11 号车正在运行的 `station-web.service` 回收。通过已知 SSH 主机公钥、车载无线标识、服务启动目录和运行 API 核对身份。站控从 `/opt/s100/releases/p0-580aba6d3dd99e7e/simple_follower_ros2` 加载，镜像内其他同名模块可能属于旧版本。采集前后运行 ID 与活动图一致，现场站点使用 `test_route`，`ready=true`、`production_ready=false`。这是一份现场调试版本归档。

- 现场程序的 113 个文件逐项匹配[板端实现清单](../../board/simple_follower_ros2/simple_follower_ros2/implementation_manifest.json)。[源码映射与摘要](source-manifest.json)记录 198 个文件，含上述 113 项、清单本身、76 个 ArUco 文件、5 项服务配置及 S100 的 Nav2 参数、EKF 和车型配置。相同内容可复用旧目录中的文件，取证来源以 `board_path` 为准。
- [本次回归明细](verification.json)列出测试范围和遗留问题。[复盘手册](../../docs/134_AMR项目复盘/README.md)从任务、定位、控制、联调与现场数据展开。历史源码对照见 [102 板基线](../2026-12-14/README.md)。
- 私有归档在 PC 的 `lidar_web/releases/ZSY11-580aba6d3dd99e7e`。包含选定的运行程序、设备配置、站点库在线副本、地图、调试参数、两份补丁和 P0 任务证据。现场数据库有 79 条任务、30 条地图记录，完整性及外键检查通过。数据库含历史状态，仅供离线研究与恢复评估。

## 版本变化与运行边界

1. 11 号车为 S100 差速底盘，雷达服务显式传入 `ls_N10Plus_uart`，相机服务显式传入 `astra_pro`。配置源文件 `src/.../wheeltec_param.yaml` 的 `car_mode` 是 `S100_diff`，安装目录 `install/.../wheeltec_param.yaml` 为 `mini_mec`。该车两份 YAML 已分别保存在本地。仓库映射到已核对的安装副本。检查设备时从实际 launch 参数、URDF、TF 和工作空间覆盖顺序入手。重新构建厂家包可能改变解析结果。
2. 控制器使用 `S100_DOCK_Z_PROFILE=astra_pro_zsy11_v1` 和 `S100_RETURN_TF_WAIT_SECONDS=0.75`。历史 12 月 16 日版 `impl-80662591937cafbc` 经视野补丁 `impl-a92344a2689dc4c6`，再经 P0 补丁得到 `impl-580aba6d3dd99e7e`。`deployment/zsy11` 记录的是关键服务覆盖项，最后一项 `ExecStart` 依赖已安装的对应发布目录。
3. P0 补丁涉及三处行为。交接停稳后允许一次有条件原地微调。视觉末段满足法线异常判据时先锁零速，最多等 1.2 秒重新采样。直线倒车单次零速恢复预算 1.6 秒，TF 无进展 750 ms、位姿年龄 250 ms，每段最多两次恢复。性能监控采集时关闭。
4. 末次两批实际起跑 7 圈，完成 5 圈。两次失败发生在首站视觉末段，日志均为 `ENTRY_FOV_MARGIN`。另有 2 次回环在相机预检时被拒绝、2 次纯导航成功。两批墙钟年份不一致，任务按会话和写入顺序核对。[完整复算](../../docs/134_AMR项目复盘/04_最后七圈与视野复算.md)

## 从干净工作区复核

在仓库根目录运行以下 Python 代码。校验直接读取签出文件字节。仓库用 `.gitattributes` 保留部分板端原始换行，编辑器自动统一行尾可能改变摘要。

```python
import hashlib
import json
from pathlib import Path
import sys

base = Path("baselines/ZSY11-580aba6d3dd99e7e")
record = json.loads((base / "source-manifest.json").read_bytes())
for item in record["public_files"]:
    actual = hashlib.sha256(Path(item["path"]).read_bytes()).hexdigest()
    assert actual == item["sha256"], item["path"]

sys.path.insert(0, "board/simple_follower_ros2")
from simple_follower_ros2 import implementation_id

info = implementation_id.snapshot()
assert info["complete"] and info["declared_match"] and not info["dirty_files"]
assert info["source_digest"] == record["source_digest"]
print(info["implementation_id"], len(info["files"]), len(record["public_files"]))
```

预期 `impl-580aba6d3dd99e7e 113 198`。本次在独立工作树复跑 39 个 PC 测试模块，901 项通过、4 项失败、9 项跳过。4 项均位于 `test_localization_health.py`，在父提交 `729241c` 的干净副本重放同一模块也出现相同失败。当前 `localization_health.Thresholds` 的组合位姿年龄、边静默和进度静默上限均为 1.0 s，判断使用严格大于。历史测试仍期望 0.75 s 或在恰好 1.0 s 时触发。9 项停车路径测试依赖 `rclpy`，当前 Windows 环境跳过。早前热补丁目录 599 项通过、4 项失败属于另一份测试集合，详见手册第 02 章。
