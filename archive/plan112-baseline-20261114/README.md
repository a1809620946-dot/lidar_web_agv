# Plan 112 基线 / 回退包（2026-11-14）

本目录是执行 [112 号方案](../../../lidar_web/docs/2026-11-14/112_精停漏洞修复方案_AI执行特化版_20261114.md) 前的**逐字节**源代码备份，用于回退候选改动。创建时间见 `baseline-manifest.json`；基线 Git 提交为 `af2a041f69c05b3eef8af8d7f2b031911b402706`。

## 内容

| 路径 | 说明 |
| --- | --- |
| `baseline-manifest.json` | 基线文件 SHA-256、Git HEAD、创建时间 |
| `git-status-before.txt` | 执行前的 `git status --porcelain`（含既有未提交 IO 工作） |
| `pkg/*.py` | 改动涉及的运行源码逐字节副本 |
| `scripts/deploy-to-board.ps1` | 执行前的部署脚本副本（含既有 `-IoOnly` 未提交工作） |
| `config/docking_debug.evidence.json` | 110 号取证读取的板端精停配置（非仓库文件） |
| `config/docking_runs.evidence.jsonl` | 110 号取证的 7 条精停运行记录 |

校验（PowerShell）：

```powershell
cd "C:\Users\ZSY\Desktop\agv开发\S100_AGV"
$m = Get-Content archive\plan112-baseline-20261114\baseline-manifest.json -Raw | ConvertFrom-Json
foreach ($p in $m.files.PSObject.Properties) {
  $path = Join-Path "archive\plan112-baseline-20261114" $p.Name
  $hash = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLowerInvariant()
  if ($hash -ne $p.Value) { Write-Host "MISMATCH $($p.Name)" }
}
Write-Host "baseline verify done"
```

## 回退候选改动

**不要**回退板端运行副本或重启服务作为本清单的一部分；板端本次未部署。

```powershell
cd "C:\Users\ZSY\Desktop\agv开发\S100_AGV"
$b = "archive\plan112-baseline-20261114"
$pkg = "board\simple_follower_ros2\simple_follower_ros2"
Copy-Item "$b\pkg\docking_pose_control.py" "$pkg\docking_pose_control.py" -Force
Copy-Item "$b\pkg\docking_debug.py"        "$pkg\docking_debug.py" -Force
Copy-Item "$b\pkg\cubic_capture.py"        "$pkg\cubic_capture.py" -Force
Copy-Item "$b\pkg\docking_runtime.py"      "$pkg\docking_runtime.py" -Force
Copy-Item "$b\pkg\station_demo.py"         "$pkg\station_demo.py" -Force
Copy-Item "$b\pkg\dock_mission.py"         "$pkg\dock_mission.py" -Force
Copy-Item "$b\pkg\data_store.py"           "$pkg\data_store.py" -Force
# 注：conveyor_control.py 在基线时也是未跟踪的既有 IO 工作，回退用副本覆盖即可。
Copy-Item "$b\pkg\conveyor_control.py"     "$pkg\conveyor_control.py" -Force
Copy-Item "$b\scripts\deploy-to-board.ps1" "scripts\deploy-to-board.ps1" -Force
# 删除本次新增、基线不存在的文件（确认后执行）：
Remove-Item "board\simple_follower_ros2\test\test_plan112_docking_search.py"
Remove-Item "board\simple_follower_ros2\test\test_plan112_reasons.py"
Remove-Item "board\simple_follower_ros2\test\test_plan112_work_permit.py"
Remove-Item "scripts\deploy_check.py"
Remove-Item "scripts\plan112-allowlist.json"
# implementation_manifest.json 与 test_data_store_v2.py 若已改：用 git 恢复
git checkout -- board\simple_follower_ros2\simple_follower_ros2\implementation_manifest.json
git checkout -- board\simple_follower_ros2\test\test_data_store_v2.py
```

## 重要说明

- `data_store.py` 的数据结构迁移（schema v5 → v6，仅新增 `missions.root_cause` 列）是**向前兼容的追加迁移**；回退代码后旧数据库仍可读取，`root_cause` 列会被旧代码忽略。旧版数据库文件无需回滚。
- 本次未部署、未提交、未重启任何服务；板端进程仍运行改动前代码。若后续部署后需要回退，按 110 号报告 §8.4 的要求使用匹配的完整发布包与限定范围部署脚本，而不是只覆盖单个文件。
- 回退后旧算法仍存在角度收敛/搜索过窄问题（见 110 号报告），NAV_DOCK 不应直接作为“已修复”恢复使用。
