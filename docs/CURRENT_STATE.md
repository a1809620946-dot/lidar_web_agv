# Current State

## 2026-12-01 精停待观察

n18 实测确认运行 V2 直线停靠，反复停车时控制器的标签帧龄频繁超过 300 ms，同期独立订阅仍可收到新帧。板卡重启后现场反馈恢复，具体延迟环节待复现时追查。采样包为 `n18-docking-capture-20261201.tar.gz`，运动任务编号为 `8b8b0d0d3457`。

Updated: 2026-11-16

Current baseline: `impl-6a740c2443d00571`, forward policy `legacy_lateral_servo_20261112` with the current visual retreat implementation. The user accepted the physical docking and reverse return behavior. A reverse return may still end in `RETREAT_POSITION_MISMATCH` because of its independent yaw acceptance check; this is retained as a known issue.

See [the current baseline report](2026-11-16/120_精停与视觉倒车实测基线总结_20261116.md) and [the frozen core archive](../baselines/2026-11-16/README.md). Core source files match the board 182/182. Forward docking uses 10-degree yaw tolerance, 0.5-second settling and a 120-second deadline, saved as config revision 21 and bound to dock-n2 revision 6. Future maintenance should preserve this behavior and use focused patches.

## Deployed (static, GPIO disabled): conveyor debugging candidate

Updated: 2026-11-17 16:40. The board now runs candidate `impl-1c6dc785b6deb3ba`
(`station-web.service`, MainPID 25815) deployed with the G2 controlled switch. It replaced a
previously deployed, undocumented conveyor candidate `impl-e6cbae44ce070d87`. Deployment and
board-side static acceptance report:
`..\lidar_web\docs\2026-11-17\124_传送带候选静态部署与板端静态验收_20261117.md`
(evidence in `124_evidence/`); offline acceptance is in
`..\lidar_web\docs\2026-11-17\123_传送带调试离线整改报告_20261117.md`.

Because this round was explicitly static, the new code has a GPIO disable gate and the board had
`/home/wheeltec/s100_data/conveyor_io_disabled`, so the deployed process initially bound no
conveyor GPIO (no `Hobot.GPIO`, no IO lock, `conveyor.available=false`, manual pulses refused
with 503). No motion command was sent and no belt was driven. Deployment and static acceptance
are recorded in report 124; the belt-related behaviour is still **unverified on hardware**.

**Update 2026-11-17 16:50:** with the user's explicit go-ahead to start bench debugging, the flag
was removed and station-web was restarted under control (`MainPID 25815 → 28023`). The process now
owns DO4/DO5 exclusively (`conveyor.available=true`, all 8 outputs commanded to the stop level,
`interlock=null`, IO lock held by the station_web child). **The belt has still not been pulsed or
driven** — the first jog/direction/interlock checks remain with the operator. Re-disabling is
`touch /home/wheeltec/s100_data/conveyor_io_disabled` plus the same controlled restart (report 124
§7.1). Rollback point unchanged: `/home/wheeltec/s100-backups/g2-20261117_1645/`.

Rollback point: `/home/wheeltec/s100-backups/g2-20261117_1645/` (source + state.db backups) plus
the deploy script's own `~/s100-backups/source-20261117-163854-*.tar.gz`; rollback command in
report 124 §6. The one pre-existing offline failure
(`test_handover_yaw_is_aligned_without_forward_motion`, residual yaw 3.2° > 3.0°) is unchanged
and unrelated to the conveyor work.

## Historical State (2026-07-23)

The sections below are retained as the July record and are superseded by the current report where they differ.

## Working

- Board AP uses the independent `192.168.100.0/24` network.
- Board address is `192.168.100.1`; the Web UI listens on port `8088`.
- Coarse NAV goals and A/B/C station commands can be issued from PC or phone on the AP.
- A station can complete without an ArUco marker using the timeout behavior.
- B/C stations use coarse navigation followed by ArUco fine docking.
- Base, lidar and camera can be controlled independently through systemd-backed Web controls.
- PC-to-board time synchronization is installed as a five-minute scheduled task.

## Manual steps

- NAV is started manually.
- RViz initial pose is set manually because the test site is not fixed.
- Motion and fine-docking tests require an operator beside the vehicle.

## Next priorities

1. Implement `/scan` radar visualization using a bounded WebSocket and browser Canvas.
2. Add camera preview using compressed-frame forwarding or hardware-assisted video transport.
3. Add a fixed-site initial-pose workflow before integrating NAV startup into the Web UI.

The sensor-visualization handoff and acceptance criteria are in `docs/HANDOFF_2026-07-23_SENSOR_VISUALIZATION.md`.

## Known constraints

- Avoid Foxglove-style broad topic translation on the RDK X5; board CPU and memory are limited.
- Do not start the vendor all-in-one NAV launch file while base and lidar services are already active.
- Historical handoff documents outside this repository contain obsolete addresses and credentials; they are not authoritative.
