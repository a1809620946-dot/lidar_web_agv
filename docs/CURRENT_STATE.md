# Current State

Updated: 2026-11-16

Current baseline: `impl-6a740c2443d00571`, forward policy `legacy_lateral_servo_20261112` with the current visual retreat implementation. The user accepted the physical docking and reverse return behavior. A reverse return may still end in `RETREAT_POSITION_MISMATCH` because of its independent yaw acceptance check; this is retained as a known issue.

See [the current baseline report](2026-11-16/120_精停与视觉倒车实测基线总结_20261116.md) and [the frozen core archive](../baselines/2026-11-16/README.md). Core source files match the board 182/182. Forward docking uses 10-degree yaw tolerance, 0.5-second settling and a 120-second deadline, saved as config revision 21 and bound to dock-n2 revision 6. Future maintenance should preserve this behavior and use focused patches.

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
