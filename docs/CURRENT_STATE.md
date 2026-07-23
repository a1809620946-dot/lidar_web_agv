# Current State

Updated: 2026-07-23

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

1. Stabilize process status and logs in the Web UI.
2. Add radar visualization rendered in the browser with bounded board-side conversion.
3. Add camera preview with hardware-assisted or low-overhead transport.
4. Add a fixed-site initial-pose workflow before integrating NAV startup into the Web UI.

## Known constraints

- Avoid Foxglove-style broad topic translation on the RDK X5; board CPU and memory are limited.
- Do not start the vendor all-in-one NAV launch file while base and lidar services are already active.
- Historical handoff documents outside this repository contain obsolete addresses and credentials; they are not authoritative.
