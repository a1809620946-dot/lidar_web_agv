# S100 AGV Repository Guidance

## Source of truth

- Treat this Git repository as the authoritative source.
- Treat files on `wheeltec@192.168.100.1` as deployed runtime copies.
- Do not edit the dated archive `S100_AGV_源码_2026-07-23`.
- Keep pre-Git `.bak` and `backups/` files under `archive/`; never deploy that directory.
- Never commit passwords, Wi-Fi credentials, private keys, logs, ROS build outputs, camera captures, or maps containing sensitive site data.

## Board access

- Maintenance key: `C:\Users\ZSY\.ssh\s100_agv_ed25519`
- ROS workspace: `/home/wheeltec/wheeltec_ros2`
- Web service: `station-web.service`
- Web endpoint: `http://192.168.100.1:8088`
- NAV remains manually started until initial-pose automation is implemented.

## Change workflow

1. Inspect `git status` and relevant source before editing.
2. Make deployable changes under `board/`, not directly on the board or under `archive/`.
3. Run local syntax checks.
4. Deploy with `scripts/deploy-to-board.ps1`; use `-Build` when package metadata or Python entry points change.
5. Test on the stationary vehicle before motion tests.
6. Commit only after the board behavior is verified.

## Safety

- Do not start NAV, publish velocity commands, or move the vehicle without an explicit test request.
- Do not restart base, lidar, camera, NAV, or station services as a side effect of deployment.
- Preserve the manual NAV initial-pose workflow.
- Back up NetworkManager, hostapd, systemd, sudoers, and time-sync files before changing them.
- Keep PC and board time synchronized because ROS logs and debugging depend on timestamps.

## Verification

```powershell
python -m py_compile board\simple_follower_ros2\simple_follower_ros2\station_demo.py
python -m py_compile board\simple_follower_ros2\simple_follower_ros2\station_test.py
python -m py_compile board\simple_follower_ros2\simple_follower_ros2\station_web.py
node --check board\simple_follower_ros2\simple_follower_ros2\web\app.js
```

On the board, build with:

```bash
source /opt/ros/humble/setup.bash
cd ~/wheeltec_ros2
colcon build --packages-select simple_follower_ros2 wheeltec_robot_nav2 --symlink-install
```
