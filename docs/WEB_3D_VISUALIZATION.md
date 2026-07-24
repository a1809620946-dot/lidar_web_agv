# S100 Web 3D Visualization Guide

Updated: 2026-07-23

## Purpose

The Web console renders the navigation map, the S100 robot model, the latest
laser scan, and the AMCL pose in the browser. It is intentionally not a general
ROS topic bridge or browser-based RViz.

The board only retains and forwards the newest bounded data. Map decoding,
STL loading, coordinate projection, camera control, and WebGL rendering run in
the client browser.

## Runtime Architecture

```text
/scan (LaserScan) -- BEST_EFFORT, depth 1 --> ScanBuffer --> /ws/visual
/amcl_pose ---------------------------------> PoseBuffer --> /ws/visual

WHEELTEC.pgm + visualization.json + S100 STL meshes --> browser WebGL scene
```

`station_web.py` creates the two subscriptions on the existing station
controller node. There is no extra ROS node, no `rosbridge`, no Foxglove
bridge, and no image conversion.

## Performance Boundaries

| Item | Limit | Reason |
|---|---:|---|
| `/scan` ROS QoS | BEST_EFFORT, depth 1 | Never queue stale scans |
| Browser scan output | 10 Hz maximum | Leaves capacity for navigation and control |
| Points per scan | 360 maximum | Stable WebSocket payload and GPU buffer |
| Board frame cache | 1 scan, 1 pose | No growing memory or client backlog |
| No browser client | Skip scan and pose processing | No visualization cost when the page is closed |
| Browser background tab | Close visual WebSocket | Avoid hidden rendering and network traffic |

The S100 STL files are static browser assets. They are downloaded once and then
cached by the browser; they are not sent through DDS or the visual WebSocket.

## Operator Startup

The `station-web.service` does not start the base driver, lidar driver, or NAV2.
This separation prevents duplicate device access.

1. Start or restart the Web service only while the vehicle is stationary:

   ```bash
   sudo systemctl restart station-web.service
   ```

2. Open `http://192.168.100.1:8088` and start `base` and `lidar` from the Web
   module controls. Wait for both to show `running` and `ready`.

3. Verify the required robot data before NAV2:

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/wheeltec_ros2/install/setup.bash
   ros2 topic info /scan
   ros2 run tf2_ros tf2_echo odom_combined base_footprint
   ```

   `/scan` must have a publisher and the TF command must emit transforms.

4. Start NAV-only, never the vendor all-in-one NAV launch while the Web service
   manages base and lidar:

   ```bash
   ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py
   ```

5. In RViz, select `map` as Fixed Frame and set the initial pose. AMCL then
   publishes the vehicle pose used by the Web scene.

## 3D Controls

- `跟随`: default third-person camera. It moves with each new valid AMCL pose.
- `地图`: fixed top-down view for the complete map.
- Left mouse drag: rotate the active view.
- Mouse wheel: zoom.
- Right mouse drag: disabled. The browser context menu is suppressed over the
  WebGL canvas, so this action cannot lock the pointer or behave like an FPS
  camera.
- `暂停`: closes the visual WebSocket until resumed.

The UI preserves the last valid `map` pose when AMCL is temporarily idle. It
shows `待更新` rather than resetting the model to the map origin. A missing or
stale pose is therefore distinguishable from an actual position at `(0, 0)`.

## Asset Manifest

The active map, laser mounting transform, and robot model are configured in:

```text
board/simple_follower_ros2/simple_follower_ros2/web/assets/visualization.json
```

The current manifest declares:

```text
map.image       PGM asset served by the Web service
map.resolution  metres per pixel; must match the ROS map YAML
map.origin      [x, y, yaw] from the ROS map YAML
laser.offset    base_footprint -> laser transform from robot_model.yaml
model.urdf      source URDF for traceability
model.asset_base directory containing the referenced STL files
model.meshes    link mesh filename, position, rotation, and material
```

The manifest is intentionally static and declarative. A map or model change
does not require changing `station_web.py`, DDS settings, NAV parameters, or
the WebGL renderer.

## Importing A New Map

1. Generate and validate the ROS map pair with the normal mapping workflow:

   ```text
   <map-name>.pgm
   <map-name>.yaml
   ```

2. Read the three required values from the YAML file:

   ```yaml
   image: <map-name>.pgm
   resolution: 0.05
   origin: [-20.0, -20.0, 0.0]
   ```

3. Keep the ROS map under `board/wheeltec_robot_nav2/map/` according to the
   navigation deployment workflow. Copy a Web display copy to:

   ```text
   board/simple_follower_ros2/simple_follower_ros2/web/assets/maps/<map-name>.pgm
   ```

4. Update only the `map` section in `visualization.json`:

   ```json
   "map": {
     "name": "new-site",
     "image": "/static/assets/maps/new-site.pgm",
     "resolution": 0.05,
     "origin": [-20.0, -20.0, 0.0]
   }
   ```

5. Deploy and rebuild:

   ```powershell
   .\scripts\deploy-to-board.ps1 -Build
   ```

6. Start NAV-only with the same ROS map YAML, replacing the path with the
   board-side map file:

   ```bash
   ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py \
     map:=/home/wheeltec/wheeltec_ros2/src/wheeltec_robot_nav2/map/new-site.yaml
   ```

7. On a stationary vehicle, restart only `station-web.service`, refresh the
   browser, then verify the map origin against RViz before sending a motion
   command.

Do not commit a site map to a public remote without approval. Maps can disclose
facility layout information.

## Importing A New Robot Model

The current S100 model is the board's real source asset:

```text
wheeltec_robot_urdf/urdf/S100_diff_robot.urdf
wheeltec_robot_urdf/meshes/S100_diff_robot_meshes/*.STL
```

To add another vehicle:

1. Copy its URDF and every mesh referenced by its visual links into a new
   directory under `web/assets/`, for example:

   ```text
   web/assets/models/new_robot/new_robot.urdf
   web/assets/models/new_robot/*.STL
   ```

2. Add the new model's mesh entries to `visualization.json`. Each mesh entry
   needs the accumulated transform relative to `base_footprint`:

   ```json
   {
     "file": "base_link.STL",
     "position": [0.0, 0.0, 0.03],
     "rotation": [0.0, 0.0, 0.0],
     "material": "base"
   }
   ```

   The position is the `base_footprint -> base_link` transform from
   `robot_model.yaml`, plus the relevant URDF joint origins. The rotation is
   the accumulated URDF `rpy` transform in radians.

3. Set `model.urdf` and `model.asset_base` to the new asset paths. Preserve the
   original URDF beside the meshes so the visual configuration remains
   auditable.

4. Update `laser.offset` from the matching
   `base_footprint -> laser` static transform in `robot_model.yaml`. This is
   independent of the physical laser mesh joint and controls where live scan
   points appear.

5. Deploy, restart only the Web service while stationary, and compare the
   browser model, `/scan`, and RViz in the same initial pose before operating.

Very high-triangle STL files affect browser first-load time, not board ROS CPU.
For a new model with unnecessarily dense CAD meshes, create a visually
equivalent low-poly STL version and retain the original URDF source separately.

## Troubleshooting

| Symptom | Check |
|---|---|
| Map appears but no point cloud | `ros2 topic info /scan` must show a lidar publisher |
| Model remains at last position with `待更新` | `ros2 topic echo /amcl_pose`; verify NAV2 and AMCL are active |
| Model stays at origin | Set RViz initial pose and verify `ros2 run tf2_ros tf2_echo map odom_combined` |
| NAV2 times out on `odom_combined` | Base service is not running or EKF/TF is unavailable; start base before NAV-only |
| Scan is offset from model | Compare `laser.offset` with `robot_model.yaml` static transform |
| Browser is slow only on first load | Inspect the STL size and reduce mesh triangle count; do not increase WebSocket point limits |

## Source Files

```text
station_web.py             bounded ROS subscriptions and /ws/visual
web/visualization.js       WebGL scene, controls, map and STL loading
web/assets/visualization.json  map/model/laser plug-in manifest
web/assets/s100/           current S100 URDF and original mesh assets
```
