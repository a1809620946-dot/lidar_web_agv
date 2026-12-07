#!/bin/bash
# 工作站全栈启动（后台+日志版）
# 用法: bash start_all.sh
# 停止: echo q | bash stop.sh   或   直接 Ctrl-C

if [ -z "$COLCON_PREFIX_PATH" ]; then
    echo "[ERROR] 请先 source install/setup.bash"
    exit 1
fi

LOGDIR=/home/wheeltec/station_logs
rm -rf $LOGDIR
mkdir -p $LOGDIR
CD=$(dirname "$(readlink -f "$0")")

echo "日志目录: $LOGDIR"
echo ""

echo "[1] 启动 nav2 ..."
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py > $LOGDIR/nav2.log 2>&1 &
echo $! > $LOGDIR/nav2.pid

echo "[2] 启动相机 ..."
ros2 launch turn_on_wheeltec_robot wheeltec_camera.launch.py > $LOGDIR/camera.log 2>&1 &
echo $! > $LOGDIR/camera.pid

echo "    等待 nav2 就绪 (最多90秒)..."
for i in $(seq 1 45); do
    if ros2 node list 2>/dev/null | grep -q controller_server; then
        echo "    nav2 就绪!"
        break
    fi
    sleep 2
done
if ! ros2 node list 2>/dev/null | grep -q controller_server; then
    echo "    [ERROR] nav2 超时未就绪，检查 station_logs/nav2.log"
    exit 1
fi

echo "[3] 启动 ArUco ..."
ros2 launch aruco_ros single.launch.py marker_size:=0.1 marker_id:=582 > $LOGDIR/aruco.log 2>&1 &
echo $! > $LOGDIR/aruco.pid

echo "[4] 启动 bridge + web ..."
ros2 run foxglove_bridge foxglove_bridge > $LOGDIR/bridge.log 2>&1 &
echo $! > $LOGDIR/bridge.pid
ros2 run web_video_server web_video_server > $LOGDIR/web.log 2>&1 &
echo $! > $LOGDIR/web.pid

sleep 3
echo ""
echo "========================================="
echo "  发送初始位姿 (原点)..."
echo "========================================="
sleep 2
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}}"
echo "  初始位姿已发送 (0,0,0) — 机器人必须在原点朝向0"

echo ""
echo "========================================="
echo "  全部就绪。在此终端输入 a/b/c 导航"
echo "  Ctrl-C 退出(自动安全停车)"
echo "========================================="

# 前台跑控制器
cd $CD
python3 station_demo.py

# 退出后清理
echo ""
echo "安全关闭所有节点..."
cat $LOGDIR/*.pid 2>/dev/null | xargs -r kill -2 2>/dev/null
sleep 2
cat $LOGDIR/*.pid 2>/dev/null | xargs -r kill -9 2>/dev/null
rm -rf $LOGDIR
echo "已全部关闭"
