#!/usr/bin/env bash
# P2/P3 offline wiring check: fake IMU + filter + station_demo, domain 77 only.
set +u
source /opt/ros/humble/setup.bash >/dev/null 2>&1
export PYTHONPATH="/tmp/p3check:$PYTHONPATH"
export ROS_DOMAIN_ID=77

pkill -f p1_fake_imu.py 2>/dev/null
pkill -f p1_filter_run.py 2>/dev/null
pkill -f "from simple_follower_ros2 import station_demo" 2>/dev/null
sleep 1

python3 /tmp/p3check/p1_fake_imu.py >/tmp/p3_fake.log 2>&1 &
python3 /tmp/p3check/p1_filter_run.py >/tmp/p3_filter.log 2>&1 &
sleep 2
python3 -c "from simple_follower_ros2 import station_demo as m; m.main()" >/tmp/p3_station.log 2>&1 &
sleep 6

echo "== nodes =="
ros2 node list 2>/dev/null | grep -E "station|imu"
echo "== policy =="
timeout 8 ros2 topic echo /motion/imu_policy --once 2>/dev/null | head -3
echo "== ack =="
timeout 8 ros2 topic echo /imu_bias/policy_ack --once 2>/dev/null | head -3
echo "== calibration through controller =="
timeout 10 ros2 service call /station_controller/imu/calibrate std_srvs/srv/Trigger "{}" 2>&1 | tail -2
for i in $(seq 1 12); do
  sleep 3
  STATE=$(timeout 6 ros2 topic echo /imu_bias/diagnostics --once 2>/dev/null | grep -A1 "key: state" | tail -1)
  echo "t=$((i*3))s state=$STATE"
  case "$STATE" in *READY*) break ;; *REJECTED*) break ;; esac
done
echo "== ack after =="
timeout 8 ros2 topic echo /imu_bias/policy_ack --once 2>/dev/null | head -3
echo "== station log =="
tail -6 /tmp/p3_station.log
echo "== filter log =="
tail -4 /tmp/p3_filter.log

pkill -f p1_fake_imu.py 2>/dev/null
pkill -f p1_filter_run.py 2>/dev/null
pkill -f "from simple_follower_ros2 import station_demo" 2>/dev/null
sleep 1
echo "cleaned"
