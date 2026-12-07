#!/usr/bin/env bash
# Offline P1 integration check, ROS_DOMAIN_ID 77 only (never the vehicle domain).
set +u
source /opt/ros/humble/setup.bash >/dev/null 2>&1
export PYTHONPATH="/tmp/p1check:$PYTHONPATH"
export ROS_DOMAIN_ID=77

pkill -f p1_fake_imu.py 2>/dev/null
pkill -f p1_filter_run.py 2>/dev/null
pkill -f p1_policy_run.py 2>/dev/null
sleep 1

python3 /tmp/p1check/p1_fake_imu.py >/tmp/p1_fake.log 2>&1 &
FAKE=$!
sleep 2
python3 /tmp/p1check/p1_filter_run.py >/tmp/p1_filter.log 2>&1 &
FILTER=$!
python3 /tmp/p1check/p1_policy_run.py >/tmp/p1_policy.log 2>&1 &
POLICY=$!
sleep 5

echo "== nodes =="
ros2 node list 2>/dev/null | grep p1

echo "== calibration start =="
timeout 10 ros2 service call /motion/calibration/start std_srvs/srv/Trigger "{}" 2>&1 | tail -2

for i in $(seq 1 25); do
  sleep 2
  STATUS=$(timeout 6 ros2 topic echo /motion/supervisor/status --once --field data 2>/dev/null)
  if [ -z "$STATUS" ]; then STATUS="(no status)"; fi
  echo "t=$((i*2))s $STATUS"
  case "$STATUS" in
    *'"imu_state": "READY"'*) echo "READY reached"; break ;;
    *'"imu_state": "REJECTED"'*) echo "REJECTED"; break ;;
  esac
done

echo "== diagnostics =="
timeout 6 ros2 topic echo /imu_bias/diagnostics --once 2>/dev/null | grep -A2 -E 'state|bias_z|window_samples|last_reason' | head -20

echo "== filter log =="
tail -12 /tmp/p1_filter.log
echo "== policy log =="
tail -6 /tmp/p1_policy.log

kill $POLICY $FILTER $FAKE 2>/dev/null
wait 2>/dev/null
exit 0
