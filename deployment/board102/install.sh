#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
mode=${1:-check}
case "$mode" in check|install|verify) ;; *) echo "Usage: sudo bash install.sh [check|install|verify]" >&2; exit 2;; esac
fail() { echo "$*" >&2; exit 1; }
[[ $(id -u) == 0 ]] || fail "Run with sudo."
[[ $(uname -m) == aarch64 ]] || fail "Expected arm64 RDK X5."
. /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || fail "Expected Ubuntu 22.04."
vendor=/home/wheeltec/wheeltec_ros2
[[ -r /opt/ros/humble/setup.bash && -r $vendor/install/setup.bash ]] || fail "WHEELTEC vendor workspace and ROS Humble required."
[[ $(getent passwd wheeltec | cut -d: -f6) == /home/wheeltec ]] || fail "Expected wheeltec account."
for group in dialout video gpio; do id -nG wheeltec | tr ' ' '\n' | grep -Fxq "$group" || fail "wheeltec requires $group"; done
command -v visudo >/dev/null
sha256sum -c SHA256SUMS
ros_env() {
    runuser -u wheeltec -- bash -c 'source /opt/ros/humble/setup.bash && source /home/wheeltec/wheeltec_ros2/install/setup.bash && exec "$@"' bash "$@"
}
ros_env python3 -c 'import attr, rclpy, tf2_ros, yaml, Hobot.GPIO'
for pkg in robot_localization robot_state_publisher xacro nav2_bringup slam_toolbox; do ros_env ros2 pkg prefix "$pkg"; done
if [[ "$mode" == verify ]]; then
    systemctl is-active --quiet station-web
    # The observer remains enabled, but its unit is inactive when monitoring is off.
    systemctl is-enabled --quiet s100-return-observer
    for device in /dev/wheeltec_controller /dev/wheeltec_lidar; do test -c "$device" || fail "Missing $device"; done
    python3 -B verify-live.py
    exit
fi
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
tar -xzf rootfs.tar.gz --no-same-owner -C "$work"
python3 -B verify-image.py "$work"
chmod 0711 "$work"
ros_env bash -ec '
    export PYTHONPATH="$1/home/wheeltec/.local/lib/python3.10/site-packages:$1/usr/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
    python3 -B -c "import aiohttp, cv2, numpy, PIL; assert (aiohttp.__version__, cv2.__version__, numpy.__version__, PIL.__version__) == (\"3.13.2\", \"4.10.0\", \"1.26.4\", \"11.1.0\"); assert hasattr(cv2, \"aruco\")"
' bash "$work"
for policy in "$work"/etc/sudoers.d/*; do visudo -cf "$policy"; done
[[ "$mode" == install ]] || exit 0
release=$(python3 -c 'import json; print(json.load(open("baseline.json"))["implementation_id"])')
[[ $release =~ ^impl-[0-9a-f]{16}$ ]] || fail "Invalid implementation identity."
marker=/var/lib/s100-board102/installing-${release#impl-}
if [[ ! -f $marker ]]; then
    [[ ! -e /home/wheeltec/s100_data/state.db && ! -e /etc/s100/project-overlay.bash ]] || fail "Target already contains an S100 site or release. Use a clean vendor image."
fi
if systemctl is-active --quiet station-web || systemctl is-active --quiet s100-return-observer; then fail "Target project is running."; fi
[[ ! -e "$vendor/src/wheeltec_robot_nav2/routes/stations.yaml" ]] || fail "Factory site differs from 102. Move the legacy stations.yaml aside before installing."
install -d /var/lib/s100-board102
touch "$marker"
# Replace individual files (including vendor symlinks) without deleting other vendor components.
while IFS= read -r -d '' file; do
    dest=${file#"$work"}
    mkdir -p -- "$(dirname -- "$dest")"
    cp -p --remove-destination -- "$file" "$dest"
done < <(find "$work" -type f -print0)
chown wheeltec:wheeltec /home/wheeltec /home/wheeltec/.ros /home/wheeltec/.ros/s100_conveyor_task.json
chown -R wheeltec:wheeltec /home/wheeltec/s100_data
# Allow normal vendor builds and edits under the vendor workspace.
python3 - <<'PY'
import json, os, pwd
from pathlib import Path
u=pwd.getpwnam("wheeltec")
for name in json.loads(Path("files.json").read_text()):
    if name.startswith(("home/wheeltec/wheeltec_ros2/", "home/wheeltec/.local/")):
        p=Path("/")/name
        os.chown(p,u.pw_uid,u.pw_gid)
        for d in p.parents:
            if d == Path("/home/wheeltec"): break
            os.chown(d,u.pw_uid,u.pw_gid)
PY
bash install-clock-tls.sh
systemctl daemon-reload
udevadm control --reload-rules
python3 -B verify-image.py /
systemctl disable s100-base s100-lidar s100-camera s100-camera-stream s100-aruco s100-nav2 s100-localization s100-slam
systemctl enable s100-return-observer station-web
mv "$marker" "/var/lib/s100-board102/installed-${release#impl-}"
echo "Installed. Reboot the stationary new board, then run sudo bash install.sh verify."
