#!/usr/bin/env bash
set -eo pipefail

die() { printf 'S100: %s\n' "$*" >&2; exit 1; }
bundle=$(cd -- "$(dirname -- "$0")" && pwd)
vendor=/home/wheeltec/wheeltec_ros2
site=/home/wheeltec/s100_data
mode=${1:-install}
[[ $# -le 1 ]] || die 'Usage: bash install-s100.sh [check|install|web|verify]'
case "$mode" in check|install|web|verify) ;; *) die 'Usage: bash install-s100.sh [check|install|web|verify]' ;; esac
[[ $(id -u) == 0 ]] || die 'Run with sudo.'
[[ $(uname -m) == aarch64 ]] || die 'This package targets RDK X5 arm64.'
. /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || die 'Ubuntu 22.04 is required.'
getent passwd wheeltec | awk -F: '$6=="/home/wheeltec"{found=1} END{exit !found}' ||
    die 'Use the WHEELTEC S100 image with account wheeltec and its original home directory.'
[[ -r /opt/ros/humble/setup.bash && -r $vendor/install/setup.bash ]] ||
    die 'ROS Humble and the WHEELTEC S100 vendor workspace must be installed first.'
[[ $(ps -p 1 -o comm=) == systemd ]] || die 'systemd must be running.'
cd "$bundle"
sha256sum -c SHA256SUMS
read -r release < implementation-id
[[ $release =~ ^impl-[0-9a-f]{16}$ ]] || die 'Invalid implementation ID.'
board_env() {
    runuser -u wheeltec -- bash --noprofile --norc -c '
        cd /home/wheeltec/wheeltec_ros2
        source /opt/ros/humble/setup.bash &&
        source install/setup.bash &&
        exec "$@"
    ' bash "$@"
}
base_share=$(board_env ros2 pkg prefix --share turn_on_wheeltec_robot) ||
    die 'Missing vendor package turn_on_wheeltec_robot.'
for launch in turn_on_wheeltec_robot wheeltec_lidar wheeltec_camera; do
    [[ -r $base_share/launch/$launch.launch.py ]] || die "Missing vendor launch $launch."
done

lidar_args=$(board_env ros2 launch turn_on_wheeltec_robot wheeltec_lidar.launch.py --show-args) ||
    die 'Unable to inspect vendor lidar launch arguments.'
grep -Fq "'lidar_type'" <<< "$lidar_args" || die 'Vendor lidar launch must accept lidar_type.'
camera_args=$(board_env ros2 launch turn_on_wheeltec_robot wheeltec_camera.launch.py --show-args) ||
    die 'Unable to inspect vendor camera launch arguments.'
grep -Fq "'camera_mode'" <<< "$camera_args" || die 'Vendor camera launch must accept camera_mode.'
astra_share=$(board_env ros2 pkg prefix --share astra_camera) || die 'Missing vendor Astra camera driver.'
test -r "$astra_share/launch/astra.launch.xml" || die 'Missing Astra S launch file.'
ekf=$(realpath -e "$base_share/config/ekf.yaml") || die 'Vendor EKF configuration is missing.'
base_launch=$(realpath -e "$base_share/launch/turn_on_wheeltec_robot.launch.py") ||
    die 'Vendor base launch is missing.'
patcher_entry=src/simple_follower_ros2/simple_follower_ros2/imu_ekf_config.py
check_imu_config() {
    local report
    report=$(tar -xOzf board-program.tar.gz "$patcher_entry" |
        python3 - --check --ekf "$ekf" --launch "$base_launch") || return
    printf '%s\n' "$report"
    if [[ ${1:-} == required ]] && ! grep -Fxq '  already patched: True' <<< "$report"; then
        die 'Vendor IMU configuration requires the S100 patch.'
    fi
}

if [[ $mode == check ]]; then
    check_imu_config
    board_env bash -ec 'command -v colcon; ros2 pkg prefix nav2_bringup; python3 -c "import aiohttp, yaml"' ||
        printf 'Install mode will attempt to resolve standard ROS dependencies if missing.\n'
    board_env python3 -c 'import Hobot.GPIO' ||
        printf 'Hobot.GPIO unavailable to wheeltec. Verify vendor GPIO software before I/O commissioning.\n'
    ls -l /dev/wheeltec_controller /dev/wheeltec_lidar /dev/RgbCam 2>/dev/null || true
    if command -v lsusb >/dev/null && ! lsusb -d 2bc5:0402; then
        printf 'Astra S USB device (2bc5:0402) not detected. Check it during commissioning.\n'
    fi
    timedatectl status
    bash verify-s100.sh clock
    exit 0
fi
if [[ $mode == verify ]]; then
    check_imu_config required
    exec bash verify-s100.sh runtime
fi

exec 9>/run/lock/s100-install.lock
flock -n 9 || die 'An S100 operation is already running.'
if [[ $mode == web ]]; then
    [[ -r /etc/systemd/system/station-web.service.d/90-s100-commissioning.conf ]] ||
        die 'Complete install first.'
    systemctl start station-web.service
    for ((attempt=0; attempt<30; attempt++)); do
        if health=$(curl -fsS --max-time 2 http://127.0.0.1:8088/api/health 2>/dev/null); then
            if curl -fsS --cacert /etc/s100/clock-tls/cert.pem --max-time 2 \
                https://127.0.0.1:8443/api/health >/dev/null &&
               printf '%s' "$health" | python3 -c '
import json, sys
s = json.load(sys.stdin)
assert s["ok"] and s["auth_enabled"] is False and s["autostart_modules"] == []
print(json.dumps(s, ensure_ascii=False))
'; then
                systemctl enable station-web.service
                hostname -I
                openssl x509 -in /etc/s100/clock-tls/cert.pem -noout -fingerprint -sha256
                exit 0
            fi
            break
        fi
        sleep 1
    done
    systemctl stop station-web.service
    journalctl -u station-web.service -n 35 --no-pager
    die 'Web commissioning health check failed.'
fi

units=(station-web s100-aruco s100-base s100-camera-stream s100-camera s100-lidar
       s100-localization s100-nav2 s100-slam)
for unit in "${units[@]}"; do
    state=$(systemctl show -p ActiveState --value "$unit.service")
    [[ $state == inactive || $state == failed ]] ||
        die "$unit.service state is $state. Stop it during the maintenance window before installing."
done
if ! command -v openssl >/dev/null || ! command -v curl >/dev/null || ! command -v colcon >/dev/null ||
   ! board_env bash -ec 'ros2 pkg prefix nav2_bringup >/dev/null; python3 -c "import aiohttp, yaml"; ros2 pkg prefix rosbag2_compression_zstd >/dev/null'; then
    apt-get update
    apt-get install -y curl openssl python3-colcon-common-extensions python3-aiohttp python3-yaml \
        ros-humble-ament-cmake ros-humble-nav2-bringup ros-humble-rosbag2 \
        ros-humble-rosbag2-storage-default-plugins ros-humble-rosbag2-compression-zstd
fi
getent group dialout >/dev/null && getent group video >/dev/null ||
    die 'Missing dialout or video group.'

stage=$(mktemp -d)
trap 'rm -rf -- "$stage"' EXIT
mkdir -p "$stage/program" "$stage/site"
tar -xzf board-program.tar.gz -C "$stage/program" --no-same-owner --no-same-permissions
tar -xzf board-site-data.tar.gz -C "$stage/site" --no-same-owner --no-same-permissions
python3 - "$stage/site/s100_data/state.db" <<'PY'
import sqlite3, sys
with sqlite3.connect("file:" + sys.argv[1] + "?mode=ro", uri=True) as conn:
    assert conn.execute("pragma integrity_check").fetchall() == [("ok",)]
PY
(
    cd "$stage/program/src/simple_follower_ros2"
    PYTHONDONTWRITEBYTECODE=1 python3 - "$release" <<'PY'
import sys
from simple_follower_ros2 import implementation_id as impl
assert impl.implementation_id() == impl.load_declared()["implementation_id"] == sys.argv[1]
PY
)

install -d -m 0755 /opt/s100/releases
overlay=$(mktemp -d "/opt/s100/releases/$release.XXXXXX")
chmod 0755 "$overlay"
mkdir "$overlay/src"
cp -a "$stage/program/src/simple_follower_ros2" "$stage/program/src/wheeltec_robot_nav2" "$overlay/src/"
chown -R wheeltec:wheeltec "$overlay"
board_env bash -ec '
    cd "$1"
    override=()
    if colcon build --help | grep -- --allow-overriding >/dev/null; then
        override=(--allow-overriding simple_follower_ros2 wheeltec_nav2)
    fi
    colcon build --executor sequential --symlink-install \
        --packages-select simple_follower_ros2 wheeltec_nav2 \
        "${override[@]}"
' bash "$overlay"
patcher="$overlay/$patcher_entry"
python3 "$patcher" --check --ekf "$ekf" --launch "$base_launch"
board_env bash -ec '
    source "$1/install/local_setup.bash"
    test "$(ros2 pkg prefix simple_follower_ros2)" = "$1/install/simple_follower_ros2"
    ros2 pkg executables simple_follower_ros2 | grep -Fx "simple_follower_ros2 station_web"
    ros2 pkg executables simple_follower_ros2 | grep -Fx "simple_follower_ros2 imu_bias_filter"
    ros2 pkg prefix wheeltec_nav2
' bash "$overlay"

config="$stage/config"
mkdir -p "$config/etc/systemd/system/station-web.service.d" "$config/etc/s100" \
    "$config/etc/sudoers.d" "$config/usr/local/sbin" "$config/etc/udev/rules.d"
printf 'source %q\n' "$overlay/install/local_setup.bash" > "$config/etc/s100/project-overlay.bash"
for unit in "${units[@]}"; do
    sed 's| && exec ros2| \&\& source /etc/s100/project-overlay.bash \&\& exec ros2|' \
        "$stage/program/etc/systemd/system/$unit.service" > "$config/etc/systemd/system/$unit.service"
done
mkdir -p "$config/etc/systemd/system/s100-lidar.service.d"
cp 60-s100-lidar-model.conf "$config/etc/systemd/system/s100-lidar.service.d/"
cp "$stage/program/etc/systemd/system/station-web.service.d/ordinary-stop.conf" "$config/etc/systemd/system/station-web.service.d/"
cp commissioning.conf "$config/etc/systemd/system/station-web.service.d/90-s100-commissioning.conf"
cp s100-module-control s100-web-time-sync "$config/etc/sudoers.d/"
cp "$stage/program/usr/local/sbin/s100-web-set-time" "$config/usr/local/sbin/"
camera_override="$config/etc/systemd/system/s100-camera.service.d"
mkdir -p "$camera_override"
if [[ -r /etc/s100/camera_480.launch.py ]]; then
    sed 's| && exec ros2| \&\& source /etc/s100/project-overlay.bash \&\& exec ros2|' \
        "$stage/program/etc/systemd/system/s100-camera.service.d/50-s100-480p.conf" \
        > "$camera_override/60-s100-camera-model.conf"
else
    cp 60-s100-camera-model.conf "$camera_override/"
fi
for device in controller lidar; do
    if ! grep -rqs --include='*.rules' "SYMLINK.*wheeltec_$device" \
        /etc/udev/rules.d /usr/lib/udev/rules.d; then
        cp "wheeltec_$device.rules" "$config/etc/udev/rules.d/80-s100-$device.rules"
    fi
done
for rule in "$config"/etc/sudoers.d/*; do
    visudo -cf "$rule"
done

install -d -m 0700 /var/backups/s100
backup=$(mktemp -d /var/backups/s100/install.XXXXXX)
mapfile -t configs < <(cd "$config" && find . -type f -printf '%P\n' | sort)
for file in "${configs[@]}"; do
    if [[ -e /$file || -L /$file ]]; then cp -a --parents "/$file" "$backup"; fi
    printf '/%s\n' "$file" >> "$backup/installed-configs.txt"
done
printf 'Configuration backup: %s\n' "$backup"

if [[ ! -e $site && ! -L $site ]]; then
    pending_site=$(mktemp -d /home/wheeltec/.s100_data.XXXXXX)
    cp -a "$stage/site/s100_data/." "$pending_site"
    chown -R wheeltec:wheeltec "$pending_site"
    mv -T "$pending_site" "$site"
else
    printf 'Existing station data retained at %s\n' "$site"
fi
if [[ ! -e /home/wheeltec/.ros/s100_conveyor_task.json ]]; then
    runuser -u wheeltec -- mkdir -p /home/wheeltec/.ros
    install -o wheeltec -g wheeltec -m 0600 board-conveyor-task.json /home/wheeltec/.ros/s100_conveyor_task.json
fi
usermod -aG dialout,video wheeltec
apply_config() (
    set -e
    for file in "${configs[@]}"; do
        permission=0644
        case "$file" in etc/sudoers.d/*) permission=0440 ;; usr/local/sbin/*) permission=0755 ;; esac
        install -D -o root -g root -m "$permission" "$config/$file" "/$file"
    done
    python3 "$patcher" --apply --ekf "$ekf" --launch "$base_launch" --backup-dir "$backup/imu-ekf"
    chown "$ekf_owner" "$ekf"
    chown "$launch_owner" "$base_launch"
    check_imu_config required
    bash install-clock-tls.sh
    visudo -c
    systemctl daemon-reload
    udevadm control --reload-rules
)
ekf_owner=$(stat -c '%u:%g' "$ekf")
launch_owner=$(stat -c '%u:%g' "$base_launch")
set +e
apply_config
config_status=$?
set -e
if (( config_status != 0 )); then
    imu_rollback=0
    if [[ -f $backup/imu-ekf/manifest.json ]]; then
        python3 "$patcher" --rollback --backup-dir "$backup/imu-ekf" || imu_rollback=1
        chown "$ekf_owner" "$ekf" || imu_rollback=1
        chown "$launch_owner" "$base_launch" || imu_rollback=1
    fi
    for file in "${configs[@]}"; do
        rm -f -- "/$file"
        if [[ -e $backup/$file || -L $backup/$file ]]; then
            cp -a -- "$backup/$file" "/$file"
        fi
    done
    systemctl daemon-reload || true
    udevadm control --reload-rules || true
    (( imu_rollback == 0 )) || die "Automatic IMU rollback requires attention. Backup: $backup"
    die "Configuration failed and was rolled back. Backup: $backup"
fi
printf 'S100 %s installed. Reconnect USB devices or reboot to pick up new udev rules.\n' "$release"
printf 'With motion power isolated, run sudo bash install-s100.sh web for the first Web check.\n'
printf 'After starting base/lidar and calibrating the stationary IMU, run sudo bash install-s100.sh verify.\n'
