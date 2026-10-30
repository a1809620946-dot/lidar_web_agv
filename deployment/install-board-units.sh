#!/usr/bin/env bash
# Install the S100 systemd units and the module-control sudoers drop-in.
#
# Run on the board, as root, from a directory that holds the unit files:
#
#   sudo bash install-board-units.sh [/home/wheeltec/s100-units] [--no-restart]
#
# The script backs up the current units and sudoers first, validates every file
# (systemd-analyze verify, visudo -cf) before touching /etc, installs them,
# reloads systemd, and starts nothing except station-web.  base/lidar/camera
# units are intentionally left alone: they already exist on the board and this
# deployment does not change them.
set -euo pipefail

BOARD_USER=wheeltec
BOARD_HOME=/home/wheeltec
UNIT_SOURCE=
RESTART_WEB=1
for argument in "$@"; do
    case "$argument" in
        --no-restart) RESTART_WEB=0 ;;
        -*) echo "unknown option: $argument" >&2; exit 2 ;;
        *) UNIT_SOURCE=$argument ;;
    esac
done
UNIT_SOURCE=${UNIT_SOURCE:-$BOARD_HOME/s100-units}

if [ "$(id -u)" -ne 0 ]; then
    echo "run this script with sudo" >&2
    exit 1
fi
if [ ! -d "$UNIT_SOURCE" ]; then
    echo "unit directory not found: $UNIT_SOURCE" >&2
    exit 1
fi

UNITS=(
    station-web.service
    s100-slam.service
    s100-localization.service
    s100-nav2.service
    s100-aruco.service
    s100-camera-stream.service
)
SUDOERS_FILE=s100-module-control
STAMP=$(date +%Y%m%d-%H%M%S)
BACKUP_DIR=$BOARD_HOME/s100-backups/systemd-$STAMP

echo "=== 1/6 verify sources ==="
for unit in "${UNITS[@]}"; do
    test -f "$UNIT_SOURCE/$unit" || { echo "missing $unit" >&2; exit 1; }
done
test -f "$UNIT_SOURCE/$SUDOERS_FILE" || { echo "missing $SUDOERS_FILE" >&2; exit 1; }
for unit in "${UNITS[@]}"; do
    systemd-analyze verify "$UNIT_SOURCE/$unit"
done
visudo -cf "$UNIT_SOURCE/$SUDOERS_FILE"

echo "=== 2/6 back up ==="
install -d -o root -g root -m 0700 "$BACKUP_DIR"
for unit in "${UNITS[@]}"; do
    if [ -f "/etc/systemd/system/$unit" ]; then
        cp -a "/etc/systemd/system/$unit" "$BACKUP_DIR/"
    fi
done
if [ -f "/etc/sudoers.d/$SUDOERS_FILE" ]; then
    cp -a "/etc/sudoers.d/$SUDOERS_FILE" "$BACKUP_DIR/"
fi
if [ -d "$BOARD_HOME/s100_data" ]; then
    tar -czf "$BACKUP_DIR/s100_data.tar.gz" -C "$BOARD_HOME" s100_data
fi
echo "backup: $BACKUP_DIR"

echo "=== 3/6 install units ==="
for unit in "${UNITS[@]}"; do
    install -o root -g root -m 0644 "$UNIT_SOURCE/$unit" "/etc/systemd/system/$unit"
done
install -o root -g root -m 0440 "$UNIT_SOURCE/$SUDOERS_FILE" \
    "/etc/sudoers.d/$SUDOERS_FILE"
visudo -cf "/etc/sudoers.d/$SUDOERS_FILE"

echo "=== 4/6 reload ==="
systemctl daemon-reload
systemctl enable station-web.service >/dev/null
for unit in s100-slam.service s100-localization.service s100-nav2.service \
            s100-aruco.service s100-camera-stream.service; do
    if systemctl is-enabled --quiet "$unit" 2>/dev/null; then
        systemctl disable "$unit" >/dev/null
        echo "disabled $unit (profiles start on demand)"
    fi
done

echo "=== 5/6 data dir ==="
install -d -o "$BOARD_USER" -g "$BOARD_USER" -m 0755 "$BOARD_HOME/s100_data"

if [ "$RESTART_WEB" -eq 1 ]; then
    echo "=== 6/6 restart station-web ==="
    systemctl restart station-web.service
    sleep 6
    systemctl is-active station-web.service
else
    echo "=== 6/6 station-web restart skipped (--no-restart) ==="
fi

echo "=== result ==="
for unit in station-web.service "${UNITS[@]:1}"; do
    printf '%-28s active=%-10s enabled=%s\n' "$unit" \
        "$(systemctl is-active "$unit" 2>/dev/null || true)" \
        "$(systemctl is-enabled "$unit" 2>/dev/null || true)"
done
echo "web: http://192.168.100.1:8088"
