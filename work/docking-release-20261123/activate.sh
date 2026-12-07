#!/usr/bin/env bash
set -eo pipefail

stage=$1
mode=$2
live="$HOME/wheeltec_ros2/src/simple_follower_ros2/simple_follower_ros2"
candidate="$stage/package/simple_follower_ros2"
files=(docking_debug.py docking_runtime.py implementation_manifest.json)
service=station-web.service
health=http://127.0.0.1:8088/api/v1/health

set +e
source /opt/ros/humble/setup.bash && source "$HOME/wheeltec_ros2/install/setup.bash"
setup_result=$?
set -e
[[ $setup_result == 0 ]]
ros2 pkg executables simple_follower_ros2 | grep -Fx 'simple_follower_ros2 station_web'

if [[ $mode == stage ]]; then
    (cd "$stage"; sha256sum -c candidate.sha)
    mkdir -p "$stage/package"
    cp -a "$live" "$candidate"
    cp "$stage/docking_debug.py" "$stage/docking_runtime.py" "$candidate/"
    PYTHONPATH="$stage/package:$PYTHONPATH" python3 -c 'from simple_follower_ros2 import implementation_id as i; print(i.write_manifest()["implementation_id"])'
    python3 -m py_compile "$candidate/docking_debug.py" "$candidate/docking_runtime.py"
    PYTHONPATH="$stage/package:$PYTHONPATH" python3 "$stage/verify_profile.py"
    (cd "$candidate"; sha256sum "${files[@]}") > "$stage/staged.sha"
    exit
fi
[[ $mode == activate ]]

check_available() {
    curl -fsS --max-time 3 "$health" | python3 -c 'import json,sys; d=json.load(sys.stdin); assert d["state"] in ("IDLE","DOCKED"), d'
    [[ $(sqlite3 -readonly "$HOME/s100_data/state.db" 'select count(*) from activities where released_at is null;') == 0 ]]
}

restart_controller() {
    local old_pid child current_pid
    old_pid=$(systemctl show "$service" -p MainPID --value)
    [[ $old_pid -gt 1 ]]
    [[ $(systemctl show "$service" -p Restart --value) == always ]]
    child=$(pgrep -P "$old_pid" -x station_web)
    [[ $child =~ ^[0-9]+$ ]]
    kill -TERM "$child"
    for _ in $(seq 1 30); do
        current_pid=$(systemctl show "$service" -p MainPID --value)
        if [[ $current_pid != "$old_pid" && $current_pid -gt 1 ]] &&
                curl -fsS --max-time 2 "$health" > "$stage/health.json"; then
            printf 'station-web pid %s -> %s\n' "$old_pid" "$current_pid"
            return 0
        fi
        sleep 1
    done
    return 1
}

(cd "$live"; sha256sum -c "$stage/live.sha")
(cd "$candidate"; sha256sum -c "$stage/staged.sha")
check_available
deps=$(systemctl show s100-base s100-lidar s100-camera -p MainPID)
mkdir -p "$HOME/s100-backups"
backup=$(mktemp -d "$HOME/s100-backups/docking-smooth.XXXXXX")
for file in "${files[@]}"; do cp -p "$live/$file" "$backup/"; done
printf 'backup=%s\n' "$backup"

replace_files() {
    local from=$1 file
    for file in "${files[@]}"; do
        cp -p "$from/$file" "$live/$file.docking-release-tmp"
        mv -f "$live/$file.docking-release-tmp" "$live/$file"
    done
}

rollback() {
    local result=$?
    trap - EXIT
    if [[ $result != 0 ]]; then
        printf 'Activation check failed, restoring %s\n' "$backup" >&2
        replace_files "$backup"
        restart_controller
    fi
    exit "$result"
}
check_available
trap rollback EXIT
replace_files "$candidate"
restart_controller
check_available
(cd "$live"; sha256sum -c "$stage/staged.sha")
python3 "$stage/verify_profile.py" | tee "$stage/live-verification.json"
[[ $deps == "$(systemctl show s100-base s100-lidar s100-camera -p MainPID)" ]]
curl -fsS --max-time 4 http://127.0.0.1:8088/ -o "$stage/index.html"
curl -fsS --max-time 4 http://127.0.0.1:8088/static/docking.js -o "$stage/docking.js"
cmp "$live/web/docking.js" "$stage/docking.js"
trap - EXIT
