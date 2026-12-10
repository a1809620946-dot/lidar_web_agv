#!/usr/bin/env python3
"""Read-only check after reboot, against parameters actually passed to the 102 drivers."""
import json
import time
import urllib.request
from pathlib import Path

import yaml

bundle = Path(__file__).resolve().parent
baseline = json.loads((bundle / "launch-parameters.json").read_text())
deadline = time.monotonic() + 60
while True:
    try:
        with urllib.request.urlopen("http://127.0.0.1:8088/api/status", timeout=4) as response:
            status = json.load(response)
        if status["base_fresh"] and status["scan_fresh"]:
            break
    except OSError:
        pass
    if time.monotonic() >= deadline:
        raise SystemExit("No fresh chassis and laser data from station-web in 60 seconds.")
    time.sleep(1)
assert (status["active_map_id"], int(status["active_map_revision"])) == ("site_20261202_0951", 2)
seen = set()
for cmd in Path("/proc").glob("[0-9]*/cmdline"):
    try:
        args = cmd.read_bytes().decode().split("\0")
    except (FileNotFoundError, ProcessLookupError, UnicodeError):
        continue
    key = Path(args[0]).name
    if key not in baseline:
        continue
    observed = {}
    for idx, arg in enumerate(args):
        if arg != "--params-file":
            continue
        for node, data in yaml.load(Path(args[idx+1]).read_text(), Loader=yaml.FullLoader).items():
            if isinstance(data, dict) and "ros__parameters" in data:
                observed.setdefault(node, {}).update(data["ros__parameters"])
    assert json.loads(json.dumps(observed)) == baseline[key], f"Driver parameter mismatch: {key}"
    seen.add(key)
required = {"wheeltec_robot_node", "lslidar_driver_node", "ekf_node", "robot_state_publisher"}
assert required <= seen, f"Missing running drivers: {sorted(required-seen)}"
print("Station receives fresh odometry and scan. Matched launch parameters:", ", ".join(sorted(seen)))
