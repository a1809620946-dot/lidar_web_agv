#!/usr/bin/env python3
"""Verify a staged 102 image, including application identity and site relationships."""
import hashlib
import importlib.util
import json
import sqlite3
import sys
from pathlib import Path, PurePosixPath

root = Path(sys.argv[1]).resolve()
bundle = Path(__file__).resolve().parent
baseline = json.loads((bundle / "baseline.json").read_text(encoding="utf-8"))
expected = json.loads((bundle / "files.json").read_text(encoding="utf-8"))
for name, digest in expected.items():
    path = root / name
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        sys.exit(f"SHA256 mismatch: {name}")

runtime = baseline["runtime_package"].lstrip("/")
assert runtime + "/implementation_id.py" in expected, "Missing station runtime"
package = root / runtime
spec = importlib.util.spec_from_file_location("board_implementation", package / "implementation_id.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
identity = module.snapshot(package)
actual = identity["implementation_id"]
assert actual == baseline["implementation_id"], actual
assert identity["declared_match"] and identity["dirty_files"] == [], "Runtime manifest mismatch"

units = root / "etc/systemd/system"
station = sorted((units / "station-web.service.d").glob("*.conf"))
starts = [line for conf in station for line in conf.read_text().splitlines()
          if line.startswith("ExecStart=") and line != "ExecStart="]
assert starts and str(PurePosixPath(baseline["runtime_package"]).parent) in starts[-1], "Wrong station overlay"
assert any("S100_RETURN_TIMING_DIR=" in conf.read_text() for conf in station), "Missing monitor config"
observer = units / "s100-return-observer.service.d/99-monitor-switch.conf"
assert "ConditionPathExists=!/home/wheeltec/s100_data/return-monitor.disabled" in observer.read_text()
assert (root / "etc/sudoers.d/s100-return-monitor").is_file()

vendor = root / "home/wheeltec/wheeltec_ros2"
for name in ("aruco", "aruco_msgs", "aruco_ros"):
    assert (vendor / "install" / name).is_dir(), f"Missing ROS package: {name}"
assert (vendor / "build/aruco_ros/single").is_file(), "Missing detector"

site = root / "home/wheeltec/s100_data"
assert (site / "return-monitor.disabled").exists() == (not baseline["return_monitor_enabled"])
db = sqlite3.connect((site / "state.db").as_uri() + "?mode=ro&immutable=1", uri=True)
assert db.execute("PRAGMA integrity_check").fetchone() == ("ok",)
assert not db.execute("PRAGMA foreign_key_check").fetchall()
for table in ("events", "activities", "missions"):
    assert db.execute("SELECT count(*) FROM " + table).fetchone() == (0,)
settings = {k: json.loads(v) for k, v in db.execute("SELECT key,value FROM settings")}
map_id, revision = settings["active_map_id"], settings["active_map_revision"]
graph = settings[f"graph_revision:{map_id}:{revision}"]
assert (map_id, revision, graph) == (
    baseline["map_id"], baseline["map_revision"], baseline["graph_revision"])
for table in ("nodes", "edges"):
    assert db.execute("SELECT count(*) FROM " + table + " WHERE map_id=? AND map_revision=? AND graph_revision=?",
                      (map_id, revision, graph)).fetchone()[0] > 0
for yaml_path, image_path in db.execute("SELECT yaml_path,image_path FROM maps"):
    assert all((root / p.lstrip("/")).is_file() for p in (yaml_path, image_path))
db.close()
print(f"{len(expected)} files verified, {actual}, {map_id} r{revision}, graph r{graph}")
