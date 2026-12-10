#!/usr/bin/env python3
"""Verify a staged 102 image, including application identity and site relationships."""
import hashlib
import importlib.util
import json
import sqlite3
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
bundle = Path(__file__).resolve().parent
expected = json.loads((bundle / "files.json").read_text())
for name, digest in expected.items():
    path = root / name
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        sys.exit(f"SHA256 mismatch: {name}")

package = root / "opt/s100/releases/return-executor-59c80e34956cbe5d/simple_follower_ros2"
spec = importlib.util.spec_from_file_location("board_implementation", package / "implementation_id.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
actual = module.compute_implementation_id(package)
assert actual == "impl-59c80e34956cbe5d", actual

site = root / "home/wheeltec/s100_data"
db = sqlite3.connect((site / "state.db").as_uri() + "?mode=ro&immutable=1", uri=True)
assert db.execute("PRAGMA integrity_check").fetchone() == ("ok",)
assert not db.execute("PRAGMA foreign_key_check").fetchall()
for table in ("events", "activities", "missions"):
    assert db.execute("SELECT count(*) FROM " + table).fetchone() == (0,)
settings = {k: json.loads(v) for k, v in db.execute("SELECT key,value FROM settings")}
map_id, revision = settings["active_map_id"], settings["active_map_revision"]
graph = settings[f"graph_revision:{map_id}:{revision}"]
assert (map_id, revision, graph) == ("site_20261202_0951", 2, 19)
for table in ("nodes", "edges"):
    assert db.execute("SELECT count(*) FROM " + table + " WHERE map_id=? AND map_revision=? AND graph_revision=?",
                      (map_id, revision, graph)).fetchone()[0] > 0
for yaml_path, image_path in db.execute("SELECT yaml_path,image_path FROM maps"):
    assert all((root / p.lstrip("/")).is_file() for p in (yaml_path, image_path))
db.close()
print(f"{len(expected)} files verified, {actual}, {map_id} r{revision}, graph r{graph}")
