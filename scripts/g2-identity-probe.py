#!/usr/bin/env python3
"""Read-only probe: what identity does the board's own implementation_id module
compute from the tree the running station_web actually imports?"""

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path('/home/wheeltec/wheeltec_ros2/build/simple_follower_ros2')
PKG = ROOT / 'simple_follower_ros2'
sys.path.insert(0, str(ROOT))

from simple_follower_ros2 import implementation_id as ident  # noqa: E402


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


payload = {
    'module_file': ident.__file__,
    'module_sha256': sha(ident.__file__),
    'package_dir': str(ident.package_dir()),
    'resolved_package_dir': str(Path(ident.package_dir()).resolve()),
    'disk_id': ident.compute_implementation_id(root=str(PKG)),
    'declared': ident.load_declared(root=str(PKG)),
    'dirty': ident.dirty_files(root=str(PKG)),
    'unexpected': ident.unexpected_files(root=str(PKG)),
    'missing': ident.missing_files(root=str(PKG)),
    'manifest_path': str(PKG / ident.MANIFEST_NAME),
    'manifest_sha256': sha(PKG / ident.MANIFEST_NAME),
}
print(json.dumps(payload, ensure_ascii=False, indent=2))
