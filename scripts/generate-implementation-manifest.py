#!/usr/bin/env python3
"""Plan 50: write the release implementation manifest.

The manifest names the *runtime* sources a package was built from.  It is
generated from the files themselves (never from Git HEAD) and deliberately
excluded from its own digest, so a dirty tree is represented honestly instead of
being silently replaced by the last commit.

Usage::

    python scripts/generate-implementation-manifest.py
    python scripts/generate-implementation-manifest.py --check

``--check`` exits 2 when the live sources no longer match the manifest, which is
the condition the deployment preflight and the mission runner both refuse on.
"""

import argparse
import json
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO / 'board' / 'simple_follower_ros2' / 'simple_follower_ros2'
sys.path.insert(0, str(PACKAGE.parent))

from simple_follower_ros2 import implementation_id  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--path', default=None)
    args = parser.parse_args(argv)
    if args.check:
        declared = implementation_id.load_declared()
        live = implementation_id.implementation_id()
        if declared is None:
            print(json.dumps({'ok': False, 'reason': 'manifest_missing',
                              'implementation_id': live}, ensure_ascii=False))
            return 2
        match = declared.get('implementation_id') == live
        dirty = implementation_id.dirty_files()
        print(json.dumps({
            'ok': match,
            'implementation_id': live,
            'declared_implementation_id': declared.get('implementation_id'),
            'dirty_files': dirty,
        }, ensure_ascii=False))
        return 0 if match else 2
    payload = implementation_id.write_manifest(path=args.path)
    print(json.dumps({
        'ok': True,
        'implementation_id': payload['implementation_id'],
        'source_digest': payload['source_digest'],
        'file_count': len(payload['files']),
        'path': str(Path(args.path) if args.path
                    else PACKAGE / implementation_id.MANIFEST_NAME),
    }, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
