#!/usr/bin/env python3
"""Deprecated: kept only as a guard for old command lines.

Before plan 54 this script was the packer used by ``deploy-to-board.ps1`` while
``deployment-preflight.py`` verified a different staged tree -- so the verified
package and the uploaded package could differ.  The deployment script now calls
``deployment-preflight.py build``, which stages the complete release tree,
builds the tar and verifies that same tar before upload.

This wrapper refuses to create an unverified archive.  Use::

    python scripts/deployment-preflight.py build --output release.tar.gz
"""

import argparse
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source_root', type=Path)
    parser.add_argument('archive', type=Path)
    parser.add_argument('packages', nargs='+')
    args = parser.parse_args()
    expected = (Path(__file__).resolve().parents[1] / 'board').resolve()
    if args.source_root.resolve() != expected:
        print(f'refused: source_root must be {expected}', file=sys.stderr)
        return 3
    preflight = Path(__file__).with_name('deployment-preflight.py')
    command = [sys.executable, str(preflight), 'build',
               '--output', str(args.archive)]
    for package in args.packages:
        command += ['--package', package]
    return subprocess.call(command)


if __name__ == '__main__':
    sys.exit(main())
