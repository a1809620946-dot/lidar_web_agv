"""Create a portable source archive, without walking local runtime caches."""

import argparse
from pathlib import Path
import tarfile


def source_only(info):
    parts = Path(info.name).parts
    if any(part in ('__pycache__', '.pytest_cache', '.git') for part in parts):
        return None
    if info.name.endswith(('.pyc', '.pyo')):
        return None
    return info


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source_root', type=Path)
    parser.add_argument('archive', type=Path)
    parser.add_argument('packages', nargs='+', choices=['simple_follower_ros2', 'wheeltec_robot_nav2'])
    args = parser.parse_args()
    with tarfile.open(args.archive, 'w:gz') as archive:
        for package in args.packages:
            archive.add(args.source_root / package, arcname=package, filter=source_only)


if __name__ == '__main__':
    main()
