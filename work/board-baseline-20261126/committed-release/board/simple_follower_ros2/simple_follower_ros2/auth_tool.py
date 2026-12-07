#!/usr/bin/env python3
"""Create or update the board-local S100 auth config.

Example:
    python -m simple_follower_ros2.auth_tool set-user admin admin
    python -m simple_follower_ros2.auth_tool list-users
"""

import argparse
import getpass
import json
import os
from pathlib import Path
import sys

from simple_follower_ros2.web_backend.security import (
    DEFAULT_CONFIG_PATH,
    ROLES,
    hash_password,
)


def _read(path):
    path = Path(path).expanduser()
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as error:
        raise SystemExit(f'cannot read {path}: {error}')
    if not isinstance(data, dict):
        raise SystemExit(f'{path} must contain a JSON object')
    return data


def _write(path, data):
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8',
    )
    os.chmod(temporary, 0o600)
    os.replace(temporary, path)
    os.chmod(path, 0o600)


def set_user(args):
    if args.role not in ROLES:
        raise SystemExit(f'role must be one of {", ".join(ROLES)}')
    password = args.password
    if password is None:
        password = getpass.getpass('password: ')
        confirmation = getpass.getpass('confirm: ')
        if password != confirmation:
            raise SystemExit('passwords do not match')
    if len(password) < 8:
        raise SystemExit('password must be at least 8 characters')
    config = _read(args.config)
    users = config.setdefault('users', {})
    users[args.user] = {
        'role': args.role,
        'password_hash': hash_password(password),
    }
    config.setdefault('enabled', True)
    _write(args.config, config)
    print(f'updated {args.user} ({args.role}) in {Path(args.config).expanduser()}')


def list_users(args):
    config = _read(args.config)
    for name, item in sorted((config.get('users') or {}).items()):
        print(f'{name}: {item.get("role")}')
    if not config.get('users'):
        print('(no users)')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--config', default=os.environ.get(
            'STATION_AUTH_FILE', str(DEFAULT_CONFIG_PATH)))
    subparsers = parser.add_subparsers(dest='command', required=True)
    set_parser = subparsers.add_parser('set-user')
    set_parser.add_argument('user')
    set_parser.add_argument('role', choices=ROLES)
    set_parser.add_argument(
        '--password', help='avoid in shell history; prompt is preferred')
    set_parser.set_defaults(handler=set_user)
    list_parser = subparsers.add_parser('list-users')
    list_parser.set_defaults(handler=list_users)
    args = parser.parse_args(argv)
    args.handler(args)
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv[1:]))
