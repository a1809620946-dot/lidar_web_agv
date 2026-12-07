"""Low-cost board diagnostics without psutil or ROS."""

import os
from pathlib import Path
import shutil


def read_meminfo(proc_root='/proc'):
    values = {}
    try:
        with open(Path(proc_root) / 'meminfo', 'r', encoding='utf-8') as handle:
            for line in handle:
                key, _, rest = line.partition(':')
                if key in ('MemTotal', 'MemAvailable', 'SwapTotal',
                           'SwapFree'):
                    values[key] = int(rest.strip().split()[0]) * 1024
    except (OSError, ValueError, IndexError):
        return {}
    total = values.get('MemTotal')
    available = values.get('MemAvailable')
    if total:
        values['used_percent'] = round(
            (total - (available or 0)) / total * 100.0, 1)
    return values


def read_loadavg(proc_root='/proc'):
    try:
        text = (Path(proc_root) / 'loadavg').read_text(encoding='utf-8')
        parts = text.split()
        return {
            '1m': float(parts[0]),
            '5m': float(parts[1]),
            '15m': float(parts[2]),
        }
    except (OSError, ValueError, IndexError):
        return {}


def disk_snapshot(path):
    try:
        usage = shutil.disk_usage(str(path))
    except OSError:
        return {}
    return {
        'total': usage.total,
        'used': usage.used,
        'free': usage.free,
        'used_percent': round(usage.used / usage.total * 100.0, 1)
        if usage.total else 0.0,
    }


def read_uptime(proc_root='/proc'):
    try:
        return float((Path(proc_root) / 'uptime').read_text(
            encoding='utf-8').split()[0])
    except (OSError, ValueError, IndexError):
        return None


def resource_snapshot(data_root, proc_root='/proc'):
    return {
        'cpu_count': os.cpu_count() or 0,
        'load': read_loadavg(proc_root),
        'memory': read_meminfo(proc_root),
        'data_disk': disk_snapshot(data_root),
        'uptime_seconds': read_uptime(proc_root),
        'pid': os.getpid(),
    }
