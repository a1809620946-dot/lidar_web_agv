"""Switch the two return-timing collectors between missions."""
import os
import subprocess
from concurrent.futures import Future, TimeoutError
from pathlib import Path

UNIT = 's100-return-observer.service'
DISABLED = Path('/home/wheeltec/s100_data/return-monitor.disabled')


class MonitorSwitch:
    def __init__(self):
        self.directory = os.environ.get('S100_RETURN_TIMING_DIR')
        self.station_enabled = None
        self.pending = None

    def observer_state(self):
        result = subprocess.run(
            ['/usr/bin/systemctl', 'show', '-p', 'ActiveState', '--value', UNIT],
            capture_output=True, text=True, timeout=4, check=True)
        return result.stdout.strip()

    def status(self):
        try:
            observer = self.observer_state() if self.directory else 'unavailable'
        except (OSError, subprocess.SubprocessError):
            observer = 'unknown'
        return dict(configured=bool(self.directory), station=self.station_enabled,
                    observer=observer, desired=bool(self.directory and not DISABLED.exists()))

    def _station(self, enabled):
        future = Future()
        self.pending = (enabled, future)
        try:
            return future.result(timeout=5)
        except TimeoutError:
            if future.cancel():
                raise RuntimeError('等待站控空闲执行器超时')
            return future.result()

    def _apply(self, enabled):
        # Disable first on the station so outstanding evidence can veto the change.
        if not enabled:
            writer = self._station(False)
            if writer:
                writer.join(timeout=4)
                if writer.is_alive():
                    raise RuntimeError('返航证据线程尚未停止')
            DISABLED.touch()
        else:
            DISABLED.unlink(missing_ok=True)
        subprocess.run(['/usr/bin/sudo', '-n', '/usr/bin/systemctl',
                        'start' if enabled else 'stop', UNIT],
                       capture_output=True, text=True, check=True, timeout=15)
        if self.observer_state() != ('active' if enabled else 'inactive'):
            raise RuntimeError('独立观察服务未到达目标状态')
        if enabled:
            self._station(True)

    def change(self, enabled):
        before = self.status()
        if (before['station'] is None or not self.directory):
            raise RuntimeError('站控性能监控尚未就绪')
        if (before['station'] == enabled and before['desired'] == enabled
                and before['observer'] == ('active' if enabled else 'inactive')):
            return before
        try:
            self._apply(enabled)
        except Exception:
            if self.status() != before:
                self._apply(before['station'])
            raise
        return self.status()


monitor = MonitorSwitch()
