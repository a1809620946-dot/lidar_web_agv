"""Sensor sequence for a PLC-coordinated two-station transfer."""


class PlcConveyorSequence:
    """Advance from verified station events and board-local sensor samples."""

    def __init__(self, outputs, travel_timeout=15.0):
        self.outputs = outputs
        self.travel_timeout = travel_timeout
        self.phase = 'WAITING_STATION_RUNNING'
        self.deadline = None
        self.front_clear_since = None

    def abort(self):
        self.phase = 'FAILED'
        self.deadline = None
        self.front_clear_since = None
        self.outputs.conveyor_stop()

    def tick(self, now, front, rear, *, permitted, station_running=False,
             second_station_parked=False, second_pick_acked=False):
        if self.phase in ('FAILED', 'UNLOADED'):
            return self.phase
        # A loaded AGV is expected to travel with both conveyor outputs off.
        if self.phase == 'LOADED' and not second_station_parked:
            return self.phase
        try:
            if not permitted:
                raise RuntimeError('传送带安全互锁未就绪')
            if front not in (0, 1) or rear not in (0, 1):
                raise RuntimeError('DI5 或 DI6 读取失败')
            phase = self.phase
            if phase == 'WAITING_STATION_RUNNING' and station_running:
                if rear:
                    raise RuntimeError('接料前 DI6 已触发')
                if front:
                    self.outputs.conveyor_stop()
                    self.phase = 'FRONT_PAUSE'
                    self.deadline = now + 0.5
                else:
                    self.outputs.conveyor_backward()
                    self.phase = 'REVERSE_TO_FRONT'
                    self.deadline = now + self.travel_timeout
            elif phase == 'REVERSE_TO_FRONT' and front:
                self.outputs.conveyor_stop()
                self.phase = 'FRONT_PAUSE'
                self.deadline = now + 0.5
            elif phase == 'FRONT_PAUSE' and now >= self.deadline:
                if rear:
                    self.phase = 'LOADED'
                    self.deadline = None
                else:
                    self.outputs.conveyor_backward()
                    self.phase = 'REVERSE_TO_REAR'
                    self.deadline = now + self.travel_timeout
            elif phase == 'REVERSE_TO_REAR' and rear:
                self.outputs.conveyor_stop()
                self.phase = 'LOADED'
                self.deadline = None
            elif phase == 'LOADED':
                if front or not rear:
                    raise RuntimeError('二站卸料前工件位置未确认')
                self.outputs.conveyor_forward()
                self.phase = 'FORWARD_TO_FRONT'
                self.deadline = now + self.travel_timeout
            elif phase == 'FORWARD_TO_FRONT' and front:
                self.outputs.conveyor_stop()
                self.phase = 'WAITING_SECOND_STATION_WORK'
                self.deadline = now + 120.0
            elif phase == 'WAITING_SECOND_STATION_WORK':
                if now >= self.deadline:
                    raise RuntimeError(f'传送带传感器等待超时（{phase}）')
                if front:
                    self.front_clear_since = None
                elif self.front_clear_since is None:
                    self.front_clear_since = now
                if (second_pick_acked and self.front_clear_since is not None
                        and now >= self.front_clear_since + 1.0):
                    self.phase = 'UNLOADED'
                    self.deadline = None
                    self.front_clear_since = None
            elif self.deadline is not None and now >= self.deadline:
                raise RuntimeError(f'传送带传感器等待超时（{phase}）')
        except Exception:
            self.abort()
            raise
        return self.phase
