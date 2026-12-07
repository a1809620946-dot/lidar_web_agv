"""Exclusive station-web ownership of the active-low RDK X5 DO board."""

from __future__ import annotations

import os

from simple_follower_ros2.conveyor_control import (
    DO_BACKWARD, DO_FORWARD, DO_TASK_GREEN, DO_TASK_RED,
)


class ConveyorHardware:
    def __init__(self, lock_path='/run/lock/s100-conveyor-io.lock'):
        import fcntl

        self._lock_file = None
        self.backend = None
        self._task_indicator = 'off'
        descriptor = os.open(
            lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        self._lock_file = os.fdopen(descriptor, 'w')
        try:
            fcntl.flock(self._lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.backend = ConveyorGPIOBackend()
        except Exception:
            self.close()
            raise

    def write_output(self, channel, enabled):
        if self.backend is None:
            raise RuntimeError('conveyor GPIO backend is closed')
        if channel in (DO_BACKWARD, DO_FORWARD):
            self.backend.write_output(channel, enabled)

    def set_task_indicator(self, indicator):
        if indicator == self._task_indicator:
            return
        if self.backend is None:
            raise RuntimeError('conveyor GPIO backend is closed')
        active = {'off': None, 'green': DO_TASK_GREEN, 'red': DO_TASK_RED}[indicator]
        # A partial write must be retried, including when the desired
        # indication returns to the previously applied state.
        self._task_indicator = None
        for channel in (DO_TASK_GREEN, DO_TASK_RED):
            if channel != active:
                self.backend.write_output(channel, False)
        if active is not None:
            self.backend.write_output(active, True)
        self._task_indicator = indicator

    def close(self):
        try:
            if self.backend is not None:
                self.backend.close()
        finally:
            self.backend = None
            if self._lock_file is not None:
                self._lock_file.close()
                self._lock_file = None


class ConveyorGPIOBackend:
    """Initialize the four active-low outputs wired to the conveyor and lamps."""

    PINS = {DO_BACKWARD: 40, DO_FORWARD: 38, DO_TASK_GREEN: 35, DO_TASK_RED: 37}

    def __init__(self):
        try:
            import Hobot.GPIO as GPIO
        except ImportError as error:
            raise RuntimeError('Hobot.GPIO is unavailable') from error
        self._gpio = GPIO
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        try:
            for pin in self.PINS.values():
                GPIO.setup(pin, GPIO.OUT, initial=GPIO.HIGH)
        except Exception:
            try:
                self.all_off()
            finally:
                GPIO.cleanup(list(self.PINS.values()))
            raise

    def write_output(self, channel, enabled):
        pin = self.PINS.get(channel)
        if pin is None:
            return
        self._gpio.output(pin, self._gpio.LOW if enabled else self._gpio.HIGH)

    def all_off(self):
        first_error = None
        for pin in self.PINS.values():
            try:
                self._gpio.output(pin, self._gpio.HIGH)
            except Exception as error:
                if first_error is None:
                    first_error = error
        if first_error is not None:
            raise first_error

    def close(self):
        try:
            self.all_off()
        finally:
            self._gpio.cleanup(list(self.PINS.values()))
