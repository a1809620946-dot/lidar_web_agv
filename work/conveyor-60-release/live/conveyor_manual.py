"""Bounded protocol for one short manual conveyor pulse.

The Web layer accepts a structured JSON request (``{"action": "forward",
"seconds": 1.5}``), but the internal command bus must carry only an immutable,
already validated value: ``CommandBus`` rejects dictionaries on purpose and the
control thread re-validates whatever it receives.  Keeping both the parser and
the bounds in this module means the HTTP endpoint, the command bus and the
control thread cannot drift apart.

Wire format for the bus: ``"forward"`` / ``"backward"`` for the default pulse,
``"forward:1.5"`` for an explicit duration.  A negative or non-finite duration,
an empty string, a boolean, an unknown action and an out-of-range duration are
all refused with a Chinese message that the page can show verbatim.
"""

from __future__ import annotations

import math


MANUAL_ACTIONS = ('forward', 'backward')
MANUAL_MIN_SECONDS = 0.1
MANUAL_MAX_SECONDS = 3.0
MANUAL_DEFAULT_SECONDS = 3.0


def parse_manual_payload(payload):
    """Return ``(action, seconds)`` for one validated manual pulse payload."""

    if not isinstance(payload, str):
        raise ValueError('传送带手动命令必须是字符串')
    action, separator, raw_seconds = payload.strip().partition(':')
    if action not in MANUAL_ACTIONS:
        raise ValueError('手动动作只能是正转或反转；停止请使用单独的停止命令')
    if not separator:
        return action, MANUAL_DEFAULT_SECONDS
    if not raw_seconds:
        raise ValueError('传送带手动时长不能为空')
    try:
        seconds = float(raw_seconds)
    except (TypeError, ValueError):
        raise ValueError('传送带手动时长必须是秒数') from None
    if not math.isfinite(seconds):
        raise ValueError('传送带手动时长必须是有限秒数')
    if not MANUAL_MIN_SECONDS <= seconds <= MANUAL_MAX_SECONDS:
        raise ValueError(
            f'手动时长必须在 {MANUAL_MIN_SECONDS:g}..{MANUAL_MAX_SECONDS:g} 秒')
    return action, seconds


def manual_payload(action, seconds=None):
    """Build the canonical bus payload for one manual pulse."""

    if action not in MANUAL_ACTIONS:
        raise ValueError('手动动作只能是正转或反转；停止请使用单独的停止命令')
    if seconds is None:
        return action
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
        raise ValueError('传送带手动时长必须是秒数')
    if not math.isfinite(float(seconds)):
        raise ValueError('传送带手动时长必须是有限秒数')
    if not MANUAL_MIN_SECONDS <= float(seconds) <= MANUAL_MAX_SECONDS:
        raise ValueError(
            f'手动时长必须在 {MANUAL_MIN_SECONDS:g}..{MANUAL_MAX_SECONDS:g} 秒')
    return f'{action}:{round(float(seconds), 3):g}'
