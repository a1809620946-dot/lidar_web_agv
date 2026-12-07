"""Work-permit gate above the conveyor IO interlock (plan 112/S5).

No ROS, board access, or real motion: every output backend here only records
writes and the permit clock is injected.
"""

import pytest

from simple_follower_ros2.conveyor_control import (
    DO_BACKWARD,
    DO_FORWARD,
    DO_TASK_GREEN,
    InterlockedOutputs,
    WorkPermit,
)


STAGE = "docking_completed"


class FakeClock:
    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def make_outputs(permit=None, permitted=True):
    writes = []
    delays = []
    outputs = InterlockedOutputs(
        lambda channel, enabled: writes.append((channel, enabled)),
        sleep=delays.append,
        outputs_permitted=lambda: permitted,
        work_permit=permit,
    )
    return outputs, writes, delays


@pytest.mark.parametrize("ttl", [0, 0.0, -1, -0.001])
def test_work_permit_rejects_non_positive_ttl(ttl):
    with pytest.raises(ValueError, match="ttl"):
        WorkPermit(ttl_s=ttl)


@pytest.mark.parametrize("stage", [
    "docking", "docking_started", "arrived", "docking_completed ",
    "DOCKING_COMPLETED", "", None,
])
def test_permit_is_granted_only_for_completed_docking(stage):
    permit = WorkPermit(clock=FakeClock())

    assert permit.grant("task-1", stage) is False
    assert permit.check()[0] is False
    snapshot = permit.snapshot()
    assert snapshot["granted"] is False
    assert snapshot["task_id"] is None
    assert snapshot["stage"] is None


@pytest.mark.parametrize("task_id", ["", "   ", None])
def test_permit_is_not_granted_without_task_id(task_id):
    permit = WorkPermit(clock=FakeClock())

    assert permit.grant(task_id, STAGE) is False
    assert permit.check() == (False, "尚未获得整车作业许可")


def test_grant_then_check_passes_and_snapshot_counts_down():
    clock = FakeClock(100.0)
    permit = WorkPermit(ttl_s=30.0, clock=clock)

    assert permit.grant("task-7", STAGE) is True
    assert permit.check() == (True, "")
    assert permit.check("task-7") == (True, "")

    clock.advance(29.999)
    assert permit.check() == (True, "")
    snapshot = permit.snapshot()
    assert snapshot["granted"] is True
    assert snapshot["task_id"] == "task-7"
    assert snapshot["stage"] == STAGE
    assert snapshot["expires_in_s"] == pytest.approx(0.001)
    assert snapshot["revoke_reason"] == ""


def test_default_ttl_uses_monotonic_clock():
    permit = WorkPermit()

    assert permit.grant("task-1", STAGE) is True
    snapshot = permit.snapshot()
    assert snapshot["granted"] is True
    assert 59.0 < snapshot["expires_in_s"] <= 60.0


def test_wrong_task_id_is_refused_without_revoking():
    permit = WorkPermit(clock=FakeClock())
    permit.grant("task-a", STAGE)

    granted, reason = permit.check("task-b")

    assert granted is False
    assert "任务" in reason and "task-b" in reason
    assert permit.check("task-a") == (True, "")
    assert permit.snapshot()["granted"] is True


def test_refused_grant_keeps_existing_permit():
    permit = WorkPermit(clock=FakeClock())
    permit.grant("task-1", STAGE)

    assert permit.grant("task-2", "docking") is False
    assert permit.check("task-1") == (True, "")


def test_new_completed_docking_grant_replaces_previous_permit():
    clock = FakeClock()
    permit = WorkPermit(ttl_s=10.0, clock=clock)
    permit.grant("task-1", STAGE)

    clock.advance(4.0)
    assert permit.grant("task-2", STAGE) is True

    snapshot = permit.snapshot()
    assert snapshot["task_id"] == "task-2"
    assert snapshot["expires_in_s"] == pytest.approx(10.0)
    assert permit.check("task-1")[0] is False


def test_expired_permit_auto_revokes():
    clock = FakeClock(50.0)
    permit = WorkPermit(ttl_s=5.0, clock=clock)
    permit.grant("task-3", STAGE)

    clock.advance(4.999)
    assert permit.check()[0] is True

    clock.advance(0.001)
    assert permit.check() == (False, "作业许可已过期")

    snapshot = permit.snapshot()
    assert snapshot["granted"] is False
    assert snapshot["task_id"] is None
    assert snapshot["stage"] is None
    assert snapshot["expires_in_s"] == 0.0
    assert snapshot["revoke_reason"] == "作业许可已过期"

    # Auto-revocation is permanent; a clock rollback cannot restore it.
    clock.now = 50.0
    assert permit.check("task-3") == (False, "作业许可已过期")


def test_snapshot_expires_lazily_like_check():
    clock = FakeClock()
    permit = WorkPermit(ttl_s=10.0, clock=clock)
    permit.grant("task-1", STAGE)

    clock.advance(11.0)

    assert permit.snapshot()["granted"] is False
    assert permit.snapshot()["revoke_reason"] == "作业许可已过期"
    assert permit.check() == (False, "作业许可已过期")


def test_revoke_clears_and_remembers_reason():
    permit = WorkPermit(clock=FakeClock())
    permit.grant("task-1", STAGE)

    permit.revoke("等待下一次对接")

    granted, reason = permit.check()
    assert granted is False
    assert "等待下一次对接" in reason
    snapshot = permit.snapshot()
    assert snapshot["granted"] is False
    assert snapshot["task_id"] is None
    assert snapshot["stage"] is None
    assert snapshot["revoke_reason"] == "等待下一次对接"

    # Idempotent: repeated revocation is harmless and the last reason wins.
    permit.revoke("任务取消")
    permit.revoke("任务取消")
    assert permit.snapshot()["revoke_reason"] == "任务取消"
    assert permit.check()[0] is False

    # A completed docking task grants a fresh permit and clears the reason.
    assert permit.grant("task-2", STAGE) is True
    assert permit.snapshot()["revoke_reason"] == ""
    assert permit.check("task-2") == (True, "")


def test_revoke_without_prior_grant_stays_refused():
    permit = WorkPermit(clock=FakeClock())

    permit.revoke()
    permit.revoke("")

    assert permit.check()[0] is False


def test_interlocked_outputs_without_permit_keep_existing_behaviour():
    outputs, writes, delays = make_outputs()

    outputs.conveyor_backward()
    outputs.conveyor_forward()

    assert writes == [
        (DO_BACKWARD, True),
        (DO_BACKWARD, False),
        (DO_FORWARD, True),
    ]
    assert delays == [0.1]
    assert outputs.states[DO_FORWARD]
    assert not outputs.states[DO_BACKWARD]

    outputs.set_output(0, True)
    outputs.all_off()
    assert not any(outputs.states.values())
    assert writes[-8:] == [(channel, False) for channel in range(8)]


def test_interlocked_outputs_without_permit_enforce_chassis_guard():
    outputs, writes, _ = make_outputs(permitted=False)

    with pytest.raises(RuntimeError, match="chassis motion interlock"):
        outputs.conveyor_forward()

    assert writes == []
    assert not any(outputs.states.values())


def test_permit_refuses_motion_before_grant():
    permit = WorkPermit(clock=FakeClock())
    outputs, writes, delays = make_outputs(permit=permit)

    requests = (
        outputs.conveyor_forward,
        outputs.conveyor_backward,
        lambda: outputs.set_output(DO_FORWARD, True),
        lambda: outputs.set_output(DO_BACKWARD, True),
    )
    for request in requests:
        with pytest.raises(RuntimeError, match="尚未获得整车作业许可"):
            request()

    assert writes == []
    assert delays == []
    assert not any(outputs.states.values())


def test_permit_does_not_block_non_motion_or_disable_paths():
    permit = WorkPermit(clock=FakeClock())
    outputs, writes, _ = make_outputs(permit=permit)

    outputs.set_output(0, True)
    outputs.set_output(DO_TASK_GREEN, True)
    assert outputs.states[0] and outputs.states[DO_TASK_GREEN]

    outputs.conveyor_stop()
    outputs.set_output(DO_FORWARD, False)
    outputs.all_off()

    assert not any(outputs.states.values())
    assert writes == [
        (0, True),
        (DO_TASK_GREEN, True),
        (DO_BACKWARD, False),
        (DO_FORWARD, False),
    ] + [(channel, False) for channel in range(8)]


def test_grant_allows_motion_and_switch_keeps_dead_time():
    clock = FakeClock()
    permit = WorkPermit(ttl_s=30.0, clock=clock)
    assert permit.grant("task-1", STAGE) is True
    outputs, writes, delays = make_outputs(permit=permit)

    outputs.conveyor_forward()
    assert outputs.states[DO_FORWARD]
    assert writes == [(DO_FORWARD, True)]

    outputs.conveyor_backward()
    assert writes == [
        (DO_FORWARD, True),
        (DO_FORWARD, False),
        (DO_BACKWARD, True),
    ]
    assert delays == [0.1]
    assert outputs.states[DO_BACKWARD]
    assert not outputs.states[DO_FORWARD]


def test_motion_refused_after_permit_expiry():
    clock = FakeClock()
    permit = WorkPermit(ttl_s=5.0, clock=clock)
    assert permit.grant("task-1", STAGE) is True
    outputs, writes, _ = make_outputs(permit=permit)

    outputs.conveyor_forward()
    assert outputs.states[DO_FORWARD]

    clock.advance(5.0)
    with pytest.raises(RuntimeError, match="作业许可已过期"):
        outputs.conveyor_backward()

    assert writes == [(DO_FORWARD, True)]
    assert outputs.states[DO_FORWARD]
    assert not outputs.states[DO_BACKWARD]

    # Stopping is never blocked by the permit.
    outputs.conveyor_stop()
    assert not any(outputs.states.values())
    assert writes[-2:] == [(DO_BACKWARD, False), (DO_FORWARD, False)]


def test_motion_refused_after_revoke():
    permit = WorkPermit(clock=FakeClock())
    assert permit.grant("task-1", STAGE) is True
    outputs, writes, _ = make_outputs(permit=permit)

    outputs.conveyor_backward()
    permit.revoke("取消任务")

    with pytest.raises(RuntimeError, match="取消任务"):
        outputs.conveyor_forward()

    assert writes == [(DO_BACKWARD, True)]
    assert outputs.states[DO_BACKWARD]
    outputs.all_off()
    assert not any(outputs.states.values())


def test_permit_refusal_does_not_toggle_any_output_state():
    clock = FakeClock()
    permit = WorkPermit(ttl_s=10.0, clock=clock)
    assert permit.grant("task-1", STAGE) is True
    outputs, writes, _ = make_outputs(permit=permit)

    outputs.set_output(0, True)
    outputs.conveyor_forward()
    states_before = dict(outputs.states)
    writes_before = list(writes)

    permit.revoke("等待新任务")
    with pytest.raises(RuntimeError, match="等待新任务"):
        outputs.conveyor_backward()
    # A redundant enable request is refused before the no-op shortcut.
    with pytest.raises(RuntimeError, match="等待新任务"):
        outputs.conveyor_forward()

    assert outputs.states == states_before
    assert writes == writes_before


def test_chassis_guard_still_blocks_motion_with_valid_permit():
    permit = WorkPermit(clock=FakeClock())
    assert permit.grant("task-1", STAGE) is True
    outputs, writes, _ = make_outputs(permit=permit, permitted=False)

    with pytest.raises(RuntimeError, match="chassis motion interlock"):
        outputs.conveyor_forward()

    assert writes == []
    assert not any(outputs.states.values())


def test_permit_is_rechecked_after_direction_switch_delay():
    permit = WorkPermit(clock=FakeClock())
    assert permit.grant("task-1", STAGE) is True
    writes = []

    def revoke_during_delay(_seconds):
        permit.revoke("切换方向时撤销")

    outputs = InterlockedOutputs(
        lambda channel, enabled: writes.append((channel, enabled)),
        sleep=revoke_during_delay,
        outputs_permitted=lambda: True,
        work_permit=permit,
    )

    outputs.conveyor_backward()
    with pytest.raises(RuntimeError, match="切换方向时撤销"):
        outputs.conveyor_forward()

    assert writes == [(DO_BACKWARD, True), (DO_BACKWARD, False)]
    assert not any(outputs.states.values())
