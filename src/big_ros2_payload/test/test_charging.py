from datetime import datetime

from big_ros2_core.task_config import Waypoint
from big_ros2_payload import charging
from big_ros2_payload.charging import ManualCharging, TimedCharging


CHARGER = Waypoint('dock', '', 0.0, 0.0, 0.0, ())


def test_timed_charging_runs_five_steps_and_writes_target():
    target = {'old': 'removed'}
    events = []
    result = TimedCharging().charge(
        CHARGER, 0.005, target, 35.0,
        lambda name, point, **fields: events.append((name, point, fields)),
        lambda: False,
        reason='low_battery',
    )
    assert result == 'charged'
    assert target['status'] == 'charged'
    assert target['battery_percent'] == 100.0
    assert target['initial_percent'] == 35.0 and target['simulated'] is True
    assert datetime.fromisoformat(target['finished_at']).tzinfo is not None
    assert [event[0] for event in events] == [
        'charging_started', *(('charging_progress',) * 5), 'charging_complete']
    assert all(event[1] == 'dock' for event in events)
    assert all(event[2]['simulated'] is True for event in events)
    assert all(event[2]['reason'] == 'low_battery' for event in events)
    assert [event[2]['battery_percent'] for event in events[1:-1]] == [
        48.0, 61.0, 74.0, 87.0, 100.0]


def test_timed_charging_can_be_interrupted(monkeypatch):
    monkeypatch.setattr(charging, '_wait_until', lambda predicate, timeout: True)
    target = {}
    events = []
    result = TimedCharging().charge(
        CHARGER, 10.0, target, 20.0,
        lambda name, point, **fields: events.append((name, fields)),
        lambda: True,
    )
    assert result == 'interrupted' and target['status'] == 'interrupted'
    assert target['battery_percent'] == 20.0
    assert [name for name, fields in events] == ['charging_started']


def test_timed_charging_keeps_empty_reason_in_events():
    events = []
    result = TimedCharging().charge(
        CHARGER, 0.001, {}, 0.0,
        lambda name, point, **fields: events.append(fields), lambda: False)
    assert result == 'charged'
    assert all(fields['reason'] == '' for fields in events)


def test_manual_charging_does_not_touch_target_or_emit_events():
    target = {'unchanged': True}
    events = []
    provider = ManualCharging()
    result = provider.charge(
        CHARGER, 10.0, target, 20.0,
        lambda *args, **fields: events.append((args, fields)), lambda: False)
    assert provider.simulated is False
    assert result == 'manual' and target == {'unchanged': True} and events == []
