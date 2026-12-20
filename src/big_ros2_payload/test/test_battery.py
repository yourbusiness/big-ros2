from types import SimpleNamespace

from big_ros2_core.task_config import LowBatteryPolicy, Waypoint
from big_ros2_payload.battery import NoBattery, ScriptedBattery, TopicBattery


FIRST = Waypoint('first', '', 0.0, 0.0, 0.0, ())
SECOND = Waypoint('second', '', 1.0, 0.0, 0.0, ())
LOW_BATTERY = LowBatteryPolicy('first', 15.0, 20.0)


def task(low_battery=LOW_BATTERY):
    return SimpleNamespace(policy=SimpleNamespace(low_battery=low_battery))


def test_scripted_battery_reports_only_at_configured_waypoint():
    provider = ScriptedBattery(task())
    assert provider.sample(FIRST) == 15.0
    assert provider.sample(SECOND) is None
    assert ScriptedBattery(task(None)).sample(FIRST) is None


class FakeSampler:
    def __init__(self, value):
        self.value = value

    def battery_percent(self):
        return self.value


def test_topic_battery_uses_sampler_validity_contract():
    assert TopicBattery(FakeSampler(72.5)).sample(FIRST) == 72.5
    assert TopicBattery(FakeSampler(None)).sample(FIRST) is None


class ExpiringSampler:
    def __init__(self, age, timeout_s):
        self.age = age
        self.timeout_s = timeout_s

    def battery_percent(self):
        return 50.0 if self.age <= self.timeout_s else None


def test_topic_battery_honours_sampler_expiration():
    assert TopicBattery(ExpiringSampler(4.9, 5.0)).sample(FIRST) == 50.0
    assert TopicBattery(ExpiringSampler(5.1, 5.0)).sample(FIRST) is None


def test_none_battery_never_reports_a_value():
    assert NoBattery().sample(FIRST) is None


def test_only_scripted_battery_is_simulated():
    assert ScriptedBattery(task()).simulated is True
    assert TopicBattery(FakeSampler(80.0)).simulated is False
    assert NoBattery().simulated is False
