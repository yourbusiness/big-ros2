"""Battery providers; ROS subscription and validity live behind Sampler."""
from typing import Protocol


class BatteryProvider(Protocol):
    def sample(self, waypoint) -> float | None: ...


class ScriptedBattery:
    def __init__(self, task):
        self._low_battery = task.policy.low_battery

    def sample(self, waypoint):
        if (self._low_battery is not None
                and waypoint.name == self._low_battery.after_waypoint):
            return self._low_battery.battery_percent
        return None


class TopicBattery:
    def __init__(self, sampler):
        self._sampler = sampler

    def sample(self, waypoint):
        return self._sampler.battery_percent()


class NoBattery:
    def sample(self, waypoint):
        return None
