"""Interruptible simulated and manual charging behaviors."""
from datetime import datetime, timezone
import threading
import time
from typing import Protocol


CHARGING_STEPS = 5


def _wait_until(predicate, timeout_s):
    """Poll with Event.wait so stop requests never use an uninterruptible sleep."""
    waiter = threading.Event()
    deadline = time.monotonic() + timeout_s
    while not predicate():
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        waiter.wait(min(0.1, remaining))
    return True


def _finished_at():
    return datetime.now(timezone.utc).isoformat()


class ChargingBehavior(Protocol):
    simulated: bool

    def charge(self, charging_point, duration_s, target, initial_percent,
               emit, interrupted, reason='') -> str:
        ...


class TimedCharging:
    simulated = True

    def charge(self, charging_point, duration_s, target, initial_percent,
               emit, interrupted, reason=''):
        extra = {'reason': reason}
        target.clear()
        target.update({
            'status': 'charging',
            'battery_percent': initial_percent,
            'initial_percent': initial_percent,
            'simulated': True,
        })
        emit('charging_started', charging_point.name,
             battery_percent=initial_percent, simulated=True, **extra)
        for step in range(1, CHARGING_STEPS + 1):
            if _wait_until(interrupted, duration_s / CHARGING_STEPS):
                target['status'] = 'interrupted'
                return 'interrupted'
            target['battery_percent'] = round(
                initial_percent + (100.0 - initial_percent) * step / CHARGING_STEPS, 1)
            emit('charging_progress', charging_point.name,
                 battery_percent=target['battery_percent'], simulated=True, **extra)
        target.update(
            status='charged', battery_percent=100.0, finished_at=_finished_at())
        emit('charging_complete', charging_point.name,
             battery_percent=100.0, simulated=True, **extra)
        return 'charged'


class ManualCharging:
    simulated = False

    def charge(self, charging_point, duration_s, target, initial_percent,
               emit, interrupted, reason=''):
        return 'manual'
