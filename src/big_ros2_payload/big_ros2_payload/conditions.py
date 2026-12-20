"""Pure capture-condition evaluation, independent of ROS message types."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ConditionSample:
    linear_speed: float | None
    angular_speed: float | None
    image_ready: bool
    illumination_lux: float | None
    exposure_gain: float = 1.0


@dataclass(frozen=True)
class ConditionResult:
    ok: bool
    reason: str
    effective_lux: float | None
    next_gain: float | None = None


@dataclass(frozen=True)
class CaptureResult:
    ok: bool
    photo: str | None = None
    actual_pose: dict | None = None
    timestamp: str | None = None
    error: str | None = None


def next_exposure_gain(lux, gain, policy):
    """Return the next stepped gain, or None when no adjustment can help."""
    if lux is None or lux <= 0:
        return None
    effective = lux * gain
    if effective < policy.illumination_min:
        target = policy.illumination_min
        bound = policy.exposure_gain_max
        sign = 1.0
    elif effective > policy.illumination_max:
        target = policy.illumination_max
        bound = policy.exposure_gain_min
        sign = -1.0
    else:
        return None
    required = target / lux
    steps = max(1, math.ceil(
        abs(required - gain) / policy.exposure_gain_step - 1e-9))
    candidate = round(gain + sign * steps * policy.exposure_gain_step, 6)
    candidate = min(bound, candidate) if sign > 0 else max(bound, candidate)
    return None if abs(candidate - gain) < 1e-9 else candidate


def evaluate_conditions(sample, policy):
    effective = (
        sample.illumination_lux * sample.exposure_gain
        if sample.illumination_lux is not None else None
    )
    conditions = policy.conditions
    if 'motion_stable' in conditions:
        if sample.linear_speed is None or sample.angular_speed is None:
            return ConditionResult(False, '没有里程计，无法确认机器人已停稳', effective)
        if (abs(sample.linear_speed) > policy.stable_linear_speed_mps
                or abs(sample.angular_speed) > policy.stable_angular_speed_rps):
            return ConditionResult(False, '机器人尚未停稳', effective)
    if 'image_fresh' in conditions and not sample.image_ready:
        return ConditionResult(False, '没有可用的相机图像', effective)
    if 'illumination_range' in conditions:
        if effective is None:
            return ConditionResult(False, '缺少光照测量', None)
        if effective < policy.illumination_min:
            return ConditionResult(
                False,
                f'模拟光照不足：{effective:.1f} lux',
                effective,
                next_exposure_gain(
                    sample.illumination_lux, sample.exposure_gain, policy),
            )
        if effective > policy.illumination_max:
            return ConditionResult(
                False,
                f'模拟光照过强：{effective:.1f} lux',
                effective,
                next_exposure_gain(
                    sample.illumination_lux, sample.exposure_gain, policy),
            )
    return ConditionResult(True, '巡检条件满足', effective)
