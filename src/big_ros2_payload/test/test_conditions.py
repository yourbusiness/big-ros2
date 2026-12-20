import pytest

from big_ros2_core.task_config import CapturePolicy
from big_ros2_payload.conditions import (
    ConditionSample,
    evaluate_conditions,
    next_exposure_gain,
)


def sample(**changes):
    values = dict(
        linear_speed=0.0,
        angular_speed=0.0,
        image_ready=True,
        illumination_lux=200.0,
        exposure_gain=1.0,
    )
    values.update(changes)
    return ConditionSample(**values)


def test_healthy_conditions_pass():
    result = evaluate_conditions(sample(), CapturePolicy())
    assert result.ok and result.next_gain is None
    assert result.effective_lux == pytest.approx(200.0)


def test_disabled_conditions_do_not_require_samples():
    policy = CapturePolicy(conditions=('motion_stable',))
    result = evaluate_conditions(ConditionSample(0.0, 0.0, False, None), policy)
    assert result.ok and result.effective_lux is None


def test_missing_illumination_fails_only_when_enabled():
    sample_without_lux = sample(illumination_lux=None)
    result = evaluate_conditions(sample_without_lux, CapturePolicy())
    assert not result.ok and result.reason == '缺少光照测量'
    assert result.effective_lux is None and result.next_gain is None
    policy = CapturePolicy(conditions=('motion_stable', 'image_fresh'))
    assert evaluate_conditions(sample_without_lux, policy).ok


def test_motion_is_checked_before_image_and_illumination():
    result = evaluate_conditions(
        sample(linear_speed=None, image_ready=False, illumination_lux=None),
        CapturePolicy(),
    )
    assert '里程计' in result.reason


def test_moving_robot_does_not_pass():
    for changes in ({'linear_speed': 0.2}, {'angular_speed': -0.3}):
        result = evaluate_conditions(sample(**changes), CapturePolicy())
        assert not result.ok and '停稳' in result.reason and result.next_gain is None


def test_missing_odometry_does_not_pass():
    for changes in ({'linear_speed': None}, {'angular_speed': None}):
        result = evaluate_conditions(sample(**changes), CapturePolicy())
        assert not result.ok and '里程计' in result.reason and result.next_gain is None


def test_missing_camera_does_not_pass():
    result = evaluate_conditions(sample(image_ready=False), CapturePolicy())
    assert not result.ok and '相机' in result.reason and result.next_gain is None


def test_low_light_requests_enough_gain_for_one_retry():
    result = evaluate_conditions(sample(illumination_lux=80.0), CapturePolicy())
    assert not result.ok and '不足' in result.reason
    assert result.next_gain == pytest.approx(1.5)
    adjusted = evaluate_conditions(
        sample(illumination_lux=80.0, exposure_gain=result.next_gain),
        CapturePolicy(),
    )
    assert adjusted.ok and adjusted.effective_lux == pytest.approx(120.0)


def test_low_light_jumps_straight_to_needed_gain():
    result = evaluate_conditions(sample(illumination_lux=60.0), CapturePolicy())
    assert result.next_gain == pytest.approx(2.0)


def test_unrecoverable_low_light_stops_suggesting_gain():
    first = evaluate_conditions(sample(illumination_lux=20.0), CapturePolicy())
    assert first.next_gain == pytest.approx(4.0)
    second = evaluate_conditions(
        sample(illumination_lux=20.0, exposure_gain=4.0), CapturePolicy())
    assert not second.ok and second.next_gain is None


def test_too_bright_lowers_gain_to_minimum_then_stops():
    first = evaluate_conditions(sample(illumination_lux=3000.0), CapturePolicy())
    assert not first.ok and '过强' in first.reason
    assert first.next_gain == pytest.approx(0.25)
    second = evaluate_conditions(
        sample(illumination_lux=6000.0, exposure_gain=0.25), CapturePolicy())
    assert not second.ok and second.next_gain is None


def test_next_exposure_gain_rounds_and_handles_missing_or_zero_lux():
    assert next_exposure_gain(60.0, 1.3, CapturePolicy()) == pytest.approx(1.8)
    assert next_exposure_gain(200.0, 1.0, CapturePolicy()) is None
    assert next_exposure_gain(0.0, 1.0, CapturePolicy()) is None
    assert next_exposure_gain(None, 1.0, CapturePolicy()) is None


def test_boundary_values_pass():
    policy = CapturePolicy()
    at_min = evaluate_conditions(sample(
        linear_speed=-policy.stable_linear_speed_mps,
        angular_speed=policy.stable_angular_speed_rps,
        illumination_lux=policy.illumination_min,
    ), policy)
    at_max = evaluate_conditions(
        sample(illumination_lux=policy.illumination_max), policy)
    assert at_min.ok and at_min.next_gain is None
    assert at_max.ok and at_max.next_gain is None
