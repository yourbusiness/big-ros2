import pytest

from big_ros2_core import sampler
from big_ros2_core.providers import provider_ids, require_provider
from big_ros2_core.sampler import PoseLookup


def test_provider_registry_is_closed_and_kind_specific():
    assert provider_ids('capture') == ('camera_topic', 'none')
    assert provider_ids('measurements') == ('table', 'synthetic', 'none')
    assert provider_ids('battery') == ('scripted', 'battery_topic', 'none')
    assert provider_ids('charging') == ('timed', 'manual', 'docking')
    require_provider('capture', 'none')
    with pytest.raises(ValueError, match='未知 provider'):
        require_provider('capture', 'scripted')
    with pytest.raises(ValueError, match='未知 provider kind'):
        require_provider('unknown', 'none')


def test_pose_lookup_has_a_nullable_pose_and_error():
    assert PoseLookup(pose=None, error='timeout').error == 'timeout'


def test_odom_stale_after_s_is_at_least_one_second_or_three_periods():
    assert sampler.odom_stale_after_s(10.0) == 1.0     # 3 个周期只有 0.3 s，取下限
    assert sampler.odom_stale_after_s(100.0) == 1.0
    assert sampler.odom_stale_after_s(2.0) == 1.5      # 低频时按 3 个周期放宽
    assert sampler.odom_stale_after_s(0.5) == 6.0


def test_field_names_lists_dataclass_fields_in_declaration_order():
    from dataclasses import dataclass

    from big_ros2_core._validation import field_names

    @dataclass(frozen=True)
    class Sample:
        first: str
        second: int = 0

    assert field_names(Sample) == ('first', 'second')
