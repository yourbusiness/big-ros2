import pytest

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
