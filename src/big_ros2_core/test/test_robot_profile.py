import copy
from dataclasses import fields

import pytest
import yaml

from big_ros2_core.robot_profile import (
    ProfileConfigError,
    RobotProfile,
    load_robot_profile,
)


def valid_data():
    return {
        'name': 'generic_sim',
        'mode': 'sim',
        'runtime': {
            'adapter': 'generic_adapter',
            'providers': {
                'capture': 'camera_topic',
                'measurements': 'synthetic',
                'battery': 'scripted',
                'charging': 'timed',
            },
        },
        'frames': {
            'map': 'map', 'odom': 'odom', 'base': 'base_link',
            'scan': 'base_scan', 'camera': 'camera_frame',
        },
        'topics': {
            'scan': '/scan', 'odom': '/odom', 'joints': '/joint_states',
            'camera': '/camera/image', 'clock': '/clock', 'cmd_vel': '/cmd_vel',
            'cmd_vel_type': 'Twist', 'battery': '',
        },
        'sensors': {},
        'lidar': {'range_min': 0.1, 'range_max': 20.0},
        'motion': {
            'robot_radius': 0.3,
            'max_linear_speed_mps': 0.5,
            'max_angular_speed_rps': 1.0,
        },
        'nav2': {'distro': 'jazzy', 'lifecycle_nodes': ['map_server', 'amcl']},
        'capabilities': {
            'mapping': True, 'navigation': True, 'patrol': True, 'safety': False,
        },
    }


def write_profile(tmp_path, data):
    path = tmp_path / 'profile.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return load_robot_profile(path)


def changed(path, value):
    data = valid_data()
    target = data
    parts = path.split('.')
    for part in parts[:-1]:
        target = target[part]
    target[parts[-1]] = value
    return data


def test_complete_profile_uses_documented_sensor_defaults(tmp_path):
    profile = write_profile(tmp_path, valid_data())
    assert isinstance(profile, RobotProfile)
    assert profile.use_sim_time is True
    assert profile.runtime.providers.capture == 'camera_topic'
    assert profile.sensors.clock_min_rate_hz == 5.0
    assert profile.sensors.scan_expected_points == 0
    assert profile.sensors.joints_expected_count == 0
    assert profile.sensors.battery_timeout_s == 5.0
    assert profile.topics.joints == '/joint_states'
    assert profile.nav2.lifecycle_nodes == ('map_server', 'amcl')


def test_sensor_zero_means_unlimited_and_optional_topics_can_be_empty(tmp_path):
    data = valid_data()
    data['topics']['joints'] = ''
    data['topics']['camera'] = ''
    data['runtime']['providers']['capture'] = 'none'
    data['sensors'] = {
        'scan_expected_points': 0,
        'joints_expected_count': 0,
        'camera_encoding': '',
    }
    profile = write_profile(tmp_path, data)
    assert profile.topics.joints == ''
    assert profile.sensors.camera_encoding == ''
    assert profile.runtime.providers.capture == 'none'


def test_twist_stamped_is_valid_only_for_jazzy(tmp_path):
    data = changed('topics.cmd_vel_type', 'TwistStamped')
    assert write_profile(tmp_path, data).topics.cmd_vel_type == 'TwistStamped'
    data['nav2']['distro'] = 'humble'
    with pytest.raises(ProfileConfigError, match='TwistStamped'):
        write_profile(tmp_path, data)


@pytest.mark.parametrize('key', [
    'name', 'mode', 'runtime', 'frames', 'topics', 'sensors',
    'lidar', 'motion', 'nav2', 'capabilities',
])
def test_every_top_level_section_is_required(tmp_path, key):
    data = valid_data()
    del data[key]
    with pytest.raises(ProfileConfigError, match=key):
        write_profile(tmp_path, data)


@pytest.mark.parametrize('section', [
    'frames', 'topics', 'lidar', 'motion', 'nav2', 'capabilities',
])
def test_required_nested_fields_cannot_be_omitted(tmp_path, section):
    data = valid_data()
    key = next(iter(data[section]))
    del data[section][key]
    with pytest.raises(ProfileConfigError, match=key):
        write_profile(tmp_path, data)


def test_runtime_requires_exactly_four_provider_keys(tmp_path):
    data = valid_data()
    del data['runtime']['providers']['capture']
    with pytest.raises(ProfileConfigError, match='capture'):
        write_profile(tmp_path, data)
    data = valid_data()
    data['runtime']['providers']['extra'] = 'none'
    with pytest.raises(ProfileConfigError, match='未知字段'):
        write_profile(tmp_path, data)


@pytest.mark.parametrize(('path', 'value', 'reason'), [
    ('mode', 'auto', 'mode'),
    ('name', '', '非空'),
    ('runtime.adapter', '', '非空'),
    ('runtime.providers.capture', 'scripted', '未知 provider'),
    ('runtime.providers.charging', 'docking', '未实现'),
    ('frames.base', '', '非空'),
    ('topics.scan', '', '非空'),
    ('topics.cmd_vel_type', 'Other', 'cmd_vel_type'),
    ('sensors.require_clock', 'true', 'true 或 false'),
    ('sensors.clock_min_rate_hz', 0, '大于 0'),
    ('sensors.scan_min_valid_ratio', 1.1, '0 到 1'),
    ('sensors.scan_expected_points', None, '整数'),
    ('sensors.joints_expected_count', -1, '整数'),
    ('sensors.battery_timeout_s', 0, '大于 0'),
    ('lidar.range_min', -0.1, '不能小于'),
    ('lidar.range_max', 0.1, 'range_max'),
    ('motion.robot_radius', 0, '大于 0'),
    ('motion.max_linear_speed_mps', True, '有限数字'),
    ('nav2.distro', 'rolling', 'distro'),
    ('nav2.lifecycle_nodes', [], '非空列表'),
    ('nav2.lifecycle_nodes', ['amcl', 'amcl'], '重复'),
    ('capabilities.safety', 1, 'true 或 false'),
])
def test_invalid_scalars_and_ranges_are_rejected(tmp_path, path, value, reason):
    with pytest.raises(ProfileConfigError, match=reason):
        write_profile(tmp_path, changed(path, value))


@pytest.mark.parametrize('provider', ['capture', 'measurements', 'battery'])
def test_conditional_topics_are_enforced(tmp_path, provider):
    data = valid_data()
    if provider == 'capture':
        data['topics']['camera'] = ''
        reason = 'topics.camera'
    elif provider == 'battery':
        data['runtime']['providers']['battery'] = 'battery_topic'
        data['topics']['battery'] = ''
        reason = 'topics.battery'
    else:
        data['runtime']['providers']['measurements'] = 'invalid'
        reason = '未知 provider'
    with pytest.raises(ProfileConfigError, match=reason):
        write_profile(tmp_path, data)


@pytest.mark.parametrize(('path', 'value'), [
    ('runtime.providers.battery', 'scripted'),
    ('runtime.providers.charging', 'timed'),
    ('runtime.providers.measurements', 'synthetic'),
])
def test_real_mode_rejects_simulated_providers(tmp_path, path, value):
    data = valid_data()
    data['mode'] = 'real'
    data['runtime']['providers'] = {
        'capture': 'camera_topic', 'measurements': 'none',
        'battery': 'none', 'charging': 'manual',
    }
    target = data['runtime']['providers']
    target[path.split('.')[-1]] = value
    with pytest.raises(ProfileConfigError, match='实机'):
        write_profile(tmp_path, data)


def test_real_mode_accepts_non_simulated_providers(tmp_path):
    data = valid_data()
    data['mode'] = 'real'
    data['runtime']['providers'] = {
        'capture': 'camera_topic', 'measurements': 'none',
        'battery': 'none', 'charging': 'manual',
    }
    profile = write_profile(tmp_path, data)
    assert profile.use_sim_time is False


def test_unknown_fields_are_rejected_at_top_and_nested_levels(tmp_path):
    for data in (changed('unexpected', 1), changed('motion.unexpected', 1)):
        with pytest.raises(ProfileConfigError, match='未知字段'):
            write_profile(tmp_path, data)


def test_capability_support_and_require(tmp_path):
    profile = write_profile(tmp_path, valid_data())
    assert profile.supports('mapping') is True
    assert profile.supports('safety') is False
    assert profile.require('mapping') is None
    with pytest.raises(ProfileConfigError, match='safety'):
        profile.require('safety')
    with pytest.raises(ProfileConfigError, match='未知 capability'):
        profile.supports('unknown')


def test_dataclasses_are_frozen(tmp_path):
    profile = write_profile(tmp_path, valid_data())
    for value in (profile, profile.runtime, profile.sensors, profile.nav2):
        with pytest.raises((AttributeError, TypeError)):
            value.name = 'changed'
    assert len(fields(profile)) == 10
