import copy

import pytest
import yaml

from big_ros2_core.task_config import TaskConfigError, load_task_config


def valid_data():
    return {
        'name': 'generic_task',
        'frame_id': 'map',
        'waypoints': [
            {'name': 'first', 'device': 'sensor-a', 'pose': {'x': 1, 'y': 2, 'yaw': 0.1}},
            {'name': 'second', 'pose': {'x': 3, 'y': 4, 'yaw': -0.2}},
        ],
        'charging_point': {'name': 'charge', 'pose': {'x': 0, 'y': 0, 'yaw': 0}},
        'policy': {
            'low_battery': {
                'after_waypoint': 'first', 'battery_percent': 15,
                'threshold_percent': 20,
            },
        },
    }


def write_task(tmp_path, data):
    path = tmp_path / 'task.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return load_task_config(path)


def changed(path, value):
    data = valid_data()
    target = data
    parts = path.split('.')
    for part in parts[:-1]:
        if isinstance(target, list):
            target = target[int(part)]
        else:
            target = target.setdefault(part, {})
    last = parts[-1]
    if isinstance(target, list):
        target[int(last)] = value
    else:
        target[last] = value
    return data


def test_defaults_and_action_semantics(tmp_path):
    task = write_task(tmp_path, valid_data())
    assert task.waypoints[0].actions == ('check_conditions', 'capture')
    assert task.policy.retry.max_retries == 1
    assert task.policy.capture.conditions == (
        'motion_stable', 'image_fresh', 'illumination_range')
    assert task.policy.charging.initial_percent == 35.0
    assert task.charging_point.actions == ()
    assert task.charging_point.device == ''


def test_explicit_empty_and_reordered_actions(tmp_path):
    data = valid_data()
    data['waypoints'][0]['actions'] = []
    data['waypoints'][1]['actions'] = ['capture', 'check_conditions']
    task = write_task(tmp_path, data)
    assert task.waypoints[0].actions == ()
    assert task.waypoints[1].actions == ('check_conditions', 'capture')


@pytest.mark.parametrize('actions', [None, 'capture', ['unknown'], ['capture', 'capture']])
def test_invalid_actions_are_rejected(tmp_path, actions):
    data = valid_data()
    data['waypoints'][0]['actions'] = actions
    with pytest.raises(TaskConfigError, match='actions'):
        write_task(tmp_path, data)


@pytest.mark.parametrize(('path', 'value', 'reason'), [
    ('name', '', '非空'),
    ('frame_id', '', '非空'),
    ('waypoints', [], '非空列表'),
    ('waypoints.0.name', 'bad name', 'name'),
    ('waypoints.0.pose.x', True, '有限数字'),
    ('waypoints.0.pose.y', float('inf'), '有限数字'),
    ('waypoints.0.device', 1, '字符串'),
    ('policy.retry.max_retries', -1, '整数'),
    ('policy.retry.server_wait_timeout_s', 0, '大于 0'),
    ('policy.retry.navigation_timeout_s', 0, '大于 0'),
    ('policy.capture.settle_timeout_s', 0, '大于 0'),
    ('policy.capture.image_timeout_s', 0, '大于 0'),
    ('policy.capture.stable_linear_speed_mps', -1, '不能小于'),
    ('policy.capture.stable_angular_speed_rps', -1, '不能小于'),
    ('policy.capture.conditions', [], '非空'),
    ('policy.capture.conditions', ['unknown'], 'condition'),
    ('policy.capture.conditions', ['image_fresh', 'image_fresh'], '重复'),
    ('policy.capture.illumination_min', -1, '不能小于'),
    ('policy.capture.illumination_min', 1200, 'illumination'),
    ('policy.capture.exposure_gain_min', 0, '大于 0'),
    ('policy.capture.exposure_gain_max', 0.1, 'exposure_gain'),
    ('policy.capture.exposure_gain_step', 0, '大于 0'),
    ('policy.charging.duration_s', 0, '大于 0'),
    ('policy.charging.initial_percent', 101, '0 到 100'),
    ('policy.low_battery.after_waypoint', 'missing', 'after_waypoint'),
    ('policy.low_battery.after_waypoint', 'second', '最后'),
    ('policy.low_battery.battery_percent', 20, '小于'),
    ('policy.low_battery.threshold_percent', 101, '0 到 100'),
])
def test_invalid_task_values_are_rejected(tmp_path, path, value, reason):
    with pytest.raises(TaskConfigError, match=reason):
        write_task(tmp_path, changed(path, value))


def test_duplicate_waypoint_and_charging_names_are_rejected(tmp_path):
    data = valid_data()
    data['waypoints'][1]['name'] = 'first'
    with pytest.raises(TaskConfigError, match='重复'):
        write_task(tmp_path, data)
    data = valid_data()
    data['charging_point']['name'] = 'first'
    with pytest.raises(TaskConfigError, match='重复'):
        write_task(tmp_path, data)


def test_low_battery_requires_a_charging_point(tmp_path):
    data = valid_data()
    del data['charging_point']
    with pytest.raises(TaskConfigError, match='charging_point'):
        write_task(tmp_path, data)


def test_unknown_and_legacy_fields_are_rejected(tmp_path):
    for data in (
        changed('unexpected', 1),
        changed('waypoints.0.simulated_light_lux', 100),
        changed('policy.capture.illumination_min_lux', 100),
        changed('policy.charging.mode', 'simulated'),
    ):
        with pytest.raises(TaskConfigError, match='未知字段'):
            write_task(tmp_path, data)
