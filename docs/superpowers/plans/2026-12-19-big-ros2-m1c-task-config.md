# big-ros2 M1c Task and Measurements Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Implement strict task, waypoint-action, policy, low-battery, and measurement configuration parsing without ROS or provider implementations.

**Architecture:** `task_config.py` owns task-local invariants and measurement-file shape. Site loading later adds only cross-file profile/provider/dock rules. Omitted waypoint actions remain distinct from an explicit empty list, and charging points use the same parsed `Waypoint` type with fixed empty actions.

**Tech Stack:** Python 3.11, dataclasses, PyYAML, pytest.

---

### Task 1: Write failing task and measurements tests

**Files:**
- Create: `src/big_ros2_core/test/test_task_config.py`
- Create: `src/big_ros2_core/test/test_measurements_config.py`

- [x] **Step 1: Add task tests**

### src/big_ros2_core/test/test_task_config.py
```python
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
```

- [x] **Step 2: Add measurement tests**

### src/big_ros2_core/test/test_measurements_config.py
```python
import pytest
import yaml

from big_ros2_core.task_config import (
    TaskConfigError,
    load_measurements,
    load_task_config,
)


def write_task(tmp_path):
    path = tmp_path / 'task.yaml'
    path.write_text(yaml.safe_dump({
        'name': 'task', 'frame_id': 'map',
        'waypoints': [
            {'name': 'a', 'pose': {'x': 0, 'y': 0, 'yaw': 0}},
            {'name': 'b', 'pose': {'x': 1, 'y': 1, 'yaw': 0}},
        ],
    }), encoding='utf-8')
    return load_task_config(path)


def write_measurements(tmp_path, data, provider='synthetic'):
    path = tmp_path / 'measurements.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return load_measurements(path, write_task(tmp_path), provider)


def valid_measurements():
    return {
        'a': {
            'illumination_lux': 300,
            'temperature_c': 40.2,
            'ranges': {'vibration': {'min': 1, 'max': 2, 'digits': 3}},
        },
        'b': {'illumination_lux': 200, 'ranges': {}},
    }


def test_table_and_synthetic_shapes_load(tmp_path):
    table = valid_measurements()
    for entry in table.values():
        del entry['ranges']
    loaded = write_measurements(tmp_path, table, provider='table')
    assert loaded['a']['illumination_lux'] == 300.0
    synthetic = write_measurements(tmp_path, valid_measurements())
    assert synthetic['a']['ranges']['vibration']['min'] == 1.0


def test_measurements_must_cover_every_waypoint(tmp_path):
    data = valid_measurements()
    del data['b']
    with pytest.raises(TaskConfigError, match='覆盖'):
        write_measurements(tmp_path, data)


@pytest.mark.parametrize('key', ['ranges', 'simulated'])
def test_reserved_static_fields_cannot_conflict(tmp_path, key):
    data = valid_measurements()
    if key == 'ranges':
        data['a']['ranges'] = {'temperature_c': {'min': 0, 'max': 1, 'digits': 1}}
    else:
        data['a']['simulated'] = False
    with pytest.raises(TaskConfigError, match='冲突|保留'):
        write_measurements(tmp_path, data)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), True, 'bright'])
def test_illumination_must_be_finite_number(tmp_path, value):
    data = valid_measurements()
    data['a']['illumination_lux'] = value
    with pytest.raises(TaskConfigError, match='illumination_lux'):
        write_measurements(tmp_path, data)


def test_range_bounds_digits_and_static_scalars_are_validated(tmp_path):
    data = valid_measurements()
    data['a']['ranges']['vibration']['min'] = 3
    with pytest.raises(TaskConfigError, match='min'):
        write_measurements(tmp_path, data)
    data = valid_measurements()
    data['a']['ranges']['vibration']['digits'] = -1
    with pytest.raises(TaskConfigError, match='digits'):
        write_measurements(tmp_path, data)
    data = valid_measurements()
    data['a']['bad_static'] = [1, 2]
    with pytest.raises(TaskConfigError, match='标量'):
        write_measurements(tmp_path, data)


def test_table_rejects_synthetic_ranges_and_none_is_not_a_file_provider(tmp_path):
    with pytest.raises(TaskConfigError, match='ranges'):
        write_measurements(tmp_path, valid_measurements(), provider='table')
    with pytest.raises(TaskConfigError, match='provider'):
        write_measurements(tmp_path, valid_measurements(), provider='none')
```

- [x] **Step 3: Verify RED**

Run both new test files with `PYTHONPATH=src/big_ros2_core`; expected collection failure because `task_config.py` does not exist.

### Task 2: Implement task and measurement loaders

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/task_config.py`

- [x] **Step 1: Write the complete implementation**

### src/big_ros2_core/big_ros2_core/task_config.py
```python
from dataclasses import dataclass
from dataclasses import fields
import json
import re

from ._validation import (
    read_yaml,
    require_int,
    require_keys,
    require_mapping,
    require_number,
    require_string,
)
from .errors import ConfigError


class TaskConfigError(ConfigError):
    pass


_NAME = re.compile(r'^[A-Za-z0-9_-]+$')
_ACTIONS = ('check_conditions', 'capture')
_CONDITIONS = ('motion_stable', 'image_fresh', 'illumination_range')


@dataclass(frozen=True)
class Waypoint:
    name: str
    device: str
    x: float
    y: float
    yaw: float
    actions: tuple[str, ...]


@dataclass(frozen=True)
class RetryPolicy:
    max_retries: int = 1
    server_wait_timeout_s: float = 30.0
    navigation_timeout_s: float = 120.0


@dataclass(frozen=True)
class CapturePolicy:
    settle_timeout_s: float = 8.0
    image_timeout_s: float = 5.0
    stable_linear_speed_mps: float = 0.03
    stable_angular_speed_rps: float = 0.05
    conditions: tuple[str, ...] = _CONDITIONS
    illumination_min: float = 100.0
    illumination_max: float = 1200.0
    exposure_gain_min: float = 0.25
    exposure_gain_max: float = 4.0
    exposure_gain_step: float = 0.5


@dataclass(frozen=True)
class ChargingPolicy:
    duration_s: float = 10.0
    initial_percent: float = 35.0


@dataclass(frozen=True)
class LowBatteryPolicy:
    after_waypoint: str
    battery_percent: float
    threshold_percent: float


@dataclass(frozen=True)
class Policy:
    retry: RetryPolicy
    capture: CapturePolicy
    charging: ChargingPolicy
    low_battery: LowBatteryPolicy | None


@dataclass(frozen=True)
class TaskConfig:
    name: str
    frame_id: str
    waypoints: tuple[Waypoint, ...]
    charging_point: Waypoint | None
    policy: Policy


def _names(dataclass_type):
    return tuple(item.name for item in fields(dataclass_type))


def _percent(value, label):
    value = require_number(value, label)
    if not 0.0 <= value <= 100.0:
        raise ValueError(f'{label} 必须在 0 到 100 之间')
    return value


def _pose(value, label):
    value = require_mapping(value, f'{label}.pose', ('x', 'y', 'yaw'))
    require_keys(value, f'{label}.pose', ('x', 'y', 'yaw'))
    return {
        key: require_number(value[key], f'{label}.pose.{key}')
        for key in ('x', 'y', 'yaw')
    }


def _waypoint(value, label, seen, charging=False):
    allowed = ('name', 'pose') if charging else ('name', 'device', 'pose', 'actions')
    value = require_mapping(value, label, allowed)
    require_keys(value, label, ('name', 'pose'))
    name = require_string(value['name'], f'{label}.name')
    if not _NAME.fullmatch(name):
        raise ValueError(f'{label}.name 只能包含字母、数字、下划线和短横线')
    if name in seen:
        raise ValueError(f'点位 name 重复: {name}')
    seen.add(name)
    pose = _pose(value['pose'], label)
    if charging:
        actions = ()
        device = ''
    else:
        device = require_string(
            value.get('device', ''), f'{label}.device', nonempty=False)
        if 'actions' not in value:
            actions = _ACTIONS
        else:
            raw_actions = value['actions']
            if not isinstance(raw_actions, list):
                raise ValueError(f'{label}.actions 必须是列表，不能是 null')
            if any(item not in _ACTIONS for item in raw_actions):
                raise ValueError(f'{label}.actions 含未知 action')
            if len(set(raw_actions)) != len(raw_actions):
                raise ValueError(f'{label}.actions 不允许重复')
            actions = tuple(item for item in _ACTIONS if item in raw_actions)
    return Waypoint(name=name, device=device, **pose, actions=actions)


def _retry(raw):
    defaults = RetryPolicy()
    raw = require_mapping(raw, 'policy.retry', _names(RetryPolicy))
    return RetryPolicy(
        max_retries=require_int(
            raw.get('max_retries', defaults.max_retries), 'policy.retry.max_retries'),
        server_wait_timeout_s=require_number(
            raw.get('server_wait_timeout_s', defaults.server_wait_timeout_s),
            'policy.retry.server_wait_timeout_s', positive=True),
        navigation_timeout_s=require_number(
            raw.get('navigation_timeout_s', defaults.navigation_timeout_s),
            'policy.retry.navigation_timeout_s', positive=True),
    )


def _capture(raw):
    defaults = CapturePolicy()
    raw = require_mapping(raw, 'policy.capture', _names(CapturePolicy))
    values = {}
    positive = ('settle_timeout_s', 'image_timeout_s', 'exposure_gain_min',
                'exposure_gain_max', 'exposure_gain_step')
    nonnegative = ('stable_linear_speed_mps', 'stable_angular_speed_rps')
    for key in positive:
        values[key] = require_number(
            raw.get(key, getattr(defaults, key)), f'policy.capture.{key}', positive=True)
    for key in nonnegative:
        values[key] = require_number(
            raw.get(key, getattr(defaults, key)), f'policy.capture.{key}', minimum=0.0)
    conditions = raw.get('conditions', list(defaults.conditions))
    if not isinstance(conditions, list) or not conditions:
        raise ValueError('policy.capture.conditions 必须是非空列表')
    if any(item not in _CONDITIONS for item in conditions):
        raise ValueError('policy.capture.conditions 含未知 condition')
    if len(set(conditions)) != len(conditions):
        raise ValueError('policy.capture.conditions 不允许重复')
    values['conditions'] = tuple(item for item in _CONDITIONS if item in conditions)
    values['illumination_min'] = require_number(
        raw.get('illumination_min', defaults.illumination_min),
        'policy.capture.illumination_min', minimum=0.0)
    values['illumination_max'] = require_number(
        raw.get('illumination_max', defaults.illumination_max),
        'policy.capture.illumination_max')
    if values['illumination_min'] >= values['illumination_max']:
        raise ValueError('illumination_min 必须小于 illumination_max')
    if values['exposure_gain_min'] > values['exposure_gain_max']:
        raise ValueError('exposure_gain_min 不能大于 exposure_gain_max')
    return CapturePolicy(**values)


def _charging(raw):
    defaults = ChargingPolicy()
    raw = require_mapping(raw, 'policy.charging', _names(ChargingPolicy))
    return ChargingPolicy(
        duration_s=require_number(
            raw.get('duration_s', defaults.duration_s),
            'policy.charging.duration_s', positive=True),
        initial_percent=_percent(
            raw.get('initial_percent', defaults.initial_percent),
            'policy.charging.initial_percent'),
    )


def _low_battery(raw, waypoints, charging_point):
    if raw is None:
        return None
    raw = require_mapping(raw, 'policy.low_battery', _names(LowBatteryPolicy))
    require_keys(raw, 'policy.low_battery', _names(LowBatteryPolicy))
    after = require_string(
        raw['after_waypoint'], 'policy.low_battery.after_waypoint')
    names = tuple(item.name for item in waypoints)
    if after not in names:
        raise ValueError('policy.low_battery.after_waypoint 不在 waypoints 中')
    if after == names[-1]:
        raise ValueError('policy.low_battery.after_waypoint 不能是最后一个点')
    battery = _percent(
        raw['battery_percent'], 'policy.low_battery.battery_percent')
    threshold = _percent(
        raw['threshold_percent'], 'policy.low_battery.threshold_percent')
    if battery >= threshold:
        raise ValueError('battery_percent 必须小于 threshold_percent')
    if charging_point is None:
        raise ValueError('配置 low_battery 必须提供 charging_point')
    return LowBatteryPolicy(after, battery, threshold)


def _parse_task(raw):
    require_mapping(raw, 'task', _names(TaskConfig))
    require_keys(raw, 'task', ('name', 'frame_id', 'waypoints'))
    raw_waypoints = raw['waypoints']
    if not isinstance(raw_waypoints, list) or not raw_waypoints:
        raise ValueError('waypoints 必须是非空列表')
    seen = set()
    waypoints = tuple(
        _waypoint(item, f'waypoints[{index}]', seen)
        for index, item in enumerate(raw_waypoints)
    )
    charging_point = (
        _waypoint(raw['charging_point'], 'charging_point', seen, charging=True)
        if 'charging_point' in raw else None)
    policy = require_mapping(
        raw.get('policy', {}), 'policy', _names(Policy))
    low_battery = _low_battery(
        policy.get('low_battery'), waypoints, charging_point)
    return TaskConfig(
        name=require_string(raw['name'], 'task.name'),
        frame_id=require_string(raw['frame_id'], 'task.frame_id'),
        waypoints=waypoints,
        charging_point=charging_point,
        policy=Policy(
            retry=_retry(policy.get('retry', {})),
            capture=_capture(policy.get('capture', {})),
            charging=_charging(policy.get('charging', {})),
            low_battery=low_battery,
        ),
    )


def load_task_config(path):
    try:
        return _parse_task(read_yaml(path, 'task.yaml '))
    except ValueError as exc:
        raise TaskConfigError(str(exc)) from exc


def _validate_static_fields(entry, label):
    static = {key: value for key, value in entry.items() if key != 'ranges'}
    for key, value in static.items():
        if not isinstance(key, str) or not key:
            raise ValueError(f'{label} 静态字段名必须是非空字符串')
        if key in ('simulated', 'ranges'):
            raise ValueError(f'{label}.{key} 是保留字段，不能冲突')
        if key == 'illumination_lux':
            require_number(value, f'{label}.illumination_lux')
            continue
        try:
            json.dumps(value, allow_nan=False)
        except (TypeError, ValueError) as exc:
            raise ValueError(f'{label}.{key} 必须是 JSON 标量') from exc
        if isinstance(value, (dict, list, tuple)):
            raise ValueError(f'{label}.{key} 必须是 JSON 标量')
    return static


def _validate_ranges(value, static, label):
    value = require_mapping(value, f'{label}.ranges', None)
    validated = {}
    for key, item in value.items():
        if not isinstance(key, str) or not key or key in ('simulated', 'ranges'):
            raise ValueError(f'{label}.ranges 含非法或保留字段名')
        if key in static:
            raise ValueError(f'{label}.{key} 静态字段与 ranges 冲突')
        item = require_mapping(item, f'{label}.ranges.{key}', ('min', 'max', 'digits'))
        require_keys(item, f'{label}.ranges.{key}', ('min', 'max', 'digits'))
        minimum = require_number(item['min'], f'{label}.ranges.{key}.min')
        maximum = require_number(item['max'], f'{label}.ranges.{key}.max')
        if minimum > maximum:
            raise ValueError(f'{label}.ranges.{key}.min 不能大于 max')
        digits = require_int(item['digits'], f'{label}.ranges.{key}.digits')
        validated[key] = {'min': minimum, 'max': maximum, 'digits': digits}
    return validated


def load_measurements(path, task, provider):
    try:
        if provider not in ('table', 'synthetic'):
            raise ValueError(f'measurements 文件不支持 provider={provider}')
        raw = read_yaml(path, 'measurements.yaml ')
        missing = [item.name for item in task.waypoints if item.name not in raw]
        if missing:
            raise ValueError(f'measurements.yaml 必须覆盖全部点位，缺少: {missing}')
        result = {}
        for name, item in raw.items():
            label = f'measurements.{name}'
            item = require_mapping(item, label, None)
            static = _validate_static_fields(item, label)
            if provider == 'table' and 'ranges' in item:
                raise ValueError(f'{label}.ranges 仅 synthetic provider 可用')
            result[name] = dict(item)
            if 'illumination_lux' in result[name]:
                result[name]['illumination_lux'] = float(item['illumination_lux'])
            if provider == 'synthetic':
                result[name]['ranges'] = _validate_ranges(
                    item.get('ranges', {}), static, label)
        return result
    except ValueError as exc:
        raise TaskConfigError(str(exc)) from exc
```

- [x] **Step 2: Run both test files and verify GREEN**

Expected: all task and measurement tests pass.

### Task 3: Regression verification

- [x] **Step 1: Run all core tests from source and colcon**

Use the same source pytest and `colcon build/test --packages-select big_ros2_core` commands from M1b. Expected: zero errors/failures and `task_config.py` below 500 lines.

- [x] **Step 2: Check scope boundaries**

Verify no `rclpy`, ROS message, concrete adapter, or site identifier occurs in the new production module. Do not commit unless explicitly requested.
