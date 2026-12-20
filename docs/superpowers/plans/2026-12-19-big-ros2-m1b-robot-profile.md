# big-ros2 M1b Robot Profile Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Implement the complete ROS-independent RobotProfile schema, provider constraints, and capability gate.

**Architecture:** Frozen dataclasses represent the parsed profile. Shared primitive validators provide consistent type checks; the public loader wraps all expected validation failures in `ProfileConfigError` with field-specific messages.

**Tech Stack:** Python 3.11, dataclasses, PyYAML, pytest.

---

### Task 1: Add failing RobotProfile contract tests

**Files:**
- Create: `src/big_ros2_core/test/test_robot_profile.py`

- [x] **Step 1: Write the complete profile tests**

### src/big_ros2_core/test/test_robot_profile.py
```python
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
```

- [x] **Step 2: Verify RED**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
PYTHONPATH=src/big_ros2_core python3 -m pytest src/big_ros2_core/test/test_robot_profile.py -q -p no:cacheprovider
```

Expected: collection fails with `ModuleNotFoundError: big_ros2_core.robot_profile`.

### Task 2: Implement RobotProfile

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/robot_profile.py`

- [x] **Step 1: Write the complete implementation**

### src/big_ros2_core/big_ros2_core/robot_profile.py
```python
from dataclasses import dataclass, fields

from ._validation import (
    read_yaml,
    require_bool,
    require_int,
    require_keys,
    require_mapping,
    require_number,
    require_string,
)
from .errors import ConfigError
from .providers import require_provider


class ProfileConfigError(ConfigError):
    pass


@dataclass(frozen=True)
class ProviderSelection:
    capture: str
    measurements: str
    battery: str
    charging: str


@dataclass(frozen=True)
class RuntimeConfig:
    adapter: str
    providers: ProviderSelection


@dataclass(frozen=True)
class Frames:
    map: str
    odom: str
    base: str
    scan: str
    camera: str


@dataclass(frozen=True)
class Topics:
    scan: str
    odom: str
    joints: str
    camera: str
    clock: str
    cmd_vel: str
    cmd_vel_type: str
    battery: str


@dataclass(frozen=True)
class Sensors:
    require_clock: bool = True
    clock_min_rate_hz: float = 5.0
    scan_min_rate_hz: float = 5.0
    scan_min_valid_ratio: float = 0.3
    scan_expected_points: int = 0
    odom_min_rate_hz: float = 10.0
    joints_min_rate_hz: float = 5.0
    joints_expected_count: int = 0
    camera_min_rate_hz: float = 1.0
    camera_encoding: str = 'rgb8'
    map_resolution: float = 0.05
    battery_timeout_s: float = 5.0


@dataclass(frozen=True)
class LidarConfig:
    range_min: float
    range_max: float


@dataclass(frozen=True)
class MotionConfig:
    robot_radius: float
    max_linear_speed_mps: float
    max_angular_speed_rps: float


@dataclass(frozen=True)
class Nav2Config:
    distro: str
    lifecycle_nodes: tuple[str, ...]


@dataclass(frozen=True)
class Capabilities:
    mapping: bool
    navigation: bool
    patrol: bool
    safety: bool


@dataclass(frozen=True)
class RobotProfile:
    name: str
    mode: str
    runtime: RuntimeConfig
    frames: Frames
    topics: Topics
    sensors: Sensors
    lidar: LidarConfig
    motion: MotionConfig
    nav2: Nav2Config
    capabilities: Capabilities

    @property
    def use_sim_time(self):
        return self.mode == 'sim'

    def supports(self, capability):
        if capability not in {item.name for item in fields(self.capabilities)}:
            raise ProfileConfigError(f'未知 capability: {capability}')
        return getattr(self.capabilities, capability)

    def require(self, capability):
        if not self.supports(capability):
            raise ProfileConfigError(
                f'profile {self.name} 未启用 capability: {capability}')


def _names(dataclass_type):
    return tuple(item.name for item in fields(dataclass_type))


def _section(raw, name, dataclass_type, nested_required=True):
    section = require_mapping(raw[name], name, _names(dataclass_type))
    if nested_required:
        require_keys(section, name, _names(dataclass_type))
    return section


def _parse_runtime(raw):
    section = _section(raw, 'runtime', RuntimeConfig)
    provider_data = require_mapping(
        section['providers'], 'runtime.providers', _names(ProviderSelection))
    require_keys(provider_data, 'runtime.providers', _names(ProviderSelection))
    providers = ProviderSelection(**{
        kind: require_provider(kind, require_string(
            provider_data[kind], f'runtime.providers.{kind}'))
        for kind in _names(ProviderSelection)
    })
    return RuntimeConfig(
        adapter=require_string(section['adapter'], 'runtime.adapter'),
        providers=providers,
    )


def _parse_frames(raw):
    section = _section(raw, 'frames', Frames)
    return Frames(**{
        key: require_string(section[key], f'frames.{key}')
        for key in _names(Frames)
    })


def _parse_topics(raw):
    section = _section(raw, 'topics', Topics)
    values = {}
    for key in _names(Topics):
        values[key] = require_string(
            section[key], f'topics.{key}',
            nonempty=key not in ('joints', 'camera', 'battery'),
        )
    return Topics(**values)


def _parse_sensors(raw):
    section = _section(raw, 'sensors', Sensors, nested_required=False)
    defaults = Sensors()
    values = {}
    positive = (
        'clock_min_rate_hz', 'scan_min_rate_hz', 'odom_min_rate_hz',
        'joints_min_rate_hz', 'camera_min_rate_hz', 'map_resolution',
        'battery_timeout_s',
    )
    for key in _names(Sensors):
        value = section.get(key, getattr(defaults, key))
        label = f'sensors.{key}'
        if key == 'require_clock':
            values[key] = require_bool(value, label)
        elif key in ('scan_expected_points', 'joints_expected_count'):
            values[key] = require_int(value, label)
        elif key == 'camera_encoding':
            values[key] = require_string(value, label, nonempty=False)
        elif key == 'scan_min_valid_ratio':
            values[key] = require_number(value, label, minimum=0.0)
            if values[key] > 1.0:
                raise ValueError(f'{label} 必须在 0 到 1 之间')
        elif key in positive:
            values[key] = require_number(value, label, positive=True)
    return Sensors(**values)


def _parse_lidar(raw):
    section = _section(raw, 'lidar', LidarConfig)
    return LidarConfig(
        range_min=require_number(
            section['range_min'], 'lidar.range_min', minimum=0.0),
        range_max=require_number(
            section['range_max'], 'lidar.range_max', positive=True),
    )


def _parse_motion(raw):
    section = _section(raw, 'motion', MotionConfig)
    return MotionConfig(**{
        key: require_number(section[key], f'motion.{key}', positive=True)
        for key in _names(MotionConfig)
    })


def _parse_nav2(raw):
    section = _section(raw, 'nav2', Nav2Config)
    distro = require_string(section['distro'], 'nav2.distro')
    nodes = section['lifecycle_nodes']
    if not isinstance(nodes, list) or not nodes:
        raise ValueError('nav2.lifecycle_nodes 必须是非空列表')
    nodes = tuple(
        require_string(node, 'nav2.lifecycle_nodes') for node in nodes)
    if len(set(nodes)) != len(nodes):
        raise ValueError('nav2.lifecycle_nodes 不能有重复项')
    return Nav2Config(distro=distro, lifecycle_nodes=nodes)


def _parse_capabilities(raw):
    section = _section(raw, 'capabilities', Capabilities)
    return Capabilities(**{
        key: require_bool(section[key], f'capabilities.{key}')
        for key in _names(Capabilities)
    })


def _parse_profile(raw):
    require_mapping(raw, 'RobotProfile', _names(RobotProfile))
    require_keys(raw, 'RobotProfile', _names(RobotProfile))
    profile = RobotProfile(
        name=require_string(raw['name'], 'name'),
        mode=require_string(raw['mode'], 'mode'),
        runtime=_parse_runtime(raw),
        frames=_parse_frames(raw),
        topics=_parse_topics(raw),
        sensors=_parse_sensors(raw),
        lidar=_parse_lidar(raw),
        motion=_parse_motion(raw),
        nav2=_parse_nav2(raw),
        capabilities=_parse_capabilities(raw),
    )
    return _validate(profile)


def _validate(profile):
    if profile.mode not in ('sim', 'real'):
        raise ValueError('mode 必须是 sim 或 real')
    if profile.nav2.distro not in ('jazzy', 'humble'):
        raise ValueError('nav2.distro 必须是 jazzy 或 humble')
    if profile.lidar.range_max <= profile.lidar.range_min:
        raise ValueError('lidar.range_max 必须大于 lidar.range_min')
    if profile.topics.cmd_vel_type not in ('Twist', 'TwistStamped'):
        raise ValueError('topics.cmd_vel_type 必须是 Twist 或 TwistStamped')
    if (profile.topics.cmd_vel_type == 'TwistStamped'
            and profile.nav2.distro != 'jazzy'):
        raise ValueError('TwistStamped 仅支持 nav2.distro=jazzy')
    providers = profile.runtime.providers
    if providers.charging == 'docking':
        raise ValueError('runtime.providers.charging=docking 尚未实现')
    if providers.capture == 'camera_topic' and not profile.topics.camera:
        raise ValueError('capture=camera_topic 要求 topics.camera 非空')
    if providers.battery == 'battery_topic' and not profile.topics.battery:
        raise ValueError('battery=battery_topic 要求 topics.battery 非空')
    if profile.mode == 'real':
        forbidden = (
            providers.battery == 'scripted',
            providers.charging == 'timed',
            providers.measurements == 'synthetic',
        )
        if any(forbidden):
            raise ValueError('实机 mode 禁止 scripted/timed/synthetic provider')
    return profile


def load_robot_profile(path):
    try:
        return _parse_profile(read_yaml(path, 'RobotProfile '))
    except ValueError as exc:
        raise ProfileConfigError(str(exc)) from exc
```

- [x] **Step 2: Run RobotProfile tests and verify GREEN**

Run the Task 1 pytest command. Expected: all profile tests pass.

### Task 3: Regression verification

- [x] **Step 1: Run all core tests**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
PYTHONPATH=src/big_ros2_core python3 -m pytest src/big_ros2_core/test -q -p no:cacheprovider
```

Expected: all primitive, import, and profile tests pass.

- [x] **Step 2: Rebuild and run colcon core tests**

Run:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2
colcon build --symlink-install --packages-select big_ros2_core
source install/setup.zsh
colcon test --packages-select big_ros2_core
colcon test-result --verbose
```

Expected: zero errors/failures. Check that `robot_profile.py` remains below 500 lines and has no ROS or concrete robot import.
