# big-ros2 M1e Resolved Site Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Implement two-level site loading with complete adapter, SLAM, task/provider, teleop, and dock consistency validation.

**Architecture:** `SiteConfig` validates the site YAML shape; `ResolvedSite` resolves all assets and owns `require_task`/`require_map_file`. All cross-file invariants run once in `load_site_and_profile`, with task-independent mapping startup supported when `task_config` is omitted.

**Tech Stack:** Python 3.11, dataclasses, PyYAML, pytest, existing core primitives.

---

### Task 1: Write failing ResolvedSite tests

**Files:**
- Create: `src/big_ros2_core/test/test_site_config.py`

- [x] **Step 1: Add the generic site fixture and behavior tests**

### src/big_ros2_core/test/test_site_config.py
```python
import copy

import pytest
import yaml

from big_ros2_core.adapters import RobotAdapterSpec
from big_ros2_core.errors import SiteConfigError
from big_ros2_core.site_config import load_site_and_profile


def profile_data():
    return {
        'name': 'generic', 'mode': 'sim',
        'runtime': {'adapter': 'generic', 'providers': {
            'capture': 'camera_topic', 'measurements': 'synthetic',
            'battery': 'scripted', 'charging': 'timed'}},
        'frames': {'map': 'map', 'odom': 'odom', 'base': 'base',
                   'scan': 'scan', 'camera': 'camera'},
        'topics': {'scan': '/scan', 'odom': '/odom', 'joints': '',
                   'camera': '/image', 'clock': '/clock', 'cmd_vel': '/cmd_vel',
                   'cmd_vel_type': 'Twist', 'battery': ''},
        'sensors': {'map_resolution': 0.05},
        'lidar': {'range_min': 0.1, 'range_max': 10},
        'motion': {'robot_radius': 0.3, 'max_linear_speed_mps': 0.5,
                   'max_angular_speed_rps': 1.0},
        'nav2': {'distro': 'jazzy', 'lifecycle_nodes': ['amcl']},
        'capabilities': {'mapping': True, 'navigation': True,
                         'patrol': True, 'safety': False},
    }


def task_data():
    return {
        'name': 'task', 'frame_id': 'map',
        'waypoints': [
            {'name': 'a', 'pose': {'x': 1, 'y': 1, 'yaw': 0}},
            {'name': 'b', 'pose': {'x': 2, 'y': 2, 'yaw': 0}},
        ],
        'charging_point': {'name': 'dock', 'pose': {'x': 0, 'y': 0, 'yaw': 0}},
        'policy': {'low_battery': {
            'after_waypoint': 'a', 'battery_percent': 15, 'threshold_percent': 20}},
    }


def write_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data), encoding='utf-8')


def make_site(tmp_path, with_task=False):
    site_dir = tmp_path / 'site'
    write_yaml(site_dir / 'profile.yaml', profile_data())
    write_yaml(site_dir / 'dock.yaml', {'x': 0, 'y': 0, 'yaw': 0})
    write_yaml(site_dir / 'slam.yaml', {'slam_toolbox': {'ros__parameters': {
        'map_frame': 'map', 'odom_frame': 'odom', 'base_frame': 'base',
        'scan_topic': '/scan', 'resolution': 0.05}}})
    write_yaml(site_dir / 'world.sdf', {})
    site = {
        'name': 'generic_site', 'mode': 'sim', 'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml', 'dock_yaml': 'dock.yaml',
        'slam_params': 'slam.yaml', 'world': 'world.sdf',
    }
    if with_task:
        write_yaml(site_dir / 'task.yaml', task_data())
        write_yaml(site_dir / 'measurements.yaml', {
            'a': {'illumination_lux': 300, 'ranges': {}},
            'b': {'illumination_lux': 400, 'ranges': {}},
        })
        site['task_config'] = 'task.yaml'
        site['measurements'] = 'measurements.yaml'
    write_yaml(site_dir / 'site.yaml', site)
    return site_dir / 'site.yaml'


def adapter(mode='sim', supports_world=True):
    return RobotAdapterSpec(
        id='generic', mode=mode, launch_package='generic',
        launch_file='launch.py', supports_world=supports_world)


def load(tmp_path, monkeypatch, with_task=False, spec=None):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda adapter_id: spec or adapter())
    return load_site_and_profile(str(make_site(tmp_path, with_task)), tmp_path, {})


def test_mapping_site_loads_without_task_or_map(tmp_path, monkeypatch):
    site = load(tmp_path, monkeypatch)
    assert site.task is None and site.task_yaml is None
    assert site.map_name == 'map'
    assert not site.map_yaml.exists()
    with pytest.raises(SiteConfigError, match='task_config'):
        site.require_task()
    with pytest.raises(SiteConfigError, match='正式地图'):
        site.require_map_file()
    site.map_yaml.parent.mkdir()
    site.map_yaml.write_text('image: map.pgm\n', encoding='utf-8')
    assert site.require_map_file() == site.map_yaml


def test_complete_site_loads_task_and_measurements(tmp_path, monkeypatch):
    site = load(tmp_path, monkeypatch, with_task=True)
    assert site.require_task().name == 'task'
    assert site.measurements.is_file()
    assert site.dock.x == 0.0
    assert site.adapter_args == {}
    assert site.rviz.mapping is None


def test_adapter_mode_world_slam_and_task_frame_are_cross_checked(tmp_path, monkeypatch):
    with pytest.raises(SiteConfigError, match='mode'):
        load(tmp_path, monkeypatch, spec=adapter(mode='real'))
    with pytest.raises(SiteConfigError, match='world'):
        load(tmp_path / 'world', monkeypatch, spec=adapter(supports_world=False))
    site_path = make_site(tmp_path / 'slam')
    data = yaml.safe_load((site_path.parent / 'slam.yaml').read_text())
    data['slam_toolbox']['ros__parameters']['scan_topic'] = '/wrong'
    write_yaml(site_path.parent / 'slam.yaml', data)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='scan_topic'):
        load_site_and_profile(str(site_path), tmp_path, {})
    site_path = make_site(tmp_path / 'frame', with_task=True)
    data = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    data['frame_id'] = 'other'
    write_yaml(site_path.parent / 'task.yaml', data)
    with pytest.raises(SiteConfigError, match='frame_id'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_map_must_be_direct_child_of_site_map(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    data = yaml.safe_load(site_path.read_text())
    data['map_yaml'] = 'map/nested/map.yaml'
    write_yaml(site_path, data)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='map/'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_real_site_must_not_declare_world(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['mode'] = 'real'
    profile['runtime']['providers'] = {
        'capture': 'camera_topic', 'measurements': 'none',
        'battery': 'none', 'charging': 'manual'}
    write_yaml(site_path.parent / 'profile.yaml', profile)
    site = yaml.safe_load(site_path.read_text())
    site['mode'] = 'real'
    write_yaml(site_path, site)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter('real'))
    with pytest.raises(SiteConfigError, match='world'):
        load_site_and_profile(str(site_path), tmp_path, {})
    del site['world']
    write_yaml(site_path, site)
    assert load_site_and_profile(str(site_path), tmp_path, {}).world is None


def test_teleop_defaults_are_capped_and_explicit_values_checked(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['motion']['max_linear_speed_mps'] = 0.1
    profile['motion']['max_angular_speed_rps'] = 0.2
    write_yaml(site_path.parent / 'profile.yaml', profile)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    loaded = load_site_and_profile(str(site_path), tmp_path, {})
    assert loaded.teleop.linear_speed == 0.1
    assert loaded.teleop.angular_speed == 0.2
    site = yaml.safe_load(site_path.read_text())
    site['teleop'] = {'linear_speed': 0.3}
    write_yaml(site_path, site)
    with pytest.raises(SiteConfigError, match='linear_speed'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_adapter_args_require_identifier_keys_and_string_values(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    site = yaml.safe_load(site_path.read_text())
    site['adapter_args'] = {'valid': '1', 'not-valid': 'x'}
    write_yaml(site_path, site)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='adapter_args'):
        load_site_and_profile(str(site_path), tmp_path, {})
    site['adapter_args'] = {'valid': 1}
    write_yaml(site_path, site)
    with pytest.raises(SiteConfigError, match='字符串'):
        load_site_and_profile(str(site_path), tmp_path, {})


@pytest.mark.parametrize(('provider_kind', 'provider', 'reason'), [
    ('capture', 'none', 'capture'),
    ('battery', 'none', 'low_battery'),
])
def test_invalid_provider_task_combinations_fail_at_load(
        tmp_path, monkeypatch, provider_kind, provider, reason):
    site_path = make_site(tmp_path, with_task=True)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['runtime']['providers'][provider_kind] = provider
    write_yaml(site_path.parent / 'profile.yaml', profile)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match=reason):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_scripted_battery_requires_low_battery(tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    del task['policy']['low_battery']
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='scripted'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_capture_none_allows_explicit_non_capture_actions_and_subset_conditions(
        tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['runtime']['providers'].update(capture='none', battery='none')
    write_yaml(site_path.parent / 'profile.yaml', profile)
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    for waypoint in task['waypoints']:
        waypoint['actions'] = ['check_conditions']
    task['policy'].setdefault('capture', {})['conditions'] = [
        'motion_stable', 'illumination_range']
    del task['policy']['low_battery']
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    assert load_site_and_profile(str(site_path), tmp_path, {}).task is not None


def test_illumination_condition_requires_measurement_value(tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    measurements = yaml.safe_load((site_path.parent / 'measurements.yaml').read_text())
    del measurements['a']['illumination_lux']
    write_yaml(site_path.parent / 'measurements.yaml', measurements)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='illumination_lux'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_charging_point_must_match_dock(tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    task['charging_point']['pose']['x'] = 0.1
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='dock'):
        load_site_and_profile(str(site_path), tmp_path, {})
```

- [x] **Step 2: Verify RED**

Run with source `PYTHONPATH`; expected collection failure because `site_config.py` does not exist.

### Task 2: Implement SiteConfig and ResolvedSite

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/site_config.py`

- [x] **Step 1: Write the complete implementation**

### src/big_ros2_core/big_ros2_core/site_config.py
```python
from dataclasses import dataclass
from dataclasses import fields
import math
from pathlib import Path
import re

from ._validation import (
    read_yaml,
    require_bool,
    require_keys,
    require_mapping,
    require_number,
    require_string,
)
from .adapters import resolve_adapter
from .dock_pose import load_dock_pose
from .errors import ConfigError, SiteConfigError
from .paths import resolve_asset, resolve_site, resolve_workspace_root
from .robot_profile import load_robot_profile
from .task_config import load_measurements, load_task_config


_ADAPTER_ARG = re.compile(r'^[A-Za-z_][A-Za-z0-9_]*$')


@dataclass(frozen=True)
class SiteConfig:
    name: str
    mode: str
    robot_profile: str
    map_yaml: str
    dock_yaml: str
    slam_params: str
    task_config: str = ''
    measurements: str = ''
    world: str = ''
    nav2_overrides: str = ''
    auto_route: str = ''
    inner_route: str = ''
    rviz: dict | None = None
    teleop: dict | None = None
    adapter_args: dict | None = None
    runtime_env: str = ''
    runtime_pattern: str = ''


@dataclass(frozen=True)
class TeleopConfig:
    linear_speed: float
    angular_speed: float
    key_timeout: float
    publish_rate: float


@dataclass(frozen=True)
class RVizConfig:
    mapping: Path | None
    patrol: Path | None


@dataclass(frozen=True)
class ResolvedSite:
    site_path: Path
    site_dir: Path
    site_name: str
    profile_path: Path
    profile: object
    map_yaml: Path
    map_name: str
    dock_yaml: Path
    dock: object
    task_yaml: Path | None
    task: object | None
    measurements: Path | None
    slam_params: Path
    world: Path | None
    nav2_overrides: Path | None
    auto_route: Path | None
    inner_route: Path | None
    rviz: RVizConfig
    teleop: TeleopConfig
    adapter_args: dict
    runtime_env: Path | None
    runtime_pattern: str

    def require_task(self):
        if self.task is None:
            raise SiteConfigError(
                'site 未配置 task_config：先完成建图并测绘点位')
        return self.task

    def require_map_file(self):
        if not self.map_yaml.is_file():
            raise SiteConfigError('正式地图不存在：先建图并 --promote')
        return self.map_yaml


def _parse_site(raw):
    require_mapping(raw, 'site', _names(SiteConfig))
    require_keys(raw, 'site', (
        'name', 'mode', 'robot_profile', 'map_yaml', 'dock_yaml', 'slam_params'))
    values = {}
    for key in _names(SiteConfig):
        if key in ('rviz', 'teleop', 'adapter_args'):
            continue
        default = '' if key not in ('name', 'mode', 'robot_profile', 'map_yaml',
                                    'dock_yaml', 'slam_params') else None
        values[key] = require_string(
            raw.get(key, default), f'site.{key}',
            nonempty=key in ('name', 'mode', 'robot_profile', 'map_yaml',
                             'dock_yaml', 'slam_params'))
    if values['mode'] not in ('sim', 'real'):
        raise ValueError('site.mode 必须是 sim 或 real')
    for key in ('rviz', 'teleop', 'adapter_args'):
        if key in raw and not isinstance(raw[key], dict):
            raise ValueError(f'site.{key} 必须是映射')
        values[key] = raw.get(key)
    return SiteConfig(**values)


def _names(dataclass_type):
    return tuple(item.name for item in fields(dataclass_type))


def load_site_config(path):
    try:
        return _parse_site(read_yaml(path, 'site.yaml '))
    except ValueError as exc:
        raise SiteConfigError(str(exc)) from exc


def _optional_asset(ref, site_dir, workspace, env):
    if not ref:
        return None
    return resolve_asset(
        ref, site_dir, workspace_root=workspace, env=env)


def _teleop(raw, profile):
    defaults = {
        'linear_speed': min(0.25, profile.motion.max_linear_speed_mps),
        'angular_speed': min(0.8, profile.motion.max_angular_speed_rps),
        'key_timeout': 0.6,
        'publish_rate': 10.0,
    }
    raw = require_mapping(raw or {}, 'site.teleop', tuple(defaults))
    values = {
        key: require_number(raw.get(key, default), f'site.teleop.{key}', positive=True)
        for key, default in defaults.items()
    }
    if values['linear_speed'] > profile.motion.max_linear_speed_mps:
        raise ValueError('site.teleop.linear_speed 超过 profile 运动上限')
    if values['angular_speed'] > profile.motion.max_angular_speed_rps:
        raise ValueError('site.teleop.angular_speed 超过 profile 运动上限')
    return TeleopConfig(**values)


def _adapter_args(raw):
    raw = require_mapping(raw or {}, 'site.adapter_args', None)
    result = {}
    for key, value in raw.items():
        if not isinstance(key, str) or not _ADAPTER_ARG.fullmatch(key):
            raise ValueError(f'site.adapter_args key 非法: {key!r}')
        if not isinstance(value, str):
            raise ValueError(f'site.adapter_args.{key} 必须是字符串，请显式加引号')
        result[key] = value
    return result


def _validate_slam(path, profile):
    raw = read_yaml(path, 'slam_params ')
    slam = require_mapping(raw.get('slam_toolbox'), 'slam_toolbox', ('ros__parameters',))
    params = require_mapping(slam.get('ros__parameters'), 'slam_toolbox.ros__parameters', None)
    expected = {
        'map_frame': profile.frames.map,
        'odom_frame': profile.frames.odom,
        'base_frame': profile.frames.base,
        'scan_topic': profile.topics.scan,
        'resolution': profile.sensors.map_resolution,
    }
    for key, value in expected.items():
        if key not in params:
            raise ValueError(f'slam_params 缺少 {key}')
        actual = params[key]
        if key == 'resolution':
            actual = require_number(actual, 'slam_params.resolution')
            matches = math.isclose(actual, value, abs_tol=1e-9)
        else:
            matches = actual == value
        if not matches:
            raise ValueError(
                f'slam_params.{key}={actual!r} 与 profile 要求的 {value!r} 不一致')


def _validate_task(task, profile, dock):
    if task.frame_id != profile.frames.map:
        raise ValueError('task.frame_id 必须等于 profile.frames.map')
    providers = profile.runtime.providers
    conditions = task.policy.capture.conditions
    checked = [item for item in task.waypoints if 'check_conditions' in item.actions]
    captured = [item for item in task.waypoints if 'capture' in item.actions]
    if providers.capture == 'none' and captured:
        raise ValueError('capture=none 不能配置含 capture 动作的点位')
    if checked and 'image_fresh' in conditions and providers.capture != 'camera_topic':
        raise ValueError('check_conditions + image_fresh 要求 capture=camera_topic')
    if checked and 'illumination_range' in conditions:
        if providers.measurements == 'none':
            raise ValueError('illumination_range 要求 measurements provider')
    if providers.battery == 'scripted' and task.policy.low_battery is None:
        raise ValueError('battery=scripted 要求 task 配置 low_battery')
    if providers.battery == 'none' and task.policy.low_battery is not None:
        raise ValueError('battery=none 时 task 不能配置 low_battery')
    charging = task.charging_point
    if charging is not None:
        for key in ('x', 'y', 'yaw'):
            if not math.isclose(
                    getattr(charging, key), getattr(dock, key), abs_tol=1e-9):
                raise ValueError(f'charging_point 与 dock.{key} 不一致')


def _load(site_ref, workspace_root, env):
    workspace = resolve_workspace_root(workspace_root, env)
    site_path = resolve_site(site_ref, workspace, env)
    config = load_site_config(site_path)
    site_dir = site_path.parent
    profile_path = resolve_asset(
        config.robot_profile, site_dir, workspace_root=workspace, env=env)
    profile = load_robot_profile(profile_path)
    if config.mode != profile.mode:
        raise ValueError('site.mode 与 profile.mode 不一致')
    spec = resolve_adapter(profile.runtime.adapter)
    if spec.mode != profile.mode:
        raise ValueError('adapter mode 与 profile.mode 不一致')
    if profile.mode == 'sim' and not spec.supports_world:
        raise ValueError('sim adapter 必须 supports_world=True 才能接收 world')
    if profile.mode == 'sim' and not config.world:
        raise ValueError('sim site 必须配置 world')
    if profile.mode == 'real' and config.world:
        raise ValueError('real site 不能配置 world')

    map_path = Path(config.map_yaml)
    if map_path.is_absolute() or config.map_yaml.startswith('pkg://'):
        raise ValueError('site.map_yaml 必须是本 site map/ 内的相对路径')
    map_yaml = (site_dir / map_path).resolve()
    if map_yaml.parent != (site_dir / 'map').resolve():
        raise ValueError('site.map_yaml 必须直接位于本 site 的 map/ 目录')
    dock_yaml = resolve_asset(
        config.dock_yaml, site_dir, workspace_root=workspace, env=env)
    dock = load_dock_pose(dock_yaml)
    slam_params = resolve_asset(
        config.slam_params, site_dir, workspace_root=workspace, env=env)
    _validate_slam(slam_params, profile)

    task = None
    task_yaml = None
    measurements = None
    if config.task_config:
        task_yaml = resolve_asset(
            config.task_config, site_dir, workspace_root=workspace, env=env)
        task = load_task_config(task_yaml)
        _validate_task(task, profile, dock)
        if profile.runtime.providers.measurements in ('table', 'synthetic'):
            if not config.measurements:
                raise ValueError('table/synthetic measurements provider 要求 measurements.yaml')
            measurements = resolve_asset(
                config.measurements, site_dir, workspace_root=workspace, env=env)
            values = load_measurements(
                measurements, task, profile.runtime.providers.measurements)
            if 'illumination_range' in task.policy.capture.conditions:
                for waypoint in task.waypoints:
                    if ('check_conditions' in waypoint.actions
                            and 'illumination_lux' not in values[waypoint.name]):
                        raise ValueError(
                            f'点位 {waypoint.name} 缺少 illumination_lux')
    elif config.measurements:
        raise ValueError('未配置 task_config 时不能单独配置 measurements')

    rviz_raw = require_mapping(config.rviz or {}, 'site.rviz', ('mapping', 'patrol'))
    rviz = RVizConfig(**{
        key: _optional_asset(rviz_raw.get(key, ''), site_dir, workspace, env)
        for key in ('mapping', 'patrol')
    })
    return ResolvedSite(
        site_path=site_path, site_dir=site_dir, site_name=config.name,
        profile_path=profile_path, profile=profile, map_yaml=map_yaml,
        map_name=map_yaml.stem, dock_yaml=dock_yaml, dock=dock,
        task_yaml=task_yaml, task=task, measurements=measurements,
        slam_params=slam_params,
        world=_optional_asset(config.world, site_dir, workspace, env),
        nav2_overrides=_optional_asset(
            config.nav2_overrides, site_dir, workspace, env),
        auto_route=_optional_asset(config.auto_route, site_dir, workspace, env),
        inner_route=_optional_asset(config.inner_route, site_dir, workspace, env),
        rviz=rviz, teleop=_teleop(config.teleop, profile),
        adapter_args=_adapter_args(config.adapter_args),
        runtime_env=_optional_asset(config.runtime_env, site_dir, workspace, env),
        runtime_pattern=config.runtime_pattern,
    )


def load_site_and_profile(site_ref=None, workspace_root=None, env=None):
    try:
        return _load(site_ref, workspace_root, env)
    except SiteConfigError:
        raise
    except (ConfigError, ValueError) as exc:
        raise SiteConfigError(str(exc)) from exc
```

- [x] **Step 2: Run site tests**

Expected: all site tests pass without ROS or a concrete adapter.

### Task 3: Regression verification

- [x] **Step 1: Run all core source tests and colcon core tests**

Expected: zero errors/failures; `site_config.py` below 500 lines.

- [x] **Step 2: Verify cold-start and abstraction boundaries**

Run the mapping-site test individually and search core production files for concrete adapter/site identifiers. Record the isolated-install asset correction in `docs/migration.md` after tests pass.
