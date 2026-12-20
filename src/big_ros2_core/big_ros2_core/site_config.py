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
    measurement_values: dict | None = None    # 第二级校验时解析并校验过的 measurements 数据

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
    if ref is None or ref == '':
        return None
    if not isinstance(ref, str):
        raise ValueError(f'资产路径必须是字符串: {ref!r}')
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
            matches = math.isclose(actual, value, rel_tol=0.0, abs_tol=1e-9)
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
                    getattr(charging, key), getattr(dock, key),
                    rel_tol=0.0, abs_tol=1e-9):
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
    measurement_values = None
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
            measurement_values = load_measurements(
                measurements, task, profile.runtime.providers.measurements)
            if 'illumination_range' in task.policy.capture.conditions:
                for waypoint in task.waypoints:
                    if ('check_conditions' in waypoint.actions
                            and 'illumination_lux'
                            not in measurement_values[waypoint.name]):
                        raise ValueError(
                            f'点位 {waypoint.name} 缺少 illumination_lux')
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
        measurement_values=measurement_values,
    )


def load_site_and_profile(site_ref=None, workspace_root=None, env=None):
    try:
        return _load(site_ref, workspace_root, env)
    except SiteConfigError:
        raise
    except (ConfigError, ValueError) as exc:
        raise SiteConfigError(str(exc)) from exc
