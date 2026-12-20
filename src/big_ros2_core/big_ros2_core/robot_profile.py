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
