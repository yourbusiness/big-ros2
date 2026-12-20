from dataclasses import dataclass
from importlib import metadata
import sys

from .errors import ConfigError


ENTRY_POINT_GROUP = 'big_ros2.robot_adapters'
# 适配 launch 必须接受的标准参数（施工图 4.3）。bringup 只传 spec 声明了的，所以名字必须是封闭集合：
# 写错的名字会被静默跳过，只能在加载期拦住。
STANDARD_ARGS = ('use_sim_time', 'x_pose', 'y_pose', 'z_pose', 'yaw')


class AdapterError(ConfigError):
    pass


class AdapterLoadError(AdapterError):
    pass


class AdapterNotFoundError(AdapterError):
    pass


@dataclass(frozen=True)
class RobotAdapterSpec:
    id: str
    mode: str
    launch_package: str
    launch_file: str
    supports_world: bool = False
    supports_headless: bool = False
    standard_args: tuple[str, ...] = STANDARD_ARGS


def _entry_points():
    points = metadata.entry_points()
    if hasattr(points, 'select'):
        return tuple(points.select(group=ENTRY_POINT_GROUP))
    return tuple(points.get(ENTRY_POINT_GROUP, ()))


def _validated_spec(entry_point):
    value = entry_point.load()
    spec = value()
    if not isinstance(spec, RobotAdapterSpec):
        raise ValueError('describe() 必须返回 RobotAdapterSpec')
    if spec.id != entry_point.name:
        raise ValueError(f'spec.id={spec.id!r} 与 entry point 名不一致')
    if not spec.id or spec.mode not in ('sim', 'real'):
        raise ValueError('adapter id 必须非空且 mode 必须是 sim 或 real')
    if not spec.launch_package or not spec.launch_file:
        raise ValueError('launch_package 和 launch_file 必须非空')
    if not isinstance(spec.supports_world, bool) or not isinstance(spec.supports_headless, bool):
        raise ValueError('supports_world/supports_headless 必须是 bool')
    if (not isinstance(spec.standard_args, tuple)
            or any(not isinstance(item, str) or not item for item in spec.standard_args)):
        raise ValueError('standard_args 必须是非空字符串 tuple')
    unknown = [item for item in spec.standard_args if item not in STANDARD_ARGS]
    if unknown:
        raise ValueError(
            f'standard_args 含未知的标准参数 {unknown}；只能是 {STANDARD_ARGS} 的子集')
    return spec


def list_adapters():
    result = {}
    for entry_point in _entry_points():
        try:
            spec = _validated_spec(entry_point)
            result[spec.id] = spec
        except Exception as exc:
            print(f'adapter entry point {entry_point.name} 加载失败: {exc}', file=sys.stderr)
    return result


def resolve_adapter(adapter_id):
    matches = [item for item in _entry_points() if item.name == adapter_id]
    if not matches:
        available = ', '.join(sorted(list_adapters())) or '<none>'
        raise AdapterNotFoundError(
            f'找不到 adapter {adapter_id!r}；合法可用 id: {available}')
    if len(matches) != 1:
        raise AdapterLoadError(f'adapter {adapter_id!r} 注册了重复 entry point')
    entry_point = matches[0]
    try:
        return _validated_spec(entry_point)
    except Exception as exc:
        raise AdapterLoadError(
            f'adapter entry point {entry_point.name} 加载失败: {exc}') from exc
