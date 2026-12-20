"""Build typed Nav2 parameter files from distro templates and site overrides."""
import copy
from pathlib import Path
import sys
import tempfile

import yaml


class ParamsError(ValueError):
    pass


def template_path(distro, source_root=None):
    filename = f'nav2_params_{distro}.yaml'
    if source_root is not None:
        candidate = Path(source_root) / 'config' / filename
    else:
        candidate = None
        try:
            from ament_index_python.packages import get_package_share_directory
            share_candidate = Path(get_package_share_directory(
                'big_ros2_navigation')) / 'config' / filename
            if share_candidate.is_file():
                candidate = share_candidate
        except (ImportError, ModuleNotFoundError):
            pass
        except Exception as exc:
            if type(exc).__name__ != 'PackageNotFoundError':
                raise
        if candidate is None:
            candidate = Path(__file__).resolve().parents[1] / 'config' / filename
    if not candidate.is_file():
        raise ParamsError(f'Nav2 {distro} 参数模板不存在: {candidate}')
    return candidate


def load_template(distro):
    data = yaml.safe_load(template_path(distro).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ParamsError(f'Nav2 {distro} 参数模板必须是映射')
    return data


def _compatible_scalar(original, replacement, label):
    if isinstance(original, bool):
        valid = isinstance(replacement, bool)
    elif isinstance(original, float):
        valid = isinstance(replacement, (int, float)) and not isinstance(replacement, bool)
        if valid:
            replacement = float(replacement)
    elif isinstance(original, int):
        valid = isinstance(replacement, int) and not isinstance(replacement, bool)
    elif isinstance(original, str):
        valid = isinstance(replacement, str)
    elif original is None:
        valid = replacement is None
    else:
        raise ParamsError(f'{label} 模板值类型不受支持: {type(original).__name__}')
    if not valid:
        raise ParamsError(
            f'{label} 覆盖类型不兼容: {type(original).__name__} -> '
            f'{type(replacement).__name__}')
    return replacement


def _merge_value(original, replacement, label):
    if isinstance(original, dict):
        if not isinstance(replacement, dict):
            raise ParamsError(f'{label} 不能把映射覆盖为非映射')
        return merge_overrides(original, replacement, _root_label=label)
    if isinstance(replacement, dict):
        raise ParamsError(f'{label} 不能把非映射覆盖为映射')
    if isinstance(original, list):
        if not isinstance(replacement, list):
            raise ParamsError(f'{label} 列表覆盖必须是列表')
        if original and not all(isinstance(item, str) for item in original):
            # 数值向量（如 max_velocity 的 x/y/yaw 分量）：每个位置含义固定，长度不能变
            if len(original) != len(replacement):
                raise ParamsError(f'{label} 列表覆盖必须保持原长度')
            return [
                _compatible_scalar(old, new, f'{label}[{index}]')
                for index, (old, new) in enumerate(zip(original, replacement))
            ]
        # 插件名、critic 名一类的字符串列表：允许增减元素，整体替换
        if any(not isinstance(item, str) for item in replacement):
            raise ParamsError(f'{label} 列表元素必须是字符串')
        return list(replacement)
    return _compatible_scalar(original, replacement, label)


def merge_overrides(template, overrides, _root_label='params'):
    if not isinstance(template, dict) or not isinstance(overrides, dict):
        raise ParamsError(f'{_root_label} 模板和 overrides 顶层必须是映射')
    result = copy.deepcopy(template)
    for key, replacement in overrides.items():
        label = f'{_root_label}.{key}'
        if key not in result:
            # 模板外的参数 Nav2 不报错也不生效，拼错的键只有这里能提醒
            print(f'警告: overrides 新增了模板里没有的键 {label}；请确认不是拼错'
                  '（模板外的参数 Nav2 不会报错）', file=sys.stderr)
            result[key] = copy.deepcopy(replacement)
        else:
            result[key] = _merge_value(result[key], replacement, label)
    return result


def _contains_leaf(data, key):
    if not isinstance(data, dict):
        return False
    return key in data or any(_contains_leaf(value, key) for value in data.values())


def _get_path(data, path):
    value = data
    for key in path:
        if not isinstance(value, dict) or key not in value:
            raise ParamsError(f'Nav2 模板缺少参数路径: {".".join(path)}')
        value = value[key]
    return value


def _replace_leaf(data, key, replacement):
    if not isinstance(data, dict):
        return
    for name, value in data.items():
        if name == key:
            data[name] = replacement
        else:
            _replace_leaf(value, key, replacement)


def _set_path(data, path, replacement):
    parent = _get_path(data, path[:-1])
    parent[path[-1]] = replacement


def build_param_rewrites(profile, dock, params):
    stamped = profile.topics.cmd_vel_type == 'TwistStamped'
    leaf = {
        'robot_base_frame': profile.frames.base,
        'base_frame_id': profile.frames.base,
        'robot_radius': float(profile.motion.robot_radius),
        'scan_topic': profile.topics.scan,
        'odom_topic': profile.topics.odom,
        'laser_max_range': float(profile.lidar.range_max),
        'laser_min_range': float(profile.lidar.range_min),
        'vx_max': float(profile.motion.max_linear_speed_mps),
        'wz_max': float(profile.motion.max_angular_speed_rps),
        'initial_pose.x': float(dock.x),
        'initial_pose.y': float(dock.y),
        'initial_pose.yaw': float(dock.yaw),
    }
    paths = {
        ('amcl', 'ros__parameters', 'global_frame_id'): profile.frames.map,
        ('bt_navigator', 'ros__parameters', 'global_frame'): profile.frames.map,
        ('behavior_server', 'ros__parameters', 'global_frame'): profile.frames.map,
        ('behavior_server', 'ros__parameters', 'local_frame'): profile.frames.odom,
        ('global_costmap', 'global_costmap', 'ros__parameters', 'global_frame'):
            profile.frames.map,
        ('amcl', 'ros__parameters', 'odom_frame_id'): profile.frames.odom,
        ('collision_monitor', 'ros__parameters', 'odom_frame_id'): profile.frames.odom,
        ('local_costmap', 'local_costmap', 'ros__parameters', 'global_frame'):
            profile.frames.odom,
        ('local_costmap', 'local_costmap', 'ros__parameters',
         'voxel_layer', 'scan', 'topic'): profile.topics.scan,
        ('global_costmap', 'global_costmap', 'ros__parameters',
         'obstacle_layer', 'scan', 'topic'): profile.topics.scan,
        ('collision_monitor', 'ros__parameters', 'scan', 'topic'): profile.topics.scan,
        ('collision_monitor', 'ros__parameters', 'cmd_vel_out_topic'):
            profile.topics.cmd_vel,
    }
    if profile.nav2.distro == 'jazzy':
        paths.update({
            ('docking_server', 'ros__parameters', 'fixed_frame'): profile.frames.odom,
            ('docking_server', 'ros__parameters', 'base_frame'): profile.frames.base,
        })
        for node in ('controller_server', 'velocity_smoother', 'collision_monitor',
                     'behavior_server', 'docking_server'):
            paths[(node, 'ros__parameters', 'enable_stamped_cmd_vel')] = stamped
    for key in leaf:
        if not _contains_leaf(params, key):
            raise ParamsError(f'Nav2 模板缺少叶子参数: {key}')
    for path in paths:
        _get_path(params, path)
    for name, sign in (('max_velocity', 1.0), ('min_velocity', -1.0)):
        path = ('velocity_smoother', 'ros__parameters', name)
        current = _get_path(params, path)
        if not isinstance(current, list) or len(current) != 3:
            raise ParamsError(f'Nav2 模板 {name} 必须是三元素列表')
        paths[path] = [
            sign * float(profile.motion.max_linear_speed_mps),
            current[1],
            sign * float(profile.motion.max_angular_speed_rps),
        ]
    return {**leaf, **paths}


def apply_rewrites(params, rewrites):
    result = copy.deepcopy(params)
    for key, value in rewrites.items():
        if isinstance(key, str):
            _replace_leaf(result, key, value)
        else:
            _set_path(result, key, value)
    return result


def build_params(profile, dock, overrides=None):
    params = load_template(profile.nav2.distro)
    if overrides is not None:
        params = merge_overrides(params, overrides)
    return apply_rewrites(params, build_param_rewrites(profile, dock, params))


def build_params_file(profile, dock, overrides_path=None):
    overrides = None
    if overrides_path is not None:
        overrides = yaml.safe_load(Path(overrides_path).read_text(encoding='utf-8'))
    params = build_params(profile, dock, overrides)
    temporary = tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', suffix='.yaml', prefix='big_ros2_nav2_',
        delete=False)
    path = Path(temporary.name)
    try:
        with temporary:
            yaml.safe_dump(params, temporary, sort_keys=False)
    except Exception:
        path.unlink(missing_ok=True)
        raise
    return path
