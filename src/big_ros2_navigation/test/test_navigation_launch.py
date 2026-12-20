import importlib.util
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions

from big_ros2_core.adapters import RobotAdapterSpec
from big_ros2_core.errors import SiteConfigError
from big_ros2_core.site_config import load_site_and_profile

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'navigation.launch.py'
GENERIC_ADAPTER = RobotAdapterSpec(
    id='generic_adapter', mode='sim',
    launch_package='generic_adapter', launch_file='adapter.launch.py',
    supports_world=True, supports_headless=True)


def write_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')


def make_site(root):
    site_dir = Path(root) / 'site'
    write_yaml(site_dir / 'profile.yaml', {
        'name': 'generic_robot',
        'mode': 'sim',
        'runtime': {
            'adapter': 'generic_adapter',
            'providers': {
                'capture': 'camera_topic', 'measurements': 'none',
                'battery': 'none', 'charging': 'timed',
            },
        },
        'frames': {
            'map': 'map', 'odom': 'odom', 'base': 'base_footprint',
            'scan': 'lidar', 'camera': 'camera',
        },
        'topics': {
            'scan': '/scan', 'odom': '/odom', 'joints': '',
            'camera': '/camera/image_raw', 'clock': '/clock',
            'cmd_vel': '/cmd_vel', 'cmd_vel_type': 'Twist', 'battery': '',
        },
        'sensors': {'require_clock': True},
        'lidar': {'range_min': 0.1, 'range_max': 10.0},
        'motion': {
            'robot_radius': 0.3, 'max_linear_speed_mps': 0.5,
            'max_angular_speed_rps': 1.0,
        },
        'nav2': {'distro': 'jazzy', 'lifecycle_nodes': ['amcl']},
        'capabilities': {
            'mapping': True, 'navigation': True,
            'patrol': True, 'safety': False,
        },
    })
    write_yaml(site_dir / 'dock.yaml', {'x': 1.5, 'y': -2.0, 'yaw': 0.3})
    write_yaml(site_dir / 'slam_params.yaml', {
        'slam_toolbox': {'ros__parameters': {
            'map_frame': 'map', 'odom_frame': 'odom',
            'base_frame': 'base_footprint', 'scan_topic': '/scan',
            'resolution': 0.05,
        }},
    })
    world = site_dir / 'world' / 'world.sdf.xacro'
    world.parent.mkdir(parents=True, exist_ok=True)
    world.write_text('<!-- generic world -->\n', encoding='utf-8')
    write_yaml(site_dir / 'map' / 'map.yaml', {
        'image': 'map.pgm', 'resolution': 0.05, 'origin': [0.0, 0.0, 0.0],
    })
    (site_dir / 'map' / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    write_yaml(site_dir / 'site.yaml', {
        'name': 'generic_site',
        'mode': 'sim',
        'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml',
        'dock_yaml': 'dock.yaml',
        'slam_params': 'slam_params.yaml',
        'world': 'world/world.sdf.xacro',
    })
    return site_dir / 'site.yaml'


@pytest.fixture
def site_path(tmp_path, monkeypatch):
    path = make_site(tmp_path)
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: GENERIC_ADAPTER)
    return path


def load_launch():
    spec = importlib.util.spec_from_file_location('big_navigation_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def perform(value, context):
    return ''.join(
        item.perform(context)
        for item in normalize_to_list_of_substitutions(value)
    )


def declared_defaults(description):
    context = LaunchContext()
    return {
        action.name: perform(action.default_value, context)
        for action in description.entities
        if isinstance(action, DeclareLaunchArgument)
    }


def make_context(**values):
    context = LaunchContext()
    context.launch_configurations.update(values)
    return context


def test_navigation_declares_required_site_and_optional_clock():
    module = load_launch()
    defaults = declared_defaults(module.generate_launch_description())
    assert defaults == {
        'site': '',
        'use_sim_time': '',
        'autostart': 'true',
        'use_composition': 'false',
    }


def test_navigation_setup_uses_site_map_and_generated_params(site_path):
    module = load_launch()
    site = load_site_and_profile(site_path)
    context = make_context(
        site=str(site_path), use_sim_time='', autostart='true',
        use_composition='false')
    actions = module._launch_setup(context)
    include = next(
        action for action in actions
        if isinstance(action, IncludeLaunchDescription))
    args = {name: value for name, value in include.launch_arguments}
    assert args['map'] == str(site.map_yaml)
    assert args['use_sim_time'] == 'true'
    assert args['slam'] == 'False'
    assert args['use_localization'] == 'True'
    assert args['use_composition'] == 'False'
    params_path = Path(args['params_file'])
    try:
        assert params_path.is_file()
        data = yaml.safe_load(params_path.read_text(encoding='utf-8'))
        assert data['amcl']['ros__parameters']['global_frame_id'] == 'map'
        assert data['amcl']['ros__parameters']['initial_pose.x'] == 1.5
        assert data['amcl']['ros__parameters']['initial_pose.y'] == -2.0
    finally:
        module.remove_temp_file(params_path)


def test_navigation_requires_site_argument():
    module = load_launch()
    with pytest.raises(ValueError, match='site'):
        module._launch_setup(make_context(
            site='', use_sim_time='', autostart='true', use_composition='false'))


def test_navigation_requires_promoted_map(tmp_path, monkeypatch, site_path):
    module = load_launch()
    site = load_site_and_profile(site_path)
    missing = replace(site, map_yaml=tmp_path / 'missing.yaml')
    monkeypatch.setattr(module, 'load_site_and_profile', lambda ref: missing)
    with pytest.raises(SiteConfigError, match='正式地图'):
        module._launch_setup(make_context(
            site=str(site_path), use_sim_time='', autostart='true',
            use_composition='false'))


def test_resolve_use_sim_time_derives_or_validates():
    module = load_launch()
    site = SimpleNamespace(profile=SimpleNamespace(use_sim_time=True))
    assert module.resolve_use_sim_time(site, '') == 'true'
    assert module.resolve_use_sim_time(site, 'false') == 'false'
    with pytest.raises(ValueError, match='use_sim_time'):
        module.resolve_use_sim_time(site, 'maybe')
