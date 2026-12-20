"""Config summary tests against a self-contained generic site fixture."""
from dataclasses import replace

import pytest
import yaml

from big_ros2_core.adapters import RobotAdapterSpec
from big_ros2_core.errors import SiteConfigError
from big_ros2_core.site_config import load_site_and_profile
from big_ros2_patrol import config_summary

GENERIC_ADAPTER = RobotAdapterSpec(
    id='generic_adapter', mode='sim',
    launch_package='generic_adapter', launch_file='adapter.launch.py',
    supports_world=True, supports_headless=True)


def write_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')


def make_site(root):
    site_dir = root / 'site'
    write_yaml(site_dir / 'profile.yaml', {
        'name': 'generic_robot',
        'mode': 'sim',
        'runtime': {
            'adapter': 'generic_adapter',
            'providers': {
                'capture': 'camera_topic', 'measurements': 'table',
                'battery': 'scripted', 'charging': 'timed',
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
    write_yaml(site_dir / 'dock.yaml', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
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
    write_yaml(site_dir / 'task.yaml', {
        'name': 'generic_task',
        'frame_id': 'map',
        'waypoints': [
            {'name': 'point_a', 'device': 'meter_a',
             'pose': {'x': 1.0, 'y': 1.0, 'yaw': 0.0}},
            {'name': 'point_b', 'device': 'meter_b',
             'pose': {'x': 2.0, 'y': 2.0, 'yaw': 0.0}},
        ],
        'charging_point': {
            'name': 'dock_point', 'pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        },
        'policy': {
            'low_battery': {
                'after_waypoint': 'point_a',
                'battery_percent': 15.0,
                'threshold_percent': 20.0,
            },
        },
    })
    write_yaml(site_dir / 'measurements.yaml', {
        'point_a': {'illumination_lux': 80.0},
        'point_b': {'illumination_lux': 300.0},
    })
    write_yaml(site_dir / 'site.yaml', {
        'name': 'generic_site',
        'mode': 'sim',
        'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml',
        'dock_yaml': 'dock.yaml',
        'task_config': 'task.yaml',
        'measurements': 'measurements.yaml',
        'slam_params': 'slam_params.yaml',
        'world': 'world/world.sdf.xacro',
    })
    return site_dir / 'site.yaml'


def test_summary_lists_site_task_points_and_core_parameters(
        tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: GENERIC_ADAPTER)
    site_path = make_site(tmp_path)
    site = load_site_and_profile(site_path)
    text = config_summary.format_summary(site)
    assert site.site_name in text
    assert site.task.name in text
    assert f'{len(site.task.waypoints)} 个巡检点' in text
    for waypoint in site.task.waypoints:
        assert waypoint.name in text
    assert 'base_footprint' in text
    assert '/camera/image_raw' in text
    assert '充电点：dock_point' in text
    for fragment in ('最多 1 次', '30 s', '120 s', '0.03 m/s', '0.05 rad/s',
                     '100–1200 lux', '0.25–4', '35% → 100%', 'patrol_results'):
        assert fragment in text, fragment
    assert '模拟光照' not in text
    dark = next(line for line in text.splitlines() if 'point_a' in line)
    assert '80 lux' in dark

    assert config_summary.main(['--site', str(site_path)]) == 0
    assert '巡检配置：map 坐标系' in capsys.readouterr().out


def test_summary_shows_low_battery_trigger(tmp_path, monkeypatch):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: GENERIC_ADAPTER)
    text = config_summary.format_summary(
        load_site_and_profile(make_site(tmp_path)))
    assert '中途电量不足：point_a 之后' in text
    assert '15% < 20%' in text


def test_main_reports_missing_site(tmp_path, capsys):
    assert config_summary.main(['--site', str(tmp_path / 'missing.yaml')]) == 1
    assert '读取巡检配置失败' in capsys.readouterr().err


def test_parse_args_ignores_ros_args():
    args = config_summary.parse_args(
        ['--site', '/tmp/x.yaml', '--ros-args', '-r', '__node:=summary'])
    assert args.site == '/tmp/x.yaml'


def test_summary_without_task_reports_the_standard_require_task_error(
        tmp_path, monkeypatch):
    """缺 task 的提示与其它巡检入口一致（施工图 4.5：这个入口也走 require_task()）。"""
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter', lambda _: GENERIC_ADAPTER)
    site = replace(load_site_and_profile(make_site(tmp_path)), task=None)
    with pytest.raises(SiteConfigError, match='先完成建图并测绘点位'):
        config_summary.format_summary(site)
