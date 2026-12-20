"""Teleop parameter loading and command message tests."""
import sys

import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped

from big_ros2_core.adapters import RobotAdapterSpec
from big_ros2_core.site_config import load_site_and_profile
from big_ros2_tools import teleop_arrow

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
                'capture': 'camera_topic', 'measurements': 'none',
                'battery': 'none', 'charging': 'manual',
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
    write_yaml(site_dir / 'site.yaml', {
        'name': 'generic_site',
        'mode': 'sim',
        'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml',
        'dock_yaml': 'dock.yaml',
        'slam_params': 'slam_params.yaml',
        'world': 'world/world.sdf.xacro',
        'teleop': {
            'linear_speed': 0.3, 'angular_speed': 0.7,
            'key_timeout': 0.5, 'publish_rate': 12.0,
        },
    })
    return site_dir / 'site.yaml'


def test_build_command_twist_and_twist_stamped():
    plain = teleop_arrow.build_command('Twist', 'site_base', None, 0.25, -0.8)
    assert isinstance(plain, Twist)
    assert plain.linear.x == 0.25 and plain.angular.z == -0.8
    stamp = Time(sec=7, nanosec=9)
    stamped = teleop_arrow.build_command(
        'TwistStamped', 'site_base', stamp, 0.25, -0.8)
    assert isinstance(stamped, TwistStamped)
    assert stamped.header.frame_id == 'site_base'
    assert stamped.header.stamp.sec == 7 and stamped.header.stamp.nanosec == 9
    assert stamped.twist.linear.x == 0.25 and stamped.twist.angular.z == -0.8


def test_site_teleop_settings_are_loaded(tmp_path, monkeypatch):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: GENERIC_ADAPTER)
    site = load_site_and_profile(make_site(tmp_path))
    assert site.teleop.linear_speed == 0.3
    assert site.teleop.angular_speed == 0.7
    assert site.teleop.key_timeout == 0.5
    assert site.teleop.publish_rate == 12.0


def test_parse_args_supports_site_and_ignores_ros_args():
    args = teleop_arrow.parse_args(
        ['--site', '/tmp/site.yaml', '--ros-args', '-r', '__node:=teleop'])
    assert args.site == '/tmp/site.yaml'
    assert teleop_arrow.parse_args([]).site is None


def test_main_rejects_non_tty(monkeypatch, capsys):
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: False)
    assert teleop_arrow.main([]) == teleop_arrow.EXIT_NO_TTY
    assert '不是终端' in capsys.readouterr().err
