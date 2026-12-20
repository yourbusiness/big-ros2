"""Self-contained generic site fixtures for launch tests."""
from pathlib import Path

import yaml

from big_ros2_core.adapters import RobotAdapterSpec


def adapter_spec():
    return RobotAdapterSpec(
        id='generic_adapter', mode='sim',
        launch_package='generic_adapter', launch_file='adapter.launch.py',
        supports_world=True, supports_headless=True)


# 最小合法的 RViz 配置：site 契约测试会检查它能解析、固定坐标系与显示类型
RVIZ_VIEW = {
    'Visualization Manager': {
        'Global Options': {'Fixed Frame': 'map'},
        'Displays': [{
            'Name': 'Map', 'Class': 'rviz_default_plugins/Map',
            'Topic': {'Value': '/map'},
        }],
    },
}


def write_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')


def write_generic_site(root, *, with_task=True, with_map=True, with_rviz=True):
    site_dir = Path(root) / 'site'
    site_dir.mkdir(parents=True, exist_ok=True)
    write_yaml(site_dir / 'profile.yaml', {
        'name': 'generic_robot',
        'mode': 'sim',
        'runtime': {
            'adapter': 'generic_adapter',
            'providers': {
                'capture': 'camera_topic',
                'measurements': 'table',
                'battery': 'none',
                'charging': 'timed',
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
    map_yaml = site_dir / 'map' / 'map.yaml'
    if with_map:
        write_yaml(map_yaml, {
            'image': 'map.pgm', 'resolution': 0.05, 'origin': [0.0, 0.0, 0.0],
        })
        (map_yaml.parent / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    site = {
        'name': 'generic_site',
        'mode': 'sim',
        'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml',
        'dock_yaml': 'dock.yaml',
        'slam_params': 'slam_params.yaml',
        'world': 'world/world.sdf.xacro',
    }
    if with_task:
        write_yaml(site_dir / 'task.yaml', {
            'name': 'generic_task',
            'frame_id': 'map',
            'waypoints': [{
                'name': 'point_a', 'device': 'meter_a',
                'pose': {'x': 1.0, 'y': 1.0, 'yaw': 0.0},
            }],
            'charging_point': {
                'name': 'dock_point',
                'pose': {'x': 1.5, 'y': -2.0, 'yaw': 0.3},
            },
            'policy': {
                'charging': {'duration_s': 1.0, 'initial_percent': 35.0},
            },
        })
        write_yaml(site_dir / 'measurements.yaml', {
            'point_a': {'illumination_lux': 300.0},
        })
        site['task_config'] = 'task.yaml'
        site['measurements'] = 'measurements.yaml'
    if with_rviz:
        for name in ('mapping', 'patrol'):
            write_yaml(site_dir / 'rviz' / f'{name}.rviz', RVIZ_VIEW)
        site['rviz'] = {
            'mapping': 'rviz/mapping.rviz', 'patrol': 'rviz/patrol.rviz',
        }
    write_yaml(site_dir / 'site.yaml', site)
    return site_dir / 'site.yaml'


def write_adapter_share(root):
    share = Path(root) / 'adapter_share'
    launch = share / 'launch' / 'adapter.launch.py'
    launch.parent.mkdir(parents=True, exist_ok=True)
    launch.write_text(
        'from launch import LaunchDescription\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([])\n', encoding='utf-8')
    return share
