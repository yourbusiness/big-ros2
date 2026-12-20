"""route_driver：路线解析、速度上限与 Twist/TwistStamped 构造。"""
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped

from big_ros2_mapping import route_driver


def profile(cmd_vel_type='Twist'):
    return SimpleNamespace(
        use_sim_time=True,
        frames=SimpleNamespace(base='site_base'),
        topics=SimpleNamespace(
            odom='/site/odom', cmd_vel='/site/cmd_vel',
            cmd_vel_type=cmd_vel_type),
        motion=SimpleNamespace(
            max_linear_speed_mps=0.5, max_angular_speed_rps=1.9),
    )


def write_route(tmp_path, **overrides):
    data = {
        'linear_speed': 0.25,
        'angular_speed': 0.8,
        'heading_tolerance': 0.08,
        'segment_timeout': 300.0,
        'odom_timeout': 15.0,
        'segments': [
            {'type': 'turn', 'target': -1.5708},
            {'type': 'drive_y', 'target': 0.0, 'heading': -1.5708},
        ],
    }
    data.update(overrides)
    path = tmp_path / 'route.yaml'
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    return path


def test_load_route_parses_segments_and_speeds(tmp_path):
    path = write_route(tmp_path)
    route = route_driver.load_route(path, profile())
    assert route['linear_speed'] == 0.25
    assert route['segments'][0] == {'type': 'turn', 'target': -1.5708}
    assert route['segments'][1]['heading'] == -1.5708


def test_load_route_rejects_speed_over_profile_limit(tmp_path):
    path = write_route(tmp_path, linear_speed=0.6)
    with pytest.raises(ValueError, match='linear_speed'):
        route_driver.load_route(path, profile())
    path = write_route(tmp_path, angular_speed=2.0)
    with pytest.raises(ValueError, match='angular_speed'):
        route_driver.load_route(path, profile())


def test_load_route_rejects_empty_or_invalid_segments(tmp_path):
    with pytest.raises(ValueError, match='segments'):
        route_driver.load_route(write_route(tmp_path, segments=[]), profile())
    bad = write_route(tmp_path, segments=[{'type': 'drive_x', 'target': 1.0}])
    with pytest.raises(ValueError, match='heading'):
        route_driver.load_route(bad, profile())
    bad = write_route(tmp_path, segments=[{'type': 'jump', 'target': 1.0}])
    with pytest.raises(ValueError, match='type'):
        route_driver.load_route(bad, profile())


def test_load_route_requires_all_timing_and_speed_fields(tmp_path):
    path = write_route(tmp_path)
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    del data['odom_timeout']
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    with pytest.raises(ValueError, match='odom_timeout'):
        route_driver.load_route(path, profile())


def test_build_command_plain_twist():
    message = route_driver.build_command('Twist', 'site_base', None, 0.2, -0.4)
    assert isinstance(message, Twist)
    assert message.linear.x == 0.2
    assert message.angular.z == -0.4


def test_build_command_twist_stamped_fills_header_and_stamp():
    stamp = Time(sec=12, nanosec=34)
    message = route_driver.build_command(
        'TwistStamped', 'site_base', stamp, 0.2, -0.4)
    assert isinstance(message, TwistStamped)
    assert message.header.frame_id == 'site_base'
    assert message.header.stamp.sec == 12
    assert message.header.stamp.nanosec == 34
    assert message.twist.linear.x == 0.2
    assert message.twist.angular.z == -0.4


def test_main_requires_route_and_site(tmp_path):
    assert route_driver.main([]) == 2
    assert route_driver.main(['--site', str(tmp_path / 'site.yaml')]) == 2
