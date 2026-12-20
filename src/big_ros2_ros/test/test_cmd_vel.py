"""Twist / TwistStamped 速度指令构造（mapping 与 tools 共用）。"""
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped

from big_ros2_ros.cmd_vel import build_command


def test_plain_twist_carries_only_the_commanded_components():
    message = build_command('Twist', 'base_link', None, 0.25, -0.8)
    assert type(message) is Twist
    assert message.linear.x == 0.25 and message.linear.y == 0.0
    assert message.angular.z == -0.8


def test_stamped_twist_fills_header_and_twist():
    stamp = Time(sec=5, nanosec=250)
    message = build_command('TwistStamped', 'base_footprint', stamp, -0.1, 1.9)
    assert type(message) is TwistStamped
    assert message.header.frame_id == 'base_footprint'
    assert message.header.stamp == stamp
    assert message.twist.linear.x == -0.1 and message.twist.angular.z == 1.9


def test_both_callers_share_the_one_implementation():
    from big_ros2_mapping import route_driver
    from big_ros2_tools import teleop_arrow
    assert route_driver.build_command is build_command
    assert teleop_arrow.build_command is build_command
