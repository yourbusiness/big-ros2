"""Twist / TwistStamped 速度指令构造；话题与类型由 profile 决定。"""
from geometry_msgs.msg import Twist, TwistStamped


def build_command(cmd_vel_type, frame_id, stamp, linear_x, angular_z):
    """构造 Twist 或 TwistStamped 命令；stamped 必须填 frame 与时间戳。"""
    if cmd_vel_type == 'TwistStamped':
        message = TwistStamped()
        message.header.frame_id = frame_id
        message.header.stamp = stamp
        twist = message.twist
    else:
        message = Twist()
        twist = message
    twist.linear.x = float(linear_x)
    twist.angular.z = float(angular_z)
    return message
