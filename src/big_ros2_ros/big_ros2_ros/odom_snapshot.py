"""打印一帧里程计的位姿与速度；只读，收不到也不算失败。

用法：
  python3 -m big_ros2_ros.odom_snapshot <odom 话题> [--timeout <秒>]
"""
import argparse
import math
import sys
import time

import rclpy
import rclpy.utilities
from nav_msgs.msg import Odometry
from rclpy.node import Node

from big_ros2_core.pose_utils import quaternion_to_yaw

DEFAULT_TIMEOUT_S = 5.0


def format_odom(message) -> str:
    """一帧里程计 -> 终端里的一行：位姿（朝向按角度）加线速度、角速度。"""
    pose = message.pose.pose
    orientation = pose.orientation
    yaw = quaternion_to_yaw(
        (orientation.x, orientation.y, orientation.z, orientation.w))
    heading = math.degrees(yaw)
    heading = 0.0 if round(heading) == 0 else heading     # 否则会显示成“朝向 -0°”
    twist = message.twist.twist
    return (f'位姿 x={pose.position.x:.2f} m  y={pose.position.y:.2f} m  '
            f'朝向 {heading:.0f}°     速度  前进 {twist.linear.x:.2f} m/s  '
            f'转向 {twist.angular.z:.2f} rad/s')


def read_odom(topic, timeout_s=DEFAULT_TIMEOUT_S):
    """等到一帧里程计就返回它；超时返回 None。"""
    rclpy.init(args=None)
    node = Node('big_ros2_odom_snapshot')
    received = []
    try:
        node.create_subscription(Odometry, topic, received.append, 10)
        deadline = time.monotonic() + timeout_s
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return received[0] if received else None


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('topic', help='Odometry 话题')
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_S,
                        help=f'最多等多少秒（默认 {DEFAULT_TIMEOUT_S:g}）')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None) -> int:
    args = parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        print('--timeout 必须是大于 0 的有限数字', file=sys.stderr)
        return 2
    message = read_odom(args.topic, args.timeout)
    if message is None:
        print(f'  [WARN] 没收到 {args.topic}：仿真/机器人没起来，'
              '或这个终端的 domain / RMW 与运行中的不一致')
        return 0
    print(format_odom(message))
    return 0


if __name__ == '__main__':
    sys.exit(main())
