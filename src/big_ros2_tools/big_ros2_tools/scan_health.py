"""Subscribe to one LaserScan frame and print lidar health information."""
import argparse
import math
import os
import sys
import time

import rclpy
import rclpy.utilities
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile

EXIT_OK = 0
EXIT_FAIL = 1
EXIT_USAGE = 2


class ScanHealth(Node):
    def __init__(self, topic, use_sim_time=False):
        super().__init__(
            'scan_health',
            parameter_overrides=[Parameter(
                'use_sim_time', Parameter.Type.BOOL, bool(use_sim_time))])
        self.message = None
        self.subscription = self.create_subscription(
            LaserScan, topic, self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, message):
        self.message = message


def summarize_scan(message):
    """Return lidar health numbers from a LaserScan-like message."""
    ranges = list(message.ranges)
    finite = [value for value in ranges if math.isfinite(value)]
    valid = [
        value for value in finite
        if value > 0.0 and message.range_min <= value <= message.range_max
    ]
    return {
        'frame_id': message.header.frame_id,
        'points': len(ranges),
        'finite': len(finite),
        'valid': len(valid),
        'range_min': message.range_min,
        'range_max': message.range_max,
        'distance_min': min(valid) if valid else None,
        'distance_max': max(valid) if valid else None,
        'distance_avg': sum(valid) / len(valid) if valid else None,
        'angle_min': message.angle_min,
        'angle_max': message.angle_max,
        'angle_increment': message.angle_increment,
    }


def format_summary(summary):
    lines = [
        f"frame_id        = {summary['frame_id']}",
        f"points          = {summary['points']}",
        f"finite          = {summary['finite']}",
        f"valid           = {summary['valid']}",
        f"range_min/max   = {summary['range_min']:.3f} / {summary['range_max']:.3f} m",
    ]
    if summary['valid']:
        lines.extend([
            f"distance min    = {summary['distance_min']:.3f} m",
            f"distance max    = {summary['distance_max']:.3f} m",
            f"distance avg    = {summary['distance_avg']:.3f} m",
        ])
    else:
        lines.append('distance        = 无有效距离（雷达可能全 inf）')
    lines.extend([
        f"angle_min/max   = {summary['angle_min']:.3f} / {summary['angle_max']:.3f} rad",
        f"angle_increment = {summary['angle_increment']:.5f} rad",
    ])
    return '\n'.join(lines)


def resolve_topic(args, env=None):
    """Resolve scan topic and use_sim_time from CLI or the selected site."""
    env = os.environ if env is None else env
    if args.topic:
        if args.site:
            site = load_site_and_profile(args.site)
            return args.topic, site.profile.use_sim_time
        return args.topic, False
    site_ref = args.site or env.get('BIG_ROS2_SITE')
    if not site_ref:
        raise ConfigError('需要 --topic，或通过 --site / BIG_ROS2_SITE 选择 site')
    site = load_site_and_profile(site_ref)
    topic = site.profile.topics.scan
    if not topic:
        raise ConfigError('profile.topics.scan 为空')
    return topic, site.profile.use_sim_time


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--site', default=None,
                        help='Site id or site.yaml path (default: BIG_ROS2_SITE)')
    parser.add_argument('--topic', default=None,
                        help='LaserScan topic; omitted uses profile.topics.scan')
    parser.add_argument('--timeout', type=float, default=5.0,
                        help='Seconds to wait for one scan frame (default 5.0)')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None) -> int:
    args = parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        print('--timeout 必须是大于 0 的有限数字', file=sys.stderr)
        return EXIT_USAGE
    try:
        topic, use_sim_time = resolve_topic(args)
    except (ConfigError, OSError) as exc:
        print(f'scan_health：读取站点配置失败：{exc}', file=sys.stderr)
        return EXIT_USAGE

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = ScanHealth(topic, use_sim_time)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    message = None
    try:
        deadline = time.monotonic() + args.timeout
        while node.message is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        message = node.message
    except KeyboardInterrupt:
        print('用户中断', file=sys.stderr)
        return EXIT_FAIL
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

    if message is None:
        print(f'超时 {args.timeout:.1f}s：没有收到 {topic}', file=sys.stderr)
        return EXIT_FAIL

    summary = summarize_scan(message)
    print(format_summary(summary))
    return EXIT_OK if summary['valid'] else EXIT_FAIL


if __name__ == '__main__':
    sys.exit(main())
