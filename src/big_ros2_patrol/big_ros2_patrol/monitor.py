"""Read-only patrol monitor: print events and periodic TF pose progress."""
import argparse
from dataclasses import dataclass
import json
import math
import os
import sys

import rclpy
import rclpy.utilities
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile
from big_ros2_ros.monitor import PoseReader, subscribe_event_strings

from .reporting import EVENT_TOPIC, format_event, wall_clock

DEFAULT_INTERVAL_S = 2.0


@dataclass
class MonitorState:
    point: str | None = None
    index: int = 0
    total: int = 0
    succeeded: int = 0
    skipped: int = 0
    battery_percent: float | None = None
    battery_simulated: bool = False
    status: str | None = None

    def update(self, record: dict) -> None:
        event = record.get('event')
        if event == 'run_started':
            self.point = None
            self.index = 0
            self.total = record.get('total') or 0
            self.succeeded = 0
            self.skipped = 0
            self.battery_percent = None
            self.battery_simulated = False
            self.status = None
        elif event == 'point_started':
            self.point = record.get('point')
            self.index = record.get('index') or 0
            self.total = record.get('total') or 0
        elif event in ('photo_saved', 'conditions_passed', 'point_visited'):
            self.succeeded += 1
        elif event == 'point_skipped':
            self.skipped += 1
        elif event == 'battery_low':
            self.battery_percent = record.get('battery_percent')
            self.battery_simulated = bool(record.get('simulated'))
        elif event in ('charging_started', 'charging_progress', 'charging_complete'):
            self.battery_percent = record.get('battery_percent')
            self.battery_simulated = bool(record.get('simulated'))
        elif event == 'run_finished':
            self.status = record.get('status')

    def progress(self) -> str:
        parts = []
        if self.total:
            parts.append(
                f'进度 {self.index}/{self.total}'
                + (f'（{self.point}）' if self.point else ''))
        parts.append(f'成功 {self.succeeded}  跳过 {self.skipped}')
        if self.battery_percent is not None:
            suffix = '（模拟）' if self.battery_simulated else ''
            parts.append(f'电量 {self.battery_percent:g}%{suffix}')
        if self.status:
            parts.append(f'状态 {self.status}')
        return '   '.join(parts)


def pose_line(x: float, y: float, yaw: float, state: MonitorState) -> str:
    return (f'位姿 x={x:.2f} y={y:.2f} 朝向 {math.degrees(yaw):.1f}°   '
            f'{state.progress()}')


def waiting_line(map_frame: str, base_frame: str) -> str:
    return (f'等待定位：还没有 {map_frame} → {base_frame} 的 TF'
            '（AMCL 没起来，或机器人/仿真没在跑）')


class PatrolMonitor(Node):
    def __init__(self, interval_s=DEFAULT_INTERVAL_S,
                 map_frame=None, base_frame=None):
        if not map_frame or not base_frame:
            raise ValueError('PatrolMonitor 需要 map_frame 与 base_frame')
        super().__init__('big_patrol_monitor')
        self.map_frame, self.base_frame = map_frame, base_frame
        self.state = MonitorState()
        self._pose_reader = PoseReader(self)
        self._waiting_reported = False
        subscribe_event_strings(self, EVENT_TOPIC, self._on_event)
        self.create_timer(interval_s, self._print_pose)

    def _on_event(self, msg: String) -> None:
        try:
            record = json.loads(msg.data)
            line = format_event(record)
        except (json.JSONDecodeError, KeyError, TypeError, AttributeError) as exc:
            self.get_logger().warning(
                f'巡检事件无法解析，已忽略：{type(exc).__name__}: {exc}')
            return
        self.state.update(record)
        print(line, flush=True)
        self._waiting_reported = False

    def _print_pose(self) -> None:
        pose, _error = self._pose_reader.lookup(self.map_frame, self.base_frame)
        if pose is None:
            if not self._waiting_reported:
                print(f'[{wall_clock()}] {waiting_line(self.map_frame, self.base_frame)}',
                      flush=True)
                self._waiting_reported = True
            return
        print(f'[{wall_clock()}] '
              f'{pose_line(pose.x, pose.y, pose.yaw, self.state)}',
              flush=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Read-only patrol monitor')
    parser.add_argument('--site', default=None,
                        help='Site id or site.yaml path (default: BIG_ROS2_SITE)')
    parser.add_argument('--interval', type=float, default=DEFAULT_INTERVAL_S,
                        help=f'Pose print interval in seconds (default {DEFAULT_INTERVAL_S:g})')
    if argv is None:
        argv = sys.argv[1:]
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))
    if args.interval <= 0:
        parser.error('--interval 必须大于 0')
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    site_ref = args.site or os.environ.get('BIG_ROS2_SITE')
    try:
        site = load_site_and_profile(site_ref)
    except (ConfigError, OSError) as exc:
        print(f'监控没有启动：{exc}', file=sys.stderr)
        return 1
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolMonitor(
        args.interval, site.profile.frames.map, site.profile.frames.base)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n监控已退出', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
