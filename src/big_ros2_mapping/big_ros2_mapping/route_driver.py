"""按 odom 反馈执行一条建图路线，通过 cmd_vel 驱动机器人。

用法：
  python3 -m big_ros2_mapping.route_driver --site <site.yaml> --route <路线.yaml>

路线、速度都在路线文件里；话题、消息类型与 frame 来自 site 的 robot profile。
"""
import argparse
import math
import signal
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
import yaml

from big_ros2_core.errors import ConfigError
from big_ros2_core.pose_utils import quaternion_to_yaw
from big_ros2_core.sampler import odom_stale_after_s
from big_ros2_core.site_config import load_site_and_profile


def normalize_angle(angle: float) -> float:
    """把角度归一化到 [-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def _number(raw, label, positive=False):
    if (isinstance(raw, bool) or not isinstance(raw, (int, float))
            or not math.isfinite(float(raw))):
        raise ValueError(f'{label} 必须是有限数字')
    value = float(raw)
    if positive and value <= 0:
        raise ValueError(f'{label} 必须大于 0')
    return value


def load_route(path: Path, profile):
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError(f'{path} 顶层必须是映射')
    route = {
        'linear_speed': _number(data.get('linear_speed'), 'linear_speed', positive=True),
        'angular_speed': _number(data.get('angular_speed'), 'angular_speed', positive=True),
        'heading_tolerance': _number(
            data.get('heading_tolerance'), 'heading_tolerance', positive=True),
        'segment_timeout': _number(
            data.get('segment_timeout'), 'segment_timeout', positive=True),
        'odom_timeout': _number(data.get('odom_timeout'), 'odom_timeout', positive=True),
    }
    if route['linear_speed'] > profile.motion.max_linear_speed_mps:
        raise ValueError(
            f'linear_speed={route["linear_speed"]} 超过 profile 上限 '
            f'{profile.motion.max_linear_speed_mps}')
    if route['angular_speed'] > profile.motion.max_angular_speed_rps:
        raise ValueError(
            f'angular_speed={route["angular_speed"]} 超过 profile 上限 '
            f'{profile.motion.max_angular_speed_rps}')

    segments = data.get('segments')
    if not isinstance(segments, list) or not segments:
        raise ValueError(f'{path} 的 segments 必须是非空列表')
    parsed = []
    for index, segment in enumerate(segments):
        label = f'第 {index + 1} 段'
        if not isinstance(segment, dict):
            raise ValueError(f'{path} {label} 必须是映射')
        kind = segment.get('type')
        if kind not in ('drive_x', 'drive_y', 'turn'):
            raise ValueError(f'{path} {label} type 不合法: {kind!r}')
        item = {
            'type': kind,
            'target': _number(segment.get('target'), f'{label}.target'),
        }
        if kind in ('drive_x', 'drive_y'):
            if 'heading' not in segment:
                raise ValueError(f'{path} {label} 缺少 heading')
            item['heading'] = _number(
                segment['heading'], f'{label}.heading')
        parsed.append(item)
    route['segments'] = parsed
    return route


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


class RouteDriver(Node):
    def __init__(self, route: dict, profile, clock=None) -> None:
        super().__init__(
            'route_driver',
            parameter_overrides=[Parameter(
                'use_sim_time', Parameter.Type.BOOL, bool(profile.use_sim_time))],
        )
        self.cmd_vel_type = profile.topics.cmd_vel_type
        self.frame_id = profile.frames.base
        self.linear_speed = route['linear_speed']
        self.angular_speed = route['angular_speed']
        self.heading_tolerance = route['heading_tolerance']
        self.segment_timeout = route['segment_timeout']
        self.odom_timeout = route['odom_timeout']
        self.segments = route['segments']

        # 里程计到达时刻按节点时钟计：仿真时它和定时器是同一个时钟，暂停仿真不会被误判成断流。
        # 单元测试注入 clock。
        self._now = clock or self._node_clock_s
        self._odom_stale_after_s = odom_stale_after_s(profile.sensors.odom_min_rate_hz)
        self._odom_received_at = None

        self.pose = None
        self.segment_index = 0
        self.segment_started = None
        self.started_at = time.monotonic()
        self.done = False
        self.failed = False

        message_type = TwistStamped if self.cmd_vel_type == 'TwistStamped' else Twist
        self.publisher = self.create_publisher(
            message_type, profile.topics.cmd_vel, 10)
        self.subscription = self.create_subscription(
            Odometry, profile.topics.odom, self._on_odom, 10)
        self.timer = self.create_timer(0.1, self._tick)

    def _node_clock_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_odom(self, msg: Odometry) -> None:
        self.pose = msg.pose.pose
        self._odom_received_at = self._now()

    def _publish(self, linear_x: float, angular_z: float) -> None:
        self.publisher.publish(build_command(
            self.cmd_vel_type, self.frame_id,
            self.get_clock().now().to_msg(), linear_x, angular_z))

    def _stop(self) -> None:
        self._publish(0.0, 0.0)

    def _finish(self, failed: bool, reason: str) -> None:
        self._stop()
        if failed:
            self.get_logger().error(reason)
        else:
            self.get_logger().info(reason)
        self.failed = failed
        self.done = True

    def _tick(self) -> None:
        if self.done:
            return

        if self.pose is None:
            if time.monotonic() - self.started_at > self.odom_timeout:
                self._finish(True, f'等待 odom 超过 {self.odom_timeout:.0f}s')
            return

        if self._now() - self._odom_received_at > self._odom_stale_after_s:
            # 里程计断流后位姿是冻结的，接着开就是盲开
            self._finish(
                True, f'里程计中断超过 {self._odom_stale_after_s:g} s，已停车')
            return

        if self.segment_index >= len(self.segments):
            self._finish(False, '建图路线完成，已停车')
            return

        if self.segment_started is None:
            self.segment_started = time.monotonic()
            seg = self.segments[self.segment_index]
            self.get_logger().info(
                f'第 {self.segment_index + 1}/{len(self.segments)} 段: {seg}')

        if time.monotonic() - self.segment_started > self.segment_timeout:
            self._finish(
                True,
                f'第 {self.segment_index + 1} 段超时 '
                f'({self.segment_timeout:.0f}s)，已停车')
            return

        seg = self.segments[self.segment_index]
        x = self.pose.position.x
        y = self.pose.position.y
        yaw = quaternion_to_yaw((
            self.pose.orientation.x, self.pose.orientation.y,
            self.pose.orientation.z, self.pose.orientation.w))
        kind = seg['type']
        target = seg['target']

        if kind == 'turn':
            error = normalize_angle(target - yaw)
            if abs(error) < self.heading_tolerance:
                self.get_logger().info(
                    f'转向完成: yaw={yaw:.2f} -> {target:.2f}')
                self._advance()
                return
            angular = max(-self.angular_speed,
                          min(self.angular_speed, 2.0 * error))
            self._publish(0.0, angular)
            return

        heading = seg['heading']
        heading_error = normalize_angle(heading - yaw)
        if kind == 'drive_x':
            direction = math.cos(heading)
            reached = x >= target if direction >= 0 else x <= target
        else:
            direction = math.sin(heading)
            reached = y >= target if direction >= 0 else y <= target

        if reached:
            self.get_logger().info(
                f'到达目标: x={x:.2f} y={y:.2f} target={target:.2f}')
            self._advance()
            return

        # 航向偏了就原地修正，偏得不多才前进。
        if abs(heading_error) > 0.30:
            angular = max(-self.angular_speed,
                          min(self.angular_speed, 2.0 * heading_error))
            self._publish(0.0, angular)
        else:
            angular = max(-self.angular_speed,
                          min(self.angular_speed, 1.5 * heading_error))
            self._publish(self.linear_speed, angular)

    def _advance(self) -> None:
        self._stop()
        self.segment_index += 1
        self.segment_started = None
        if self.segment_index >= len(self.segments):
            self._finish(False, '建图路线完成，已停车')

    def publish_stop_repeatedly(self, times: int = 5) -> None:
        for _ in range(times):
            self._stop()
            time.sleep(0.1)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--site', required=True, help='site.yaml 路径')
    parser.add_argument('--route', type=Path, required=True, help='路线 YAML 文件')
    try:
        args = parser.parse_args(argv)
    except SystemExit as exc:
        return exc.code

    try:
        site = load_site_and_profile(args.site)
        route = load_route(args.route, site.profile)
    except (ConfigError, OSError, ValueError, yaml.YAMLError) as exc:
        print(f'读取配置/路线失败: {exc}', file=sys.stderr)
        return 2

    # rclpy 的默认信号处理会先关掉 context，finally 里的停车指令就发不出去：
    # 关掉它，让 Ctrl-C 变成普通的 KeyboardInterrupt。
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    # 从忽略 SIGINT 的父进程启动时（非交互 shell 的后台任务、nohup），Python 不会自己装
    # 默认处理；走图工具必须能被 Ctrl-C 停住，所以显式恢复。
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = RouteDriver(route, site.profile)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('用户中断，停车')
        node.failed = True
    finally:
        node.publish_stop_repeatedly()
        node.destroy_node()
        rclpy.shutdown()

    return 1 if node.failed else 0


if __name__ == '__main__':
    sys.exit(main())
