"""Arrow-key teleoperation driven by site profile and teleop settings."""
import argparse
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
import rclpy.utilities
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter

from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile

from .arrow_keys import ArrowKeyDecoder, TeleopState

EXIT_NO_TTY = 2
EXIT_BAD_PARAMS = 1

HELP = (
    '\n方向键遥控：↑ 前进  ↓ 后退  ← 左转  → 右转  空格 停  Ctrl-C 退出\n'
    '按住才走，松开后约 {timeout:.1f} s 停车。\n'
)


def build_command(cmd_vel_type, frame_id, stamp, linear_x, angular_z):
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


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='Arrow-key teleop')
    parser.add_argument('--site', default=None,
                        help='Site id or site.yaml path (default: BIG_ROS2_SITE)')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


class ArrowTeleop(Node):
    def __init__(self, site):
        profile = site.profile
        teleop = site.teleop
        super().__init__(
            'teleop_arrow',
            parameter_overrides=[Parameter(
                'use_sim_time', Parameter.Type.BOOL, bool(profile.use_sim_time))])
        if teleop.publish_rate <= 0:
            raise ValueError(
                f'publish_rate 必须大于 0，当前 {teleop.publish_rate}')
        self.state = TeleopState(
            teleop.linear_speed, teleop.angular_speed, teleop.key_timeout)
        self.decoder = ArrowKeyDecoder()
        self.cmd_vel_type = profile.topics.cmd_vel_type
        self.frame_id = profile.frames.base
        message_type = (TwistStamped if self.cmd_vel_type == 'TwistStamped'
                        else Twist)
        self.publisher = self.create_publisher(
            message_type, profile.topics.cmd_vel, 10)
        self.timer = self.create_timer(
            1.0 / float(teleop.publish_rate), self._tick)
        self.get_logger().info(
            f'方向键遥控已启动：linear {self.state.linear_speed:.2f} m/s，'
            f'angular {self.state.angular_speed:.2f} rad/s，'
            f'松键 {self.state.key_timeout:.1f} s 停车')

    def _tick(self):
        self._read_keys()
        linear, angular = self.state.command(time.monotonic())
        self._publish(linear, angular)

    def _read_keys(self):
        ready, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not ready:
            return
        data = os.read(sys.stdin.fileno(), 64)
        if not data:
            self.get_logger().warn('标准输入已关闭，遥控退出')
            self.state.quit_requested = True
            return
        now = time.monotonic()
        for action in self.decoder.feed(data):
            self.state.on_action(action, now)

    def _publish(self, linear_x: float, angular_z: float) -> None:
        self.publisher.publish(build_command(
            self.cmd_vel_type, self.frame_id,
            self.get_clock().now().to_msg(), linear_x, angular_z))

    def publish_stop(self, times: int = 3) -> None:
        for _ in range(times):
            self._publish(0.0, 0.0)
            time.sleep(0.05)


def enter_keyboard_mode():
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return saved


def restore_terminal(saved) -> None:
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, saved)


def main(argv=None) -> int:
    args = parse_args(argv)
    if not sys.stdin.isatty():
        print('teleop_arrow：标准输入不是终端，收不到按键。'
              '请在真终端里启动，不要放在 launch 或管道里。',
              file=sys.stderr)
        return EXIT_NO_TTY
    site_ref = args.site or os.environ.get('BIG_ROS2_SITE')
    try:
        site = load_site_and_profile(site_ref)
    except (ConfigError, OSError) as exc:
        print(f'teleop_arrow：配置加载失败：{exc}', file=sys.stderr)
        return EXIT_BAD_PARAMS
    rclpy.init()
    try:
        node = ArrowTeleop(site)
    except ValueError as exc:
        print(f'teleop_arrow：参数不合法：{exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return EXIT_BAD_PARAMS

    print(HELP.format(timeout=node.state.key_timeout), end='', flush=True)

    def on_sigint(signum, frame):
        node.state.quit_requested = True

    signal.signal(signal.SIGINT, on_sigint)
    saved = enter_keyboard_mode()
    try:
        while rclpy.ok() and not node.state.quit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.publish_stop()
        node.destroy_node()
        restore_terminal(saved)
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
