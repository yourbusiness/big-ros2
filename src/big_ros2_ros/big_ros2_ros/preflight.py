"""Generic mapping/patrol preflight node and command-line polling loop."""
import argparse
from collections import deque
from functools import partial
import math
import os
import sys
import time

from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
import rclpy.executors
import rclpy.utilities
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, Image, JointState, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile
from .preflight_rules import (
    CheckResult,
    action_result,
    battery_result,
    camera_result,
    clock_result,
    cmd_vel_type_result,
    joints_result,
    lifecycle_result,
    lifecycle_state_result,
    map_result,
    odom_result,
    recent_stamps,
    scan_result,
    tf_result,
)


EXIT_OK = 0
EXIT_FAIL = 1
DEFAULT_TIMEOUT_S = 90.0
ARRIVAL_WINDOW = 20
SPIN_TIMEOUT_S = 0.05
PROGRESS_INTERVAL_S = 15.0
LIFECYCLE_REQUERY_S = 1.0


class Preflight(Node):
    def __init__(self, site, profile, check_set, context=None, clock=time.monotonic):
        super().__init__('big_ros2_preflight', context=context)
        self.site = site
        self.profile = profile
        self.check_set = check_set
        self._clock = clock
        self.arrivals = {
            key: deque(maxlen=ARRIVAL_WINDOW)
            for key in ('clock', 'scan', 'odom', 'joints', 'image')
        }
        self.scan_msg = None
        self.odom_frames = None
        self.joint_count = None
        self.map_msg = None
        self.image_msg = None
        self.image_received_at = None
        self.battery_value = None
        self.battery_received_at = None
        self.lifecycle_states = {}
        self.lifecycle_pending = set()
        self._lifecycle_queried_at = {}

        topics = profile.topics
        if profile.sensors.require_clock:
            self.create_subscription(
                Clock, topics.clock, self._mark_arrival('clock'), 10)
        self.create_subscription(
            LaserScan, topics.scan, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, topics.odom, self._on_odom, 10)
        if topics.joints:
            self.create_subscription(JointState, topics.joints, self._on_joints, 10)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, latched)
        if check_set == 'patrol' and profile.runtime.providers.capture == 'camera_topic':
            self.create_subscription(
                Image, topics.camera, self._on_image, qos_profile_sensor_data)
        if self._checks_battery() and topics.battery:
            self.create_subscription(
                BatteryState, topics.battery, self._on_battery, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        lifecycle_names = ('slam_toolbox',) if check_set == 'mapping' else tuple(
            dict.fromkeys((*profile.nav2.lifecycle_nodes, 'amcl')))
        self.lifecycle_clients = {
            name: self.create_client(GetState, f'/{name.strip("/")}/get_state')
            for name in lifecycle_names
        }
        self.nav_client = (
            ActionClient(self, NavigateToPose, 'navigate_to_pose')
            if check_set == 'patrol' else None
        )

    def _checks_battery(self):
        if self.check_set != 'patrol':
            return False
        low_battery = self.site.task.policy.low_battery
        return (low_battery is not None
                and self.profile.runtime.providers.battery == 'battery_topic')

    def _mark_arrival(self, key):
        def on_message(_message):
            self.arrivals[key].append(self._clock())
        return on_message

    def _on_scan(self, message):
        self.scan_msg = message
        self.arrivals['scan'].append(self._clock())

    def _on_odom(self, message):
        self.odom_frames = (message.header.frame_id, message.child_frame_id)
        self.arrivals['odom'].append(self._clock())

    def _on_joints(self, message):
        self.joint_count = len(message.name)
        self.arrivals['joints'].append(self._clock())

    def _on_map(self, message):
        self.map_msg = message

    def _on_image(self, message):
        self.image_msg = message
        self.image_received_at = self._clock()
        self.arrivals['image'].append(self.image_received_at)

    def _on_battery(self, message):
        self.battery_value = message.percentage
        self.battery_received_at = self._clock()

    def poll_lifecycle(self):
        now = self._clock()
        for name, client in self.lifecycle_clients.items():
            if name in self.lifecycle_pending or not client.service_is_ready():
                continue
            if self.lifecycle_states.get(name) == 3:
                continue
            last = self._lifecycle_queried_at.get(name)
            if last is not None and now - last < LIFECYCLE_REQUERY_S:
                continue
            self.lifecycle_pending.add(name)
            self._lifecycle_queried_at[name] = now
            client.call_async(GetState.Request()).add_done_callback(
                partial(self._on_lifecycle_state, name))

    def _on_lifecycle_state(self, name, future):
        self.lifecycle_pending.discard(name)
        try:
            self.lifecycle_states[name] = future.result().current_state.id
        except Exception as exc:
            self.get_logger().warning(
                f'查询 /{name}/get_state 失败，稍后重试：{type(exc).__name__}: {exc}')

    def _lookup_map_base(self):
        try:
            self.tf_buffer.lookup_transform(
                self.profile.frames.map, self.profile.frames.base, Time())
            return True
        except TransformException:
            return False

    def _tf_result(self):
        if self.check_set == 'patrol':
            can_transform = self._lookup_map_base()
            target = self.profile.frames.base
        else:
            try:
                can_transform = self.tf_buffer.can_transform(
                    self.profile.frames.scan, self.profile.frames.map, Time())
            except TransformException:
                can_transform = False
            target = self.profile.frames.scan
        return tf_result(
            can_transform, self.profile.frames.map, target, self.profile.frames.odom)

    def _recent(self, key, min_rate_hz):
        return recent_stamps(list(self.arrivals[key]), self._clock(), min_rate_hz)

    def _common_results(self):
        results = []
        sensors = self.profile.sensors
        if sensors.require_clock:
            results.append(clock_result(
                self._recent('clock', sensors.clock_min_rate_hz), self.profile))
        results.extend([
            scan_result(
                self.scan_msg,
                self._recent('scan', sensors.scan_min_rate_hz),
                self.profile),
            odom_result(
                *(self.odom_frames or (None, None)),
                self._recent('odom', sensors.odom_min_rate_hz),
                self.profile),
        ])
        if self.profile.topics.joints:
            results.append(joints_result(
                self.joint_count,
                self._recent('joints', sensors.joints_min_rate_hz),
                self.profile))
        return results

    def evaluate(self):
        results = self._common_results()
        if self.check_set == 'patrol':
            if self.profile.runtime.providers.capture == 'camera_topic':
                age = (None if self.image_received_at is None
                       else self._clock() - self.image_received_at)
                results.append(camera_result(
                    self.image_msg,
                    self._recent('image', self.profile.sensors.camera_min_rate_hz),
                    self.profile, age,
                    self.site.task.policy.capture.image_timeout_s))
        results.extend([self._tf_result(), map_result(self.map_msg, self.profile)])
        if self.check_set == 'mapping':
            results.append(lifecycle_state_result(
                'SLAM', '/slam_toolbox/get_state',
                self.lifecycle_states.get('slam_toolbox')))
        else:
            results.extend([
                lifecycle_state_result(
                    '定位（AMCL）', '/amcl/get_state',
                    self.lifecycle_states.get('amcl')),
                lifecycle_result(
                    self.lifecycle_states, self.profile.nav2.lifecycle_nodes),
                action_result(self.nav_client.server_is_ready()),
            ])
            if self._checks_battery():
                age = (None if self.battery_received_at is None
                       else self._clock() - self.battery_received_at)
                results.append(battery_result(
                    self.battery_value, age, self.profile.sensors.battery_timeout_s))
        publishers = self.get_publishers_info_by_topic(self.profile.topics.cmd_vel)
        results.append(cmd_vel_type_result(
            publishers, self.profile.topics.cmd_vel_type,
            require_publisher=self.check_set == 'patrol',
            topic=self.profile.topics.cmd_vel))
        return results


def load_for_check(site_ref, check_set):
    site = load_site_and_profile(site_ref)
    if check_set == 'mapping':
        site.profile.require('mapping')
    else:
        site.profile.require('navigation')
        site.profile.require('patrol')
        site.require_task()
        site.require_map_file()
    return site


def report(results, elapsed, timeout, check_set):
    lines = [f'---------------- {check_set} 体检 ----------------']
    lines.extend(
        f'[{"PASS" if result.ok else "FAIL"}] {result.name}：{result.detail}'
        for result in results)
    failed = [result for result in results if not result.ok]
    if failed:
        lines.append(
            f'{check_set} 体检未通过（等了 {timeout:g} s）：{len(failed)} 项没过。'
            '请按上面的失败原因排查')
    else:
        lines.append(
            f'{check_set} 体检通过（用时 {elapsed:.1f} s）：{len(results)} 项全部正常')
    return not failed, lines


def run_check(site_ref, check_set, timeout):
    try:
        site = load_for_check(site_ref, check_set)
    except ConfigError as exc:
        print(f'加载 site 配置失败：{exc}', file=sys.stderr)
        return EXIT_FAIL
    context = rclpy.Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    try:
        node = Preflight(site, site.profile, check_set, context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        started = time.monotonic()
        deadline = started + timeout
        next_progress = started + PROGRESS_INTERVAL_S
        while context.ok():
            executor.spin_once(timeout_sec=SPIN_TIMEOUT_S)
            node.poll_lifecycle()
            results = node.evaluate()
            elapsed = time.monotonic() - started
            if all(result.ok for result in results):
                print('\n'.join(report(results, elapsed, timeout, check_set)[1]), flush=True)
                return EXIT_OK
            now = time.monotonic()
            if now >= deadline:
                print('\n'.join(report(results, elapsed, timeout, check_set)[1]), flush=True)
                return EXIT_FAIL
            if now >= next_progress:
                passed = sum(result.ok for result in results)
                print(f'体检等待中：已等 {elapsed:.0f} s，{passed}/{len(results)} 项通过',
                      flush=True)
                next_progress = now + PROGRESS_INTERVAL_S
        print('体检中断：ROS 上下文已关闭', file=sys.stderr)
        return EXIT_FAIL
    except KeyboardInterrupt:
        print('体检被 Ctrl-C 中断，没有下结论', file=sys.stderr)
        return EXIT_FAIL
    finally:
        if executor is not None:
            executor.remove_node(node)
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.try_shutdown()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='big_ros2 generic preflight')
    parser.add_argument('--site', default=os.environ.get('BIG_ROS2_SITE'))
    parser.add_argument('--check-set', choices=('mapping', 'patrol'), default='mapping')
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_S)
    argv = sys.argv[1:] if argv is None else argv
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None):
    args = parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        print('--timeout 必须是有限数字且必须大于 0', file=sys.stderr)
        return EXIT_FAIL
    return run_check(args.site, args.check_set, args.timeout)


if __name__ == '__main__':
    sys.exit(main())
