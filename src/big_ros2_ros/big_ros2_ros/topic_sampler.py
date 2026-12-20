"""ROS subscriptions and executor-thread TF bridge implementing core Sampler."""
import threading
import time

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, Image
from tf2_ros import Buffer, TransformListener

from big_ros2_core.sampler import PoseLookup, odom_stale_after_s
from .preflight_rules import normalized_battery


POSE_POLL_S = 0.1


class TopicSampler:
    def __init__(self, node, profile, clock=time.monotonic):
        self._node = node
        self._clock = clock
        self._battery_timeout_s = profile.sensors.battery_timeout_s
        self._speed_stale_after_s = odom_stale_after_s(profile.sensors.odom_min_rate_hz)
        self._lock = threading.Lock()
        self._image = None
        self._image_received_at = None
        self._speeds = None             # (linear, angular, 收到时刻)
        self._battery_value = None
        self._battery_received_at = None
        self._pose_request = None

        topics = profile.topics
        node.create_subscription(Odometry, topics.odom, self._on_odom, 10)
        if profile.runtime.providers.capture == 'camera_topic':
            node.create_subscription(
                Image, topics.camera, self._on_image, qos_profile_sensor_data)
        if topics.battery:
            node.create_subscription(
                BatteryState, topics.battery, self._on_battery, qos_profile_sensor_data)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)
        self._pose_timer = node.create_timer(POSE_POLL_S, self._process_pose_request)

    def _on_odom(self, message):
        twist = message.twist.twist
        with self._lock:
            self._speeds = (twist.linear.x, twist.angular.z, self._clock())

    def _on_image(self, message):
        with self._lock:
            self._image = message
            self._image_received_at = self._clock()

    def _on_battery(self, message):
        value = normalized_battery(message.percentage)
        with self._lock:
            self._battery_value = value
            self._battery_received_at = self._clock()

    def linear_speed(self):
        speeds = self._fresh_speeds()
        return None if speeds is None else speeds[0]

    def angular_speed(self):
        speeds = self._fresh_speeds()
        return None if speeds is None else speeds[1]

    def _fresh_speeds(self):
        with self._lock:
            if self._speeds is None:
                return None
            linear, angular, received_at = self._speeds
            if self._clock() - received_at > self._speed_stale_after_s:
                return None            # 里程计断流：旧速度不能当成“现在的速度”
            return linear, angular

    def image_age(self):
        with self._lock:
            if self._image_received_at is None:
                return None
            return self._clock() - self._image_received_at

    def image_fresh(self, timeout_s):
        age = self.image_age()
        return age is not None and age <= timeout_s

    def latest_image(self):
        with self._lock:
            return self._image

    def battery_percent(self):
        with self._lock:
            if self._battery_value is None or self._battery_received_at is None:
                return None
            if self._clock() - self._battery_received_at > self._battery_timeout_s:
                return None
            return self._battery_value

    def lookup_pose(self, map_frame, base_frame, timeout_s=3.0):
        """Post a TF request; only the executor timer may touch the Buffer."""
        if timeout_s <= 0:
            return PoseLookup(pose=None, error='TF 查询 timeout_s 必须大于 0')
        request = {
            'map_frame': map_frame,
            'base_frame': base_frame,
            'event': threading.Event(),
            'result': None,
        }
        with self._lock:
            if self._pose_request is not None:
                return PoseLookup(pose=None, error='另一个 TF 查询仍在进行')
            self._pose_request = request
        if not request['event'].wait(timeout_s):
            with self._lock:
                if self._pose_request is request:
                    self._pose_request = None
            return PoseLookup(pose=None, error=f'TF 查询超时（{timeout_s:g} s）')
        return request['result']

    def _process_pose_request(self):
        with self._lock:
            request = self._pose_request
        if request is None:
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                request['map_frame'], request['base_frame'], Time())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            result = PoseLookup(pose={
                'frame_id': request['map_frame'],
                'x': translation.x,
                'y': translation.y,
                'orientation': {
                    'x': rotation.x, 'y': rotation.y,
                    'z': rotation.z, 'w': rotation.w,
                },
            })
        except Exception as exc:  # TF errors are data for the waiting patrol thread.
            result = PoseLookup(pose=None, error=f'{type(exc).__name__}: {exc}')
        with self._lock:
            if self._pose_request is request:
                self._pose_request = None
            request['result'] = result
        request['event'].set()
