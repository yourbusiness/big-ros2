"""In-process fake Nav2 action server and sensors for patrol client tests."""
import threading
import time

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import TransformBroadcaster
import yaml

from big_ros2_core.pose_utils import yaw_to_quaternion

ACTION_NAME = '/navigate_to_pose'
CAMERA_TOPIC = '/camera/image_raw'
IMAGE_WIDTH, IMAGE_HEIGHT = 4, 3
IMAGE_PIXELS = bytes((index * 5) % 256 for index in range(IMAGE_WIDTH * IMAGE_HEIGHT * 3))
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


class FakeNav2(Node):
    def __init__(self):
        super().__init__('fake_nav2')
        self.delay_s = 0.02
        self.cancelled = 0
        self._lock = threading.Lock()
        self._server = ActionServer(
            self, NavigateToPose, ACTION_NAME, self._execute,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=lambda request: GoalResponse.ACCEPT,
            cancel_callback=lambda request: CancelResponse.ACCEPT)

    def _execute(self, goal_handle):
        deadline = time.monotonic() + self.delay_s
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                with self._lock:
                    self.cancelled += 1
                goal_handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.01)
        goal_handle.succeed()
        return NavigateToPose.Result()

    def shutdown(self):
        if self._server is not None:
            self._server.destroy()
            self._server = None


class FakeSensors(Node):
    def __init__(self):
        super().__init__('fake_sensors')
        self.speed = (0.0, 0.0)
        self.pose = (0.0, 0.0, 0.0)
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._image_pub = self.create_publisher(
            Image, CAMERA_TOPIC, qos_profile_sensor_data)
        self._tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(0.05, self._publish_odom)
        self.create_timer(0.05, self._publish_tf)
        self.create_timer(0.2, self._publish_image)

    def _publish_odom(self):
        msg = Odometry()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.twist.twist.linear.x = self.speed[0]
        msg.twist.twist.angular.z = self.speed[1]
        self._odom_pub.publish(msg)

    def _publish_image(self):
        msg = Image()
        msg.header.frame_id = 'camera'
        msg.height, msg.width = IMAGE_HEIGHT, IMAGE_WIDTH
        msg.encoding, msg.step = 'rgb8', IMAGE_WIDTH * 3
        msg.data = IMAGE_PIXELS
        self._image_pub.publish(msg)

    def _publish_tf(self):
        x, y, yaw = self.pose
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)


class FakeWorld:
    def __init__(self):
        self.nav2 = FakeNav2()
        self.sensors = FakeSensors()
        self._spinners = []

    def start(self):
        self._spin(self.nav2, MultiThreadedExecutor())
        self._spin(self.sensors, SingleThreadedExecutor())

    def _spin(self, node, executor):
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        self._spinners.append((node, executor, thread))

    def close(self):
        self.nav2.shutdown()
        for node, executor, thread in self._spinners:
            executor.shutdown(timeout_sec=5.0)
            thread.join(timeout=5.0)
        self.nav2.destroy_node()
        self.sensors.destroy_node()


def wait_for(condition, description, timeout_s=10.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.02)
    raise AssertionError(f'{timeout_s:g} 秒内没有等到：{description}')


def _write_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        yaml.safe_dump(data, allow_unicode=True, sort_keys=False),
        encoding='utf-8')


def write_site_files(target):
    """Write a self-contained generic site profile and assets into target."""
    target.mkdir(parents=True, exist_ok=True)
    _write_yaml(target / 'profile.yaml', {
        'name': 'generic_robot',
        'mode': 'sim',
        'runtime': {
            'adapter': 'generic_adapter',
            'providers': {
                'capture': 'camera_topic', 'measurements': 'synthetic',
                'battery': 'scripted', 'charging': 'timed',
            },
        },
        'frames': {
            'map': 'map', 'odom': 'odom', 'base': 'base_footprint',
            'scan': 'lidar', 'camera': 'camera',
        },
        'topics': {
            'scan': '/scan', 'odom': '/odom', 'joints': '',
            'camera': CAMERA_TOPIC, 'clock': '/clock',
            'cmd_vel': '/cmd_vel', 'cmd_vel_type': 'Twist', 'battery': '',
        },
        'sensors': {'require_clock': True},
        'lidar': {'range_min': 0.1, 'range_max': 10.0},
        'motion': {
            'robot_radius': 0.3, 'max_linear_speed_mps': 0.5,
            'max_angular_speed_rps': 1.0,
        },
        'nav2': {'distro': 'jazzy', 'lifecycle_nodes': ['amcl']},
        'capabilities': {
            'mapping': True, 'navigation': True,
            'patrol': True, 'safety': False,
        },
    })
    _write_yaml(target / 'dock.yaml', {'x': 9.4, 'y': 2.15, 'yaw': 0.0})
    _write_yaml(target / 'slam_params.yaml', {
        'slam_toolbox': {'ros__parameters': {
            'map_frame': 'map', 'odom_frame': 'odom',
            'base_frame': 'base_footprint', 'scan_topic': '/scan',
            'resolution': 0.05,
        }},
    })
    world = target / 'world' / 'world.sdf.xacro'
    world.parent.mkdir(parents=True, exist_ok=True)
    world.write_text('<!-- generic world -->\n', encoding='utf-8')
    map_yaml = target / 'map' / 'map.yaml'
    _write_yaml(map_yaml, {
        'image': 'map.pgm', 'resolution': 0.05, 'origin': [0.0, 0.0, 0.0],
    })
    (map_yaml.parent / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    _write_yaml(target / 'site.yaml', {
        'name': 'test_site',
        'mode': 'sim',
        'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml',
        'dock_yaml': 'dock.yaml',
        'task_config': 'task.yaml',
        'measurements': 'measurements.yaml',
        'slam_params': 'slam_params.yaml',
        'world': 'world/world.sdf.xacro',
    })


def copy_site_with_task(tmp_path, waypoints, *, low_battery=False,
                        charging_duration=0.05):
    """Create a self-contained generic site in tmp_path with the given task."""
    target = tmp_path / 'site'
    write_site_files(target)
    task = {
        'name': 'test_patrol',
        'frame_id': 'map',
        'waypoints': [
            {
                'name': name,
                'device': 'device_a',
                'pose': {'x': x, 'y': y, 'yaw': 0.0},
                'actions': list(actions),
            }
            for name, x, y, actions in waypoints
        ],
        'charging_point': {
            'name': 'charger',
            'pose': {'x': 9.4, 'y': 2.15, 'yaw': 0.0},
        },
        'policy': {
            'retry': {
                'max_retries': 1, 'server_wait_timeout_s': 10.0,
                'navigation_timeout_s': 5.0,
            },
            'capture': {
                'settle_timeout_s': 0.2, 'image_timeout_s': 2.0,
                'stable_linear_speed_mps': 0.03,
                'stable_angular_speed_rps': 0.05,
                'conditions': [
                    'motion_stable', 'image_fresh', 'illumination_range'],
                'illumination_min': 100.0, 'illumination_max': 1200.0,
                'exposure_gain_min': 0.25, 'exposure_gain_max': 4.0,
                'exposure_gain_step': 0.5,
            },
            'charging': {
                'duration_s': charging_duration, 'initial_percent': 35.0,
            },
        },
    }
    if low_battery:
        task['policy']['low_battery'] = {
            'after_waypoint': waypoints[0][0],
            'battery_percent': 15.0,
            'threshold_percent': 20.0,
        }
    measurements = {}
    for name, _x, _y, _actions in waypoints:
        measurements[name] = {
            'illumination_lux': 200.0,
            'ranges': {
                'temperature_c': {'min': 30.0, 'max': 55.0, 'digits': 2},
                'vibration_mm_s': {'min': 1.0, 'max': 5.0, 'digits': 3},
                'pressure_mpa': {'min': 0.45, 'max': 0.65, 'digits': 3},
            },
        }
    _write_yaml(target / 'task.yaml', task)
    _write_yaml(target / 'measurements.yaml', measurements)
    return target / 'site.yaml'
