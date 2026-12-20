import math
import threading
import time
from types import SimpleNamespace

from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import BatteryState, Image
from tf2_ros import TransformException

from big_ros2_ros.topic_sampler import TopicSampler


class FakeClock:
    def __init__(self):
        self.value = 10.0

    def __call__(self):
        return self.value


def profile(capture='camera_topic', battery='/battery', odom_min_rate_hz=10.0):
    return SimpleNamespace(
        topics=SimpleNamespace(odom='/odom', camera='/camera', battery=battery),
        sensors=SimpleNamespace(
            battery_timeout_s=5.0, odom_min_rate_hz=odom_min_rate_hz),
        runtime=SimpleNamespace(providers=SimpleNamespace(capture=capture)),
    )


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros_context, request):
    node = rclpy.create_node(f'test_topic_sampler_{request.node.name}')
    yield node
    node.destroy_node()


def subscribed_topics(node):
    return [subscription.topic_name for subscription in node.subscriptions]


def test_optional_subscriptions_follow_provider_and_nonempty_topics(node):
    sampler = TopicSampler(node, profile(capture='none', battery=''))
    assert '/odom' in subscribed_topics(node)
    assert '/camera' not in subscribed_topics(node)
    assert '/battery' not in subscribed_topics(node)
    assert sampler.latest_image() is None
    assert sampler.battery_percent() is None


def test_camera_and_battery_subscriptions_are_created_when_enabled(node):
    TopicSampler(node, profile())
    assert '/camera' in subscribed_topics(node)
    assert '/battery' in subscribed_topics(node)


def test_odom_and_image_callbacks_publish_lock_protected_snapshots(node):
    clock = FakeClock()
    sampler = TopicSampler(node, profile(), clock=clock)
    odom = Odometry()
    odom.twist.twist.linear.x = -0.15
    odom.twist.twist.angular.z = 0.25
    sampler._on_odom(odom)
    assert sampler.linear_speed() == -0.15
    assert sampler.angular_speed() == 0.25

    assert sampler.image_age() is None and not sampler.image_fresh(5.0)
    image = Image()
    image.height = 1
    sampler._on_image(image)
    assert sampler.latest_image() is image
    assert sampler.image_age() == 0.0 and sampler.image_fresh(5.0)
    clock.value = 15.0
    assert sampler.image_age() == 5.0 and sampler.image_fresh(5.0)
    clock.value = 15.01
    assert not sampler.image_fresh(5.0)
    assert sampler.latest_image() is image


def test_odom_speed_snapshot_expires_without_new_messages(node):
    clock = FakeClock()
    sampler = TopicSampler(node, profile(), clock=clock)   # 10 Hz → 有效期 1.0 s
    odom = Odometry()
    odom.twist.twist.linear.x = 0.3
    sampler._on_odom(odom)
    clock.value += 1.0                 # 恰好等于有效期仍然有效
    assert sampler.linear_speed() == 0.3 and sampler.angular_speed() == 0.0
    clock.value += 0.01                # 里程计断流：旧速度不能当成“现在的速度”
    assert sampler.linear_speed() is None and sampler.angular_speed() is None
    fresh = Odometry()
    fresh.twist.twist.linear.x = -0.2
    sampler._on_odom(fresh)
    assert sampler.linear_speed() == -0.2


def test_odom_speed_window_follows_profile_minimum_rate(node):
    clock = FakeClock()
    slow = TopicSampler(node, profile(odom_min_rate_hz=1.0), clock=clock)
    odom = Odometry()
    odom.twist.twist.linear.x = 0.3
    slow._on_odom(odom)
    clock.value += 2.0                 # 1 Hz 的里程计：有效期放宽到 3 个周期 = 3.0 s
    assert slow.linear_speed() == 0.3
    clock.value += 1.01
    assert slow.linear_speed() is None


def test_battery_callback_converts_valid_values_and_rejects_invalid(node):
    clock = FakeClock()
    sampler = TopicSampler(node, profile(), clock=clock)
    message = BatteryState()
    message.percentage = 0.725
    sampler._on_battery(message)
    assert sampler.battery_percent() == pytest.approx(72.5)
    clock.value = 15.1
    assert sampler.battery_percent() is None

    for invalid in (float('nan'), float('inf'), -0.01, 1.01):
        clock.value = 20.0
        message.percentage = 0.5
        sampler._on_battery(message)
        assert sampler.battery_percent() == 50.0
        message.percentage = invalid
        sampler._on_battery(message)
        assert math.isfinite(invalid) is False or sampler.battery_percent() is None
        assert sampler.battery_percent() is None


class FakeBuffer:
    def __init__(self, error=None):
        self.error = error
        self.calls = []

    def lookup_transform(self, map_frame, base_frame, time_arg):
        self.calls.append((threading.get_ident(), map_frame, base_frame, time_arg))
        if self.error is not None:
            raise self.error
        transform = SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=4.0, y=-3.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.5, w=0.5),
            ))
        return transform


def wait_for_request(sampler):
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        with sampler._lock:
            if sampler._pose_request is not None:
                return True
        time.sleep(0.01)
    return False


def test_lookup_pose_is_executed_only_by_executor_timer_callback(node):
    sampler = TopicSampler(node, profile())
    fake = FakeBuffer()
    sampler._tf_buffer = fake
    results = []
    worker = threading.Thread(
        target=lambda: results.append(sampler.lookup_pose('map', 'base', 2.0)))
    worker.start()
    assert wait_for_request(sampler)
    time.sleep(0.02)
    assert fake.calls == [] and results == []
    sampler._process_pose_request()
    worker.join(1.0)
    assert not worker.is_alive()
    assert fake.calls[0][0] == threading.get_ident()
    assert fake.calls[0][1:3] == ('map', 'base')
    assert results[0].error is None
    assert results[0].pose == {
        'frame_id': 'map', 'x': 4.0, 'y': -3.0,
        'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.5, 'w': 0.5},
    }


def test_lookup_pose_returns_tf_errors_to_worker(node):
    sampler = TopicSampler(node, profile())
    sampler._tf_buffer = FakeBuffer(TransformException('not connected'))
    results = []
    worker = threading.Thread(target=lambda: results.append(sampler.lookup_pose('map', 'base')))
    worker.start()
    assert wait_for_request(sampler)
    sampler._process_pose_request()
    worker.join(1.0)
    assert not worker.is_alive()
    assert results[0].pose is None and 'not connected' in results[0].error


def test_lookup_pose_timeout_returns_error_without_touching_buffer(node):
    sampler = TopicSampler(node, profile())
    fake = FakeBuffer()
    sampler._tf_buffer = fake
    result = sampler.lookup_pose('map', 'base', timeout_s=0.03)
    assert result.pose is None and '超时' in result.error
    assert fake.calls == []
    with sampler._lock:
        assert sampler._pose_request is None
