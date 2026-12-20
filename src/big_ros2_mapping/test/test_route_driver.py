"""route_driver：路线解析、速度上限、Twist/TwistStamped 构造，以及被 Ctrl-C 中断时的停车。"""
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor

from big_ros2_mapping import route_driver


def profile(cmd_vel_type='Twist'):
    return SimpleNamespace(
        use_sim_time=True,
        frames=SimpleNamespace(base='site_base'),
        topics=SimpleNamespace(
            odom='/site/odom', cmd_vel='/site/cmd_vel',
            cmd_vel_type=cmd_vel_type),
        motion=SimpleNamespace(
            max_linear_speed_mps=0.5, max_angular_speed_rps=1.9),
        sensors=SimpleNamespace(odom_min_rate_hz=10.0),
    )


def write_route(tmp_path, **overrides):
    data = {
        'linear_speed': 0.25,
        'angular_speed': 0.8,
        'heading_tolerance': 0.08,
        'segment_timeout': 300.0,
        'odom_timeout': 15.0,
        'segments': [
            {'type': 'turn', 'target': -1.5708},
            {'type': 'drive_y', 'target': 0.0, 'heading': -1.5708},
        ],
    }
    data.update(overrides)
    path = tmp_path / 'route.yaml'
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    return path


def test_load_route_parses_segments_and_speeds(tmp_path):
    path = write_route(tmp_path)
    route = route_driver.load_route(path, profile())
    assert route['linear_speed'] == 0.25
    assert route['segments'][0] == {'type': 'turn', 'target': -1.5708}
    assert route['segments'][1]['heading'] == -1.5708


def test_load_route_rejects_speed_over_profile_limit(tmp_path):
    path = write_route(tmp_path, linear_speed=0.6)
    with pytest.raises(ValueError, match='linear_speed'):
        route_driver.load_route(path, profile())
    path = write_route(tmp_path, angular_speed=2.0)
    with pytest.raises(ValueError, match='angular_speed'):
        route_driver.load_route(path, profile())


def test_load_route_rejects_empty_or_invalid_segments(tmp_path):
    with pytest.raises(ValueError, match='segments'):
        route_driver.load_route(write_route(tmp_path, segments=[]), profile())
    bad = write_route(tmp_path, segments=[{'type': 'drive_x', 'target': 1.0}])
    with pytest.raises(ValueError, match='heading'):
        route_driver.load_route(bad, profile())
    bad = write_route(tmp_path, segments=[{'type': 'jump', 'target': 1.0}])
    with pytest.raises(ValueError, match='type'):
        route_driver.load_route(bad, profile())


def test_load_route_requires_all_timing_and_speed_fields(tmp_path):
    path = write_route(tmp_path)
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    del data['odom_timeout']
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    with pytest.raises(ValueError, match='odom_timeout'):
        route_driver.load_route(path, profile())


def test_build_command_plain_twist():
    message = route_driver.build_command('Twist', 'site_base', None, 0.2, -0.4)
    assert isinstance(message, Twist)
    assert message.linear.x == 0.2
    assert message.angular.z == -0.4


def test_build_command_twist_stamped_fills_header_and_stamp():
    stamp = Time(sec=12, nanosec=34)
    message = route_driver.build_command(
        'TwistStamped', 'site_base', stamp, 0.2, -0.4)
    assert isinstance(message, TwistStamped)
    assert message.header.frame_id == 'site_base'
    assert message.header.stamp.sec == 12
    assert message.header.stamp.nanosec == 34
    assert message.twist.linear.x == 0.2
    assert message.twist.angular.z == -0.4


def test_main_requires_route_and_site(tmp_path):
    assert route_driver.main([]) == 2
    assert route_driver.main(['--site', str(tmp_path / 'site.yaml')]) == 2


# 子进程里跑真实的 main()：信号处理是进程级的，不能在 pytest 自己的进程里测。
# site 加载需要已安装的适配器，与本测试无关，这里换成一份最小的 profile。
SIGINT_DRIVER_SCRIPT = """
import signal
import sys
from types import SimpleNamespace
from big_ros2_mapping import route_driver

profile = SimpleNamespace(
    use_sim_time=False,
    frames=SimpleNamespace(base='site_base'),
    topics=SimpleNamespace(odom='/site/odom', cmd_vel='/site/cmd_vel', cmd_vel_type='Twist'),
    motion=SimpleNamespace(max_linear_speed_mps=0.5, max_angular_speed_rps=1.9),
    sensors=SimpleNamespace(odom_min_rate_hz=10.0))
route_driver.load_site_and_profile = lambda ref: SimpleNamespace(profile=profile)
if sys.argv[2] == 'ignored':
    # 等价于从忽略 SIGINT 的父进程启动（非交互 shell 的后台任务就是这种）
    signal.signal(signal.SIGINT, signal.SIG_IGN)
sys.exit(route_driver.main(['--site', 'unused', '--route', sys.argv[1]]))
"""


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def odometry():
    message = Odometry()
    message.header.frame_id = 'odom'
    message.child_frame_id = 'site_base'
    message.pose.pose.orientation.w = 1.0
    return message


@pytest.mark.parametrize('inherited_sigint', ['default', 'ignored'])
def test_main_publishes_stop_and_exits_cleanly_on_sigint(
        tmp_path, ros_context, inherited_sigint):
    route_path = write_route(tmp_path)
    driver = subprocess.Popen(
        [sys.executable, '-c', SIGINT_DRIVER_SCRIPT, str(route_path), inherited_sigint],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        start_new_session=True)
    helper = rclpy.create_node('test_route_driver_helper')
    odom_pub = helper.create_publisher(Odometry, '/site/odom', 10)
    commands = []
    helper.create_subscription(
        Twist, '/site/cmd_vel',
        lambda message: commands.append((message.linear.x, message.angular.z)), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(helper)

    def record_for(seconds):
        """一边继续发里程计，一边录驱动下发的速度指令。"""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            odom_pub.publish(odometry())
            executor.spin_once(timeout_sec=0.02)

    try:
        # 持续发里程计直到驱动开始下发速度（启动等待上限是路线里的 odom_timeout=15 s）
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and not any(commands):
            odom_pub.publish(odometry())
            executor.spin_once(timeout_sec=0.02)
        assert any(commands), '驱动没有下发过速度指令'
        record_for(0.3)
        moving = [index for index, command in enumerate(commands) if command != (0.0, 0.0)]
        assert moving
        driver.send_signal(signal.SIGINT)     # 等价于终端里的 Ctrl-C
        record_for(2.0)
        try:
            stdout, stderr = driver.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            driver.kill()
            driver.communicate()
            stdout, stderr = '', '收到 SIGINT 之后驱动还没有退出'
    finally:
        if driver.poll() is None:
            driver.kill()
            driver.communicate()
        executor.remove_node(helper)
        executor.shutdown()
        helper.destroy_node()

    assert commands[moving[-1] + 1:], '中断后没有收到任何停车指令'
    assert all(command == (0.0, 0.0) for command in commands[moving[-1] + 1:])
    assert driver.returncode == 1, stdout + stderr
    assert '用户中断，停车' in stderr         # rclpy 日志走 stderr
    assert 'RCLError' not in stderr and 'Traceback' not in stderr, stderr
    assert stdout == ''


class FakeClock:
    def __init__(self, value=100.0):
        self.value = value

    def __call__(self):
        return self.value


def make_driver(tmp_path, clock):
    route = route_driver.load_route(write_route(tmp_path), profile())
    return route_driver.RouteDriver(route, profile(), clock=clock)


def test_odom_loss_stops_route_driver_and_fails_the_route(tmp_path, monkeypatch, capfd):
    clock = FakeClock()
    driver = make_driver(tmp_path, clock)
    published = []
    monkeypatch.setattr(
        driver, '_publish', lambda linear, angular: published.append((linear, angular)))
    try:
        driver._on_odom(odometry())              # 节点时钟 100.0
        clock.value = 100.9
        driver._tick()
        assert published[-1] == (0.0, -0.8)      # 第一段是原地转向：0.9 s 没有新里程计，还在转
        clock.value = 101.0
        driver._tick()
        assert published[-1] == (0.0, -0.8)      # 恰好等于有效期（10 Hz → 1.0 s）仍不算断流
        clock.value = 101.01
        driver._tick()
    finally:
        driver.destroy_node()
    assert published[-1] == (0.0, 0.0)
    assert driver.failed and driver.done
    assert driver.segment_index == 0
    assert '里程计中断' in ''.join(capfd.readouterr())


def test_fresh_odom_keeps_route_driver_running(tmp_path, monkeypatch):
    clock = FakeClock()
    driver = make_driver(tmp_path, clock)
    published = []
    monkeypatch.setattr(
        driver, '_publish', lambda linear, angular: published.append((linear, angular)))
    try:
        for _ in range(50):                      # 5 s，远超有效期，但每 0.1 s 都有新里程计
            clock.value += 0.1
            driver._on_odom(odometry())
            driver._tick()
    finally:
        driver.destroy_node()
    assert not driver.done and not driver.failed
    assert published and all(command == (0.0, -0.8) for command in published)
