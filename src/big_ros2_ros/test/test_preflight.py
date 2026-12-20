from types import SimpleNamespace

import pytest
import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState

from big_ros2_ros import preflight
from big_ros2_ros.preflight import Preflight
from big_ros2_ros.preflight_rules import CheckResult


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        return self.value


def make_profile(capture='camera_topic', battery='battery_topic'):
    return SimpleNamespace(
        topics=SimpleNamespace(
            clock='/clock', scan='/scan', odom='/odom', joints='/joint_states',
            camera='/camera', battery='/battery', cmd_vel='/cmd_vel',
            cmd_vel_type='Twist'),
        frames=SimpleNamespace(map='map', odom='odom', base='base', scan='lidar'),
        sensors=SimpleNamespace(
            require_clock=True, clock_min_rate_hz=5.0, scan_min_rate_hz=5.0,
            scan_min_valid_ratio=0.3, scan_expected_points=0,
            odom_min_rate_hz=10.0, joints_min_rate_hz=5.0,
            joints_expected_count=0, camera_min_rate_hz=1.0,
            camera_encoding='rgb8', map_resolution=0.05, battery_timeout_s=5.0),
        runtime=SimpleNamespace(providers=SimpleNamespace(
            capture=capture, battery=battery)),
        nav2=SimpleNamespace(lifecycle_nodes=('map_server', 'planner_server')),
        required=[],
        require=lambda capability: None,
    )


def make_site(profile, low_battery=True):
    task = SimpleNamespace(policy=SimpleNamespace(
        capture=SimpleNamespace(image_timeout_s=5.0),
        low_battery=SimpleNamespace() if low_battery else None,
    ))
    return SimpleNamespace(profile=profile, task=task)


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def cleanup_nodes(ros_context):
    nodes = []
    yield nodes
    for node in nodes:
        node.destroy_node()


def make_preflight(nodes, check_set='mapping', profile=None, site=None, clock=None):
    profile = profile or make_profile()
    node = Preflight(
        site or make_site(profile), profile, check_set,
        clock=clock or FakeClock())
    nodes.append(node)
    return node


def test_mapping_omits_camera_battery_and_empty_joint_subscriptions(cleanup_nodes):
    profile = make_profile()
    profile.topics.joints = ''
    node = make_preflight(cleanup_nodes, profile=profile)
    topics = [sub.topic_name for sub in node.subscriptions]
    assert '/scan' in topics and '/odom' in topics and '/map' in topics
    assert '/joint_states' not in topics
    assert '/camera' not in topics and '/battery' not in topics
    assert [result.name for result in node.evaluate()] == [
        '仿真时钟', '激光雷达', '里程计', 'TF', '地图', 'SLAM', 'cmd_vel 类型']


def test_patrol_has_expected_checks_and_uses_map_to_base(cleanup_nodes, monkeypatch):
    node = make_preflight(cleanup_nodes, check_set='patrol')
    calls = []
    monkeypatch.setattr(node, '_lookup_map_base', lambda: calls.append(('map', 'base')) or False)
    results = node.evaluate()
    assert calls == [('map', 'base')]
    assert [result.name for result in results] == [
        '仿真时钟', '激光雷达', '里程计', '关节状态', '相机', 'TF', '地图',
        '定位（AMCL）', 'Nav2 生命周期', 'Nav2 动作服务器', '电池', 'cmd_vel 类型']
    assert not results[-1].ok  # Patrol cannot skip a missing cmd_vel publisher.


def test_patrol_omits_unused_camera_and_battery(cleanup_nodes):
    profile = make_profile(capture='none', battery='scripted')
    site = make_site(profile, low_battery=False)
    node = make_preflight(cleanup_nodes, check_set='patrol', profile=profile, site=site)
    names = [result.name for result in node.evaluate()]
    assert '相机' not in names and '电池' not in names
    topics = [sub.topic_name for sub in node.subscriptions]
    assert '/camera' not in topics


def test_lifecycle_clients_cover_slam_or_amcl_and_nav2(cleanup_nodes):
    mapping = make_preflight(cleanup_nodes)
    patrol = make_preflight(cleanup_nodes, check_set='patrol')
    assert set(mapping.lifecycle_clients) == {'slam_toolbox'}
    assert set(patrol.lifecycle_clients) == {'map_server', 'planner_server', 'amcl'}


def test_stopped_streams_fail_after_stale_window(cleanup_nodes):
    clock = FakeClock()
    node = make_preflight(cleanup_nodes, profile=make_profile(), clock=clock)
    stamps = [index * 0.1 for index in range(10)]
    for key in ('clock', 'scan', 'odom', 'joints'):
        node.arrivals[key].extend(stamps)
    node.scan_msg = SimpleNamespace(
        header=SimpleNamespace(frame_id='lidar'),
        ranges=[5.0] * 10, range_min=0.1, range_max=10.0)
    node.odom_frames = ('odom', 'base')
    node.joint_count = 2
    before = {result.name: result.ok for result in node.evaluate()}
    for name in ('仿真时钟', '激光雷达', '里程计', '关节状态'):
        assert before[name] is True, name
    clock.value = 10.0
    after = {result.name: result.ok for result in node.evaluate()}
    for name in ('仿真时钟', '激光雷达', '里程计', '关节状态'):
        assert after[name] is False, name


class FakeClient:
    def __init__(self, owner, name):
        self.owner = owner
        self.name = name
        self.calls = 0

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls += 1
        future = rclpy.task.Future()
        response = GetState.Response()
        response.current_state = State(id=self.owner.states[self.name])
        future.set_result(response)
        return future


def test_lifecycle_requeries_inactive_node_after_interval(cleanup_nodes):
    clock = FakeClock()
    node = make_preflight(cleanup_nodes, clock=clock)
    node.states = {'slam_toolbox': 2}
    client = FakeClient(node, 'slam_toolbox')
    node.lifecycle_clients = {'slam_toolbox': client}
    node.poll_lifecycle()
    assert node.lifecycle_states['slam_toolbox'] == 2 and client.calls == 1
    node.poll_lifecycle()
    assert client.calls == 1
    clock.value = 1.1
    node.states['slam_toolbox'] = 3
    node.poll_lifecycle()
    assert node.lifecycle_states['slam_toolbox'] == 3 and client.calls == 2


def test_parse_args_strips_ros_arguments_and_validates_timeout(capsys):
    args = preflight.parse_args([
        '--site', '/tmp/site.yaml', '--check-set', 'patrol', '--timeout', '12',
        '--ros-args', '-r', '__node:=preflight'])
    assert args.site == '/tmp/site.yaml' and args.check_set == 'patrol'
    assert args.timeout == 12.0
    assert preflight.main(['--timeout', '0']) == 1
    assert '必须大于 0' in capsys.readouterr().err
    assert preflight.main(['--timeout', 'nan']) == 1
    assert '必须大于 0' in capsys.readouterr().err
    assert preflight.main(['--timeout', 'inf']) == 1
    assert '必须大于 0' in capsys.readouterr().err


def test_report_distinguishes_success_and_failure():
    ok, lines = preflight.report(
        [CheckResult('甲', True, 'ok')], 1.23, 90.0, 'mapping')
    assert ok and lines[1] == '[PASS] 甲：ok' and '1 项全部正常' in lines[-1]
    ok, lines = preflight.report(
        [CheckResult('甲', False, 'bad')], 90.0, 90.0, 'patrol')
    assert not ok and '[FAIL] 甲：bad' in lines and '1 项没过' in lines[-1]


def test_load_levels_enforce_capabilities_and_patrol_artifacts(monkeypatch):
    calls = []

    class Profile:
        def require(self, capability):
            calls.append(capability)

    class Site:
        profile = Profile()

        def require_task(self):
            calls.append('task')

        def require_map_file(self):
            calls.append('map')

    monkeypatch.setattr(preflight, 'load_site_and_profile', lambda ref: Site())
    assert isinstance(preflight.load_for_check('site', 'mapping'), Site)
    assert calls == ['mapping']
    calls.clear()
    preflight.load_for_check('site', 'patrol')
    assert calls == ['navigation', 'patrol', 'task', 'map']


def test_main_reports_configuration_errors(monkeypatch, capsys):
    from big_ros2_core.errors import ConfigError

    def fail(site_ref, check_set):
        raise ConfigError('bad site')

    monkeypatch.setattr(preflight, 'load_for_check', fail)
    assert preflight.main(['--site', 'bad']) == 1
    assert 'bad site' in capsys.readouterr().err
