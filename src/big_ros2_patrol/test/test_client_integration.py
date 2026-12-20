"""Real PatrolClient wiring over a fake Nav2 action server and fake sensors."""
from dataclasses import replace
import json
from pathlib import Path
import sys
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fake_robot import (  # noqa: E402
    FakeWorld, PNG_SIGNATURE, copy_site_with_task,
)
from big_ros2_core.adapters import RobotAdapterSpec  # noqa: E402
from big_ros2_core.sampler import odom_stale_after_s  # noqa: E402
from big_ros2_core.site_config import load_site_and_profile  # noqa: E402
from big_ros2_patrol.node import PatrolClient  # noqa: E402

FAKE_POSE = (1.25, -0.5, 1.5707963)
GENERIC_ADAPTER = RobotAdapterSpec(
    id='generic_adapter', mode='sim',
    launch_package='generic_adapter', launch_file='adapter.launch.py',
    supports_world=True, supports_headless=True)


@pytest.fixture(autouse=True)
def generic_adapter(monkeypatch):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: GENERIC_ADAPTER)


@pytest.fixture(scope='module')
def world():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    fake_world = FakeWorld()
    fake_world.start()
    yield fake_world
    fake_world.close()
    rclpy.try_shutdown()


def test_payload_config_failure_creates_no_result_directory(
        world, tmp_path, monkeypatch):
    from big_ros2_core.errors import ConfigError

    output_root = tmp_path / 'out'
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(output_root))
    site_path = copy_site_with_task(
        tmp_path,
        [('pt_01', 8.5, 2.15, ('capture',)),
         ('pt_02', 8.0, 2.15, ('capture',))],
        low_battery=True)
    site = load_site_and_profile(site_path)
    # measurements.yaml 只在加载 site 时读一次，解析结果随 ResolvedSite 带下去，所以加载完
    # 再删文件已不影响这个 site；这里让解析结果缺失来触发 payload 构造失败。文件缺失本身
    # 在加载阶段就报错（core 的 test_missing_measurements_file_fails_at_load）。
    site = replace(site, measurement_values=None)
    with pytest.raises(ConfigError):
        PatrolClient(site)
    assert not output_root.exists()


def test_full_success_with_recharge_capture_and_reports(world, tmp_path, monkeypatch):
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(tmp_path / 'out'))
    world.sensors.pose = FAKE_POSE
    site_path = copy_site_with_task(
        tmp_path,
        [('pt_01', 8.5, 2.15, ('check_conditions', 'capture')),
         ('pt_02', 8.0, 2.15, ('capture',))],
        low_battery=True)
    site = load_site_and_profile(site_path)
    client = PatrolClient(site)
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        status = client.run_mission()
    finally:
        client.request_stop()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()

    assert status == 'succeeded'
    summary = json.loads(
        (client.reporter.run_dir / 'summary.json').read_text(encoding='utf-8'))
    assert summary['site'] == 'test_site'
    assert summary['task'] == 'test_patrol'
    assert summary['counts'] == {'total': 2, 'succeeded': 2, 'skipped': 0}
    assert summary['charging']['status'] == 'charged'
    assert summary['recharge']['status'] == 'charged'
    assert summary['recharge']['simulated'] is True
    for point in summary['points']:
        assert point['status'] == 'succeeded'
        assert point['photo'] == f"images/{point['name']}.png"
        assert point['measurements']['simulated'] is True
        pose = point['actual_pose']
        assert pose['frame_id'] == 'map'
        assert pose['x'] == pytest.approx(FAKE_POSE[0])
        assert pose['y'] == pytest.approx(FAKE_POSE[1])
        image = client.reporter.run_dir / point['photo']
        assert image.read_bytes()[:8] == PNG_SIGNATURE
    events = [
        json.loads(line) for line in
        client.reporter.records_path.read_text(encoding='utf-8').splitlines()
    ]
    names = [event['event'] for event in events]
    assert names.count('photo_saved') == 2
    assert names.index('battery_low') < names.index('recharge_succeeded')
    assert names.index('recharge_succeeded') < names.index('resume_started')
    progress = json.loads(
        (client.reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'resumed'
    assert progress['remaining'] == ['pt_02']


def run_client(world, site_path, monkeypatch, tmp_path):
    mprev = tmp_path / 'out'
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(mprev))
    site = load_site_and_profile(site_path)
    client = PatrolClient(site)
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        status = client.run_mission()
    finally:
        client.request_stop()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()
    summary = json.loads(
        (client.reporter.run_dir / 'summary.json').read_text(encoding='utf-8'))
    events = [
        json.loads(line) for line in
        client.reporter.records_path.read_text(encoding='utf-8').splitlines()
    ]
    return status, summary, [event['event'] for event in events]


def test_odom_loss_makes_engine_skip_instead_of_trusting_stale_speeds(
        world, tmp_path, monkeypatch):
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(tmp_path / 'out'))
    world.sensors.pose = FAKE_POSE
    site = load_site_and_profile(copy_site_with_task(
        tmp_path,
        [('pt_01', 8.5, 2.15, ('check_conditions',)),
         ('pt_02', 8.0, 2.15, ('capture',))],
        low_battery=True))
    client = PatrolClient(site)
    odom_timer = next(
        timer for timer in world.sensors.timers
        if timer.callback == world.sensors._publish_odom)
    # 停发之后可能还有在途的一帧，多留 0.1 s（假里程计周期 0.05 s 的两倍）
    dead_for = odom_stale_after_s(site.profile.sensors.odom_min_rate_hz) + 0.1
    real_inspect = client.engine._inspect

    def inspect_after_odom_loss(waypoint):
        # 第一段导航结束时里程计断流；等到速度快照确实过期，再让引擎做条件判定
        deadline = time.monotonic() + 5.0
        while client.sampler._speeds is None and time.monotonic() < deadline:
            time.sleep(0.01)
        odom_timer.cancel()
        stopped_at = time.monotonic()
        while time.monotonic() - stopped_at < dead_for:
            time.sleep(0.01)
        return real_inspect(waypoint)

    monkeypatch.setattr(client.engine, '_inspect', inspect_after_odom_loss)
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        status = client.run_mission()
    finally:
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()
        odom_timer.reset()            # world 由整个模块共用：恢复里程计

    assert status == 'completed_with_skips'
    first, second = client.reporter.point_results
    assert first['name'] == 'pt_01' and first['status'] == 'skipped'
    assert '没有里程计' in first['reason']
    assert second['name'] == 'pt_02' and second['status'] == 'succeeded'


def test_internal_error_is_logged_with_traceback(world, tmp_path, monkeypatch, capfd):
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(tmp_path / 'out'))
    site = load_site_and_profile(copy_site_with_task(
        tmp_path,
        [('pt_01', 8.5, 2.15, ('capture',)),
         ('pt_02', 8.0, 2.15, ('capture',))],
        low_battery=True))
    client = PatrolClient(site)

    def explode():
        raise RuntimeError('boom for traceback test')

    monkeypatch.setattr(client.engine, '_execute', explode)
    capfd.readouterr()                  # 丢掉构造节点期间的日志
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        status = client.run_mission()
    finally:
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()

    assert status == 'failed'
    failure = next(
        json.loads(line) for line in
        client.reporter.records_path.read_text(encoding='utf-8').splitlines()
        if json.loads(line)['event'] == 'run_failed')
    assert 'traceback' in failure, 'run_failed 没有记录 traceback'
    assert 'RuntimeError: boom for traceback test' in failure['traceback']
    captured = capfd.readouterr()
    assert 'RuntimeError: boom for traceback test' in captured.out + captured.err


def test_task_action_variants_run_without_code_changes(world, tmp_path, monkeypatch):
    import yaml
    world.sensors.pose = FAKE_POSE
    site_path = copy_site_with_task(
        tmp_path,
        [('pt_visit', 8.5, 2.15, ()),
         ('pt_check', 8.0, 2.15, ('check_conditions',)),
         ('pt_cap', 7.5, 2.15, ('capture',))],
        low_battery=True)
    status, summary, names = run_client(
        world, site_path, monkeypatch, tmp_path)
    assert status == 'succeeded'
    assert summary['counts'] == {'total': 3, 'succeeded': 3, 'skipped': 0}
    assert names.count('point_visited') == 1
    assert names.count('conditions_passed') == 1
    assert names.count('photo_saved') == 1
    assert summary['points'][0]['photo'] is None
    assert summary['points'][1]['photo'] is None
    assert summary['points'][2]['photo'] == 'images/pt_cap.png'


def test_second_site_with_none_battery_runs_without_code_changes(
        world, tmp_path, monkeypatch):
    import shutil
    import yaml
    world.sensors.pose = FAKE_POSE
    site_path = copy_site_with_task(
        tmp_path, [('pt_only', 8.5, 2.15, ('capture',))], low_battery=False)
    site_dir = site_path.parent
    profile = yaml.safe_load(
        (site_dir / 'profile.yaml').read_text(encoding='utf-8'))
    profile['runtime']['providers']['battery'] = 'none'
    profile['runtime']['providers']['measurements'] = 'none'
    (site_dir / 'profile.yaml').write_text(
        yaml.safe_dump(profile, sort_keys=False), encoding='utf-8')
    raw = yaml.safe_load(site_path.read_text(encoding='utf-8'))
    raw['robot_profile'] = 'profile.yaml'
    raw.pop('measurements', None)
    site_path.write_text(
        yaml.safe_dump(raw, sort_keys=False), encoding='utf-8')
    status, summary, names = run_client(
        world, site_path, monkeypatch, site_path.parent.parent)
    assert status == 'succeeded'
    assert summary['counts'] == {'total': 1, 'succeeded': 1, 'skipped': 0}
    assert 'photo_saved' in names
    assert 'battery_low' not in names
