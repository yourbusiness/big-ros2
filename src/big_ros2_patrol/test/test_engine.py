"""Patrol engine tests with lightweight fakes (no ROS, no Gazebo)."""
from datetime import datetime, timezone
import json
import time
from pathlib import Path
from types import SimpleNamespace

from big_ros2_core.sampler import PoseLookup
from big_ros2_core.task_config import (
    CapturePolicy,
    ChargingPolicy,
    LowBatteryPolicy,
    Policy,
    RetryPolicy,
    Waypoint,
)
from big_ros2_payload.battery import ScriptedBattery
from big_ros2_payload.charging import ManualCharging, TimedCharging
from big_ros2_payload.measurements import TableMeasurements
from big_ros2_patrol.engine import PatrolEngine
from big_ros2_patrol.reporting import RunReporter

DEFAULT_ACTIONS = ('check_conditions', 'capture')


class FakeNav:
    def __init__(self, ready=True, fail_names=()):
        self.ready = ready
        self.fail_names = set(fail_names)
        self.calls = []

    def server_ready(self):
        return self.ready

    def go_to(self, waypoint, frame_id, max_retries, navigation_timeout_s,
              server_wait_timeout_s, on_event, stop_requested):
        self.calls.append(waypoint.name)
        for attempt in range(1, max_retries + 2):
            on_event('navigation_started', waypoint.name, attempt, target={
                'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw})
            if waypoint.name in self.fail_names:
                on_event('navigation_failed', waypoint.name, attempt,
                         reason='forced', elapsed_s=0.0)
                continue
            on_event('navigation_succeeded', waypoint.name, attempt, elapsed_s=0.0)
            return True, None
        return False, 'forced'


class FakeSampler:
    def __init__(self, pose=None, pose_error=None):
        self.pose = pose or {
            'frame_id': 'map', 'x': 1.0, 'y': 2.0,
            'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}}
        self.pose_error = pose_error
        self.linear_speed_value = 0.0
        self.angular_speed_value = 0.0

    def linear_speed(self):
        return self.linear_speed_value

    def angular_speed(self):
        return self.angular_speed_value

    def image_fresh(self, timeout_s):
        return True

    def image_age(self):
        return 0.0

    def latest_image(self):
        return object()

    def battery_percent(self):
        return None

    def lookup_pose(self, map_frame, base_frame, timeout_s=3.0):
        if self.pose_error is not None:
            return PoseLookup(pose=None, error=self.pose_error)
        return PoseLookup(pose=self.pose)


class FakeCapture:
    def __init__(self, fail_error=None):
        self.fail_error = fail_error
        self.calls = []

    def sample_conditions(self, waypoint, gain, sampler, measurement_fields):
        from big_ros2_payload.conditions import ConditionSample
        return ConditionSample(
            linear_speed=sampler.linear_speed(),
            angular_speed=sampler.angular_speed(),
            image_ready=sampler.image_fresh(1.0),
            illumination_lux=measurement_fields.get('illumination_lux'),
            exposure_gain=gain)

    def capture(self, waypoint, gain, sampler, measurement_fields, run_dir):
        from big_ros2_payload.conditions import CaptureResult
        self.calls.append((waypoint.name, gain))
        if self.fail_error is not None:
            return CaptureResult(ok=False, error=self.fail_error)
        pose = sampler.lookup_pose('map', 'base_footprint').pose
        return CaptureResult(
            ok=True, photo=f'images/{waypoint.name}.png',
            actual_pose=pose, timestamp='2026-12-20T00:00:00+00:00')


def waypoint(name, x=1.0, actions=DEFAULT_ACTIONS):
    return Waypoint(name=name, device='device_a', x=x, y=0.4, yaw=0.0,
                    actions=tuple(actions))


def make_task(waypoints, low_battery=None, charging_duration=0.01,
              server_wait_timeout=1.0):
    policy = Policy(
        retry=RetryPolicy(max_retries=1, server_wait_timeout_s=server_wait_timeout,
                          navigation_timeout_s=1.0),
        capture=CapturePolicy(settle_timeout_s=0.0, image_timeout_s=0.1,
                              conditions=('motion_stable', 'image_fresh',
                                          'illumination_range'),
                              illumination_min=100.0, illumination_max=1200.0),
        charging=ChargingPolicy(duration_s=charging_duration,
                                initial_percent=35.0),
        low_battery=low_battery)
    charger = Waypoint(name='charger', device='', x=0.0, y=0.0, yaw=0.0,
                       actions=())
    return SimpleNamespace(
        name='task_a', frame_id='map', waypoints=tuple(waypoints),
        charging_point=charger, policy=policy)


def make_profile():
    return SimpleNamespace(
        frames=SimpleNamespace(map='map', odom='odom', base='base_footprint'))


def make_measurements(waypoints):
    data = {wp.name: {'illumination_lux': 200.0,
                      'temperature_c': 40.0, 'ranges': {'vibration_mm_s': {
                          'min': 1.0, 'max': 2.0, 'digits': 2}}}
            for wp in waypoints}
    return TableMeasurements(data)


def build_engine(tmp_path, task, nav=None, sampler=None, capture=None,
                 charging=None, battery=None, profile=None, interrupted=None,
                 event_sink=None, run_id='run_1'):
    reporter = RunReporter(tmp_path, run_id, site='site_a', task=task.name)
    return PatrolEngine(
        task=task, profile=profile or make_profile(), site=SimpleNamespace(
            site_name='site_a'),
        nav=nav or FakeNav(), sampler=sampler or FakeSampler(),
        capture=capture or FakeCapture(),
        measurements=make_measurements(task.waypoints),
        battery=battery or ScriptedBattery(task),
        charging=charging or TimedCharging(), reporter=reporter,
        event_sink=event_sink, clock=time.monotonic,
        interrupted=interrupted or (lambda: False)), reporter


def events(reporter):
    return [json.loads(line) for line in
            reporter.records_path.read_text(encoding='utf-8').splitlines()]


def test_full_success_with_default_actions_and_final_charge(tmp_path):
    task = make_task([waypoint('pt_01'), waypoint('pt_02', x=2.0)])
    engine, reporter = build_engine(tmp_path, task)
    status = engine.run()
    summary = engine.summary
    assert status == 'succeeded'
    assert summary['site'] == 'site_a' and summary['task'] == 'task_a'
    assert summary['counts'] == {'total': 2, 'succeeded': 2, 'skipped': 0}
    assert summary['charging']['status'] == 'charged'
    assert summary['charging']['simulated'] is True
    assert [p['photo'] for p in summary['points']] == [
        'images/pt_01.png', 'images/pt_02.png']
    assert [e['event'] for e in events(reporter)].count('photo_saved') == 2


def test_empty_and_check_conditions_only_actions(tmp_path):
    task = make_task([
        waypoint('visited', actions=()),
        waypoint('checked', x=2.0, actions=('check_conditions',)),
        waypoint('captured', x=3.0, actions=('capture',)),
    ])
    engine, reporter = build_engine(tmp_path, task)
    assert engine.run() == 'succeeded'
    points = engine.summary['points']
    assert points[0]['photo'] is None and points[0]['measurements'] is None
    assert points[0]['effective_lux'] is None
    assert points[0]['condition_adjustments'] == []
    assert points[1]['photo'] is None
    assert points[1]['effective_lux'] == 200.0
    assert points[2]['effective_lux'] is None
    assert points[2]['condition_adjustments'] == []
    names = [e['event'] for e in events(reporter)]
    assert 'point_visited' in names
    assert 'conditions_passed' in names
    assert 'photo_saved' in names


def test_low_light_adjusts_exposure_then_captures(tmp_path):
    task = make_task([waypoint('dark')])
    measurements = TableMeasurements({'dark': {'illumination_lux': 80.0}})
    reporter = RunReporter(tmp_path, 'run_dark')
    capture = FakeCapture()
    engine = PatrolEngine(
        task=task, profile=make_profile(), site=SimpleNamespace(site_name='s'),
        nav=FakeNav(), sampler=FakeSampler(), capture=capture,
        measurements=measurements, battery=ScriptedBattery(task),
        charging=TimedCharging(), reporter=reporter, event_sink=None,
        clock=time.monotonic, interrupted=lambda: False)
    assert engine.run() == 'succeeded'
    point = reporter.point_results[0]
    assert point['exposure_gain'] == 1.5
    assert point['effective_lux'] == 120.0
    assert point['condition_adjustments'] == ['模拟光照不足：80.0 lux']
    assert capture.calls == [('dark', 1.5)]
    names = [e['event'] for e in events(reporter)]
    assert names.index('condition_failed') < names.index('condition_adjusted')


def test_midrun_low_battery_saves_progress_charges_and_resumes(tmp_path):
    task = make_task([
        waypoint('pt_01'), waypoint('pt_02', x=2.0), waypoint('pt_03', x=3.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0,
            threshold_percent=20.0))
    engine, reporter = build_engine(tmp_path, task)
    assert engine.run() == 'succeeded'
    summary = engine.summary
    assert summary['recharge']['status'] == 'charged'
    assert summary['recharge']['simulated'] is True
    assert summary['recharge']['charging']['status'] == 'charged'
    assert [p['name'] for p in summary['points']] == ['pt_01', 'pt_02', 'pt_03']
    progress = json.loads(
        (reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'resumed'
    assert progress['battery_percent'] == 100.0
    assert progress['remaining'] == ['pt_02', 'pt_03']
    names = [e['event'] for e in events(reporter)]
    for expected in ('battery_low', 'progress_saved', 'recharge_started',
                     'recharge_succeeded', 'resume_started'):
        assert expected in names
    battery_low = next(e for e in events(reporter) if e['event'] == 'battery_low')
    assert battery_low['simulated'] is True


def test_manual_low_battery_recharge_fails_with_manual_status(tmp_path):
    task = make_task([
        waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0,
            threshold_percent=20.0))
    engine, reporter = build_engine(
        tmp_path, task, charging=ManualCharging())
    assert engine.run() == 'recharge_failed'
    recharge = engine.summary['recharge']
    assert recharge['status'] == 'manual'
    assert recharge['charging'] == {
        'status': 'manual', 'battery_percent': None, 'simulated': False}
    progress = json.loads(
        (reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'recharge_manual'
    assert progress['battery_percent'] == 15.0
    assert 'recharge_failed' in [e['event'] for e in events(reporter)]


def test_battery_unsupported_is_recorded_and_patrol_continues(tmp_path):
    task = make_task([waypoint('pt_01'), waypoint('pt_02', x=2.0)],
                     low_battery=LowBatteryPolicy(
                         after_waypoint='pt_01', battery_percent=15.0,
                         threshold_percent=20.0))
    battery = SimpleNamespace(sample=lambda wp: None)
    engine, reporter = build_engine(tmp_path, task, battery=battery)
    assert engine.run() == 'succeeded'
    assert engine.summary['recharge'] is None
    assert 'battery_unsupported' in [e['event'] for e in events(reporter)]


def test_recharge_simulated_flag_follows_the_battery_provider(tmp_path):
    task = make_task(
        [waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0, threshold_percent=20.0))

    class MeasuredBattery:        # 读数是实测的，即使 profile 里写的是 scripted
        simulated = False

        def sample(self, waypoint):
            return 15.0

    engine, reporter = build_engine(tmp_path, task, battery=MeasuredBattery())
    assert engine.run() == 'succeeded'
    assert engine.summary['recharge']['simulated'] is False
    battery_low = next(e for e in events(reporter) if e['event'] == 'battery_low')
    assert battery_low['simulated'] is False


def test_point_timestamps_are_utc_for_visit_only_and_condition_only_points(tmp_path):
    """同一个 summary.json 里，点位 timestamp 不能因为动作不同而是两种格式。"""
    for run_id, actions in (('run_1', ()), ('run_2', ('check_conditions',))):
        task = make_task([waypoint('pt_01', actions=actions)])
        engine, _ = build_engine(tmp_path, task, run_id=run_id)
        assert engine.run() == 'succeeded'
        stamp = datetime.fromisoformat(engine.summary['points'][0]['timestamp'])
        assert stamp.tzinfo == timezone.utc, actions


def test_pose_failed_retries_then_skips_with_reason(tmp_path):
    task = make_task([waypoint('pt_01', actions=('check_conditions',))])
    engine, reporter = build_engine(
        tmp_path, task, sampler=FakeSampler(pose_error='TF unavailable'))
    assert engine.run() == 'completed_with_skips'
    point = reporter.point_results[0]
    assert point['status'] == 'skipped'
    assert '读取机器人位姿失败' in point['reason']
    assert 'TF unavailable' in point['reason']
    names = [e['event'] for e in events(reporter)]
    assert names.count('pose_failed') == 2


def test_capture_failure_retries_then_skips(tmp_path):
    task = make_task([waypoint('pt_01')])
    engine, reporter = build_engine(
        tmp_path, task, capture=FakeCapture(fail_error='no image'))
    assert engine.run() == 'completed_with_skips'
    assert reporter.point_results[0]['reason'] == 'no image'
    names = [e['event'] for e in events(reporter)]
    assert names.count('capture_failed') == 2
    assert 'photo_saved' not in names


def test_interrupt_during_navigation_marks_interrupted(tmp_path):
    task = make_task([waypoint('pt_01'), waypoint('pt_02', x=2.0)])
    flag = {'stop': False}

    class InterruptNav(FakeNav):
        def go_to(self, waypoint, frame_id, max_retries,
                  navigation_timeout_s, server_wait_timeout_s,
                  on_event, stop_requested):
            on_event('navigation_started', waypoint.name, 1, target={
                'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw})
            flag['stop'] = True
            return False, '巡检被中断，已取消导航目标'

    engine, reporter = build_engine(
        tmp_path, task, nav=InterruptNav(), interrupted=lambda: flag['stop'])
    assert engine.run() == 'interrupted'
    assert engine.summary['status'] == 'interrupted'
    assert engine.summary['charging'] == {
        'status': 'not_started', 'battery_percent': None}
    names = [e['event'] for e in events(reporter)]
    assert 'run_interrupted' in names
    assert 'return_started' not in names


def test_return_failure_reports_charge_failed(tmp_path):
    task = make_task([waypoint('pt_01')])
    engine, reporter = build_engine(
        tmp_path, task, nav=FakeNav(fail_names={'charger'}))
    assert engine.run() == 'charge_failed'
    assert engine.summary['charging']['status'] == 'not_reached'
    names = [e['event'] for e in events(reporter)]
    assert 'return_failed' in names and 'charging_started' not in names


def test_missing_nav2_fails_before_points(tmp_path):
    task = make_task([waypoint('pt_01')], server_wait_timeout=0.0)
    engine, reporter = build_engine(
        tmp_path, task, nav=FakeNav(ready=False))
    assert engine.run() == 'failed'
    names = [e['event'] for e in events(reporter)]
    assert 'run_failed' in names and 'point_started' not in names


def test_manual_final_charge_records_manual_required(tmp_path):
    task = make_task([waypoint('pt_01')])
    engine, reporter = build_engine(
        tmp_path, task, charging=ManualCharging())
    assert engine.run() == 'succeeded'
    assert engine.summary['charging'] == {
        'status': 'manual', 'battery_percent': None, 'simulated': False}
    names = [e['event'] for e in events(reporter)]
    assert 'charging_manual_required' in names
    assert 'charging_started' not in names


def test_low_battery_triggers_even_when_trigger_point_was_skipped(tmp_path):
    task = make_task([
        waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0,
            threshold_percent=20.0))
    engine, reporter = build_engine(
        tmp_path, task, nav=FakeNav(fail_names={'pt_01'}))
    assert engine.run() == 'completed_with_skips'
    names = [e['event'] for e in events(reporter)]
    order = ['point_skipped', 'battery_low', 'progress_saved',
             'recharge_started', 'recharge_succeeded', 'resume_started']
    position = 0
    for name in order:
        position = names.index(name, position) + 1
    progress = json.loads(
        (reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['completed'] == [
        {'name': 'pt_01', 'status': 'skipped', 'photo': None}]
    assert progress['remaining'] == ['pt_02']
    assert engine.summary['recharge']['status'] == 'charged'


def test_interrupt_during_midrun_charging_keeps_recharging_phase(tmp_path):
    task = make_task([
        waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0,
            threshold_percent=20.0), charging_duration=5.0)
    flag = {'stop': False}

    def sink(record):
        if record['event'] == 'charging_started':
            flag['stop'] = True

    engine, reporter = build_engine(
        tmp_path, task, event_sink=sink, interrupted=lambda: flag['stop'])
    assert engine.run() == 'interrupted'
    summary = engine.summary
    assert summary['status'] == 'interrupted'
    assert summary['recharge']['status'] == 'interrupted'
    assert summary['recharge']['charging']['status'] == 'interrupted'
    assert summary['charging'] == {'status': 'not_started', 'battery_percent': None}
    progress = json.loads(
        (reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'recharging'
    assert progress['remaining'] == ['pt_02']


def test_unrecoverable_low_light_is_recorded_and_skipped(tmp_path):
    task = make_task([waypoint('pt_01')])
    measurements = TableMeasurements({'pt_01': {'illumination_lux': 20.0}})
    reporter = RunReporter(tmp_path, 'run_dark_fail')
    engine = PatrolEngine(
        task=task, profile=make_profile(), site=SimpleNamespace(site_name='s'),
        nav=FakeNav(), sampler=FakeSampler(), capture=FakeCapture(),
        measurements=measurements, battery=ScriptedBattery(task),
        charging=TimedCharging(), reporter=reporter, event_sink=None,
        clock=time.monotonic, interrupted=lambda: False)
    assert engine.run() == 'completed_with_skips'
    point = reporter.point_results[0]
    assert point['status'] == 'skipped'
    assert '光照不足' in point['reason']
    names = [e['event'] for e in events(reporter)]
    assert names.count('condition_failed') == 2
    adjusted = next(e for e in events(reporter)
                    if e['event'] == 'condition_adjusted')
    assert (adjusted['previous_gain'], adjusted['exposure_gain']) == (1.0, 4.0)


def test_midrun_recharge_return_failure_stops_with_recharge_failed(tmp_path):
    task = make_task([
        waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0,
            threshold_percent=20.0))
    engine, reporter = build_engine(
        tmp_path, task, nav=FakeNav(fail_names={'charger'}))
    assert engine.run() == 'recharge_failed'
    summary = engine.summary
    assert summary['status'] == 'recharge_failed'
    assert summary['recharge']['status'] == 'not_reached'
    assert summary['recharge']['remaining'] == ['pt_02']
    progress = json.loads(
        (reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'recharging'
    assert progress['remaining'] == ['pt_02']
    names = [e['event'] for e in events(reporter)]
    assert 'recharge_started' in names and 'recharge_failed' in names
    assert 'charging_started' not in names


def test_capture_none_check_conditions_without_image_fresh(tmp_path):
    from dataclasses import replace
    from big_ros2_payload.capture import NoCapture
    task = make_task([waypoint('pt_01', actions=('check_conditions',))])
    task.policy = replace(task.policy, capture=CapturePolicy(
        settle_timeout_s=0.0, image_timeout_s=0.1,
        conditions=('motion_stable', 'illumination_range'),
        illumination_min=100.0, illumination_max=1200.0))
    capture = NoCapture(task)
    engine, reporter = build_engine(tmp_path, task, capture=capture)
    assert engine.run() == 'succeeded'
    names = [e['event'] for e in events(reporter)]
    assert 'conditions_passed' in names and 'photo_saved' not in names


def test_internal_error_is_recorded_with_traceback(tmp_path):
    """引擎边界把异常收进 run_failed：只留一行“类型: 消息”不够现场排障。"""
    class BrokenNav(FakeNav):
        def go_to(self, *args, **kwargs):
            raise KeyError('waypoint_index')

    engine, reporter = build_engine(
        tmp_path, make_task([waypoint('pt_01')]), nav=BrokenNav())
    assert engine.run() == 'failed'
    failure = next(e for e in events(reporter) if e['event'] == 'run_failed')
    assert failure['reason'] == "KeyError: 'waypoint_index'"
    assert 'traceback' in failure, 'run_failed 没有记录 traceback'
    assert "raise KeyError('waypoint_index')" in failure['traceback']
