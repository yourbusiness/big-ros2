"""Reporting and event formatting tests (pure Python)."""
import json
import math
import re
from datetime import datetime

from big_ros2_core.pose_utils import yaw_to_quaternion
from big_ros2_patrol.reporting import (
    RunReporter,
    format_charging_line,
    format_event,
    format_point_line,
    format_recharge_line,
    new_run_id,
    wall_time,
)

STAMP = '2026-12-20T12:34:56+08:00'


def record(event, point=None, attempt=0, **fields):
    return {'run_id': 'run_1', 'timestamp': STAMP, 'event': event,
            'point': point, 'attempt': attempt, **fields}


def test_wall_time_and_run_id_format():
    assert datetime.fromisoformat(wall_time()).tzinfo is not None
    assert re.fullmatch(r'\d{8}_\d{6}_\d{6}', new_run_id())


def test_reporter_emits_summary_with_site_task_and_progress(tmp_path):
    reporter = RunReporter(tmp_path, 'run_ok', site='site_a', task='task_a')
    first = reporter.emit('run_started', note='开始')
    reporter.add_point_result({'name': 'pt_01', 'status': 'succeeded'})
    reporter.add_point_result({'name': 'pt_02', 'status': 'skipped'})
    reporter.write_progress({'phase': 'recharging'})
    summary = reporter.finish('completed_with_skips', {'status': 'charged'})
    on_disk = json.loads(reporter.summary_path.read_text(encoding='utf-8'))
    assert on_disk == summary
    assert summary['site'] == 'site_a' and summary['task'] == 'task_a'
    assert summary['counts'] == {'total': 2, 'succeeded': 1, 'skipped': 1}
    assert json.loads(reporter.records_path.read_text(encoding='utf-8')) == first
    assert json.loads(reporter.progress_path.read_text(encoding='utf-8')) == {
        'phase': 'recharging'}
    assert list(reporter.run_dir.glob('*.tmp')) == []


def test_format_point_line_handles_photo_null_and_adjustments():
    qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)
    plain = {
        'name': 'pt_01', 'status': 'succeeded', 'photo': None,
        'actual_pose': {'x': 1.5, 'y': -2.25, 'orientation': {
            'x': qx, 'y': qy, 'z': qz, 'w': qw}},
        'exposure_gain': 1.0, 'condition_adjustments': [],
    }
    line = format_point_line(plain)
    assert 'pt_01' in line and 'x=1.50' in line and '90.0°' in line
    assert '照片 -' in line and '曝光' not in line
    adjusted = {**plain, 'name': 'pt_02', 'photo': 'images/pt_02.png',
                'exposure_gain': 1.5,
                'condition_adjustments': ['模拟光照不足：80.0 lux']}
    assert '曝光 ×1.5' in format_point_line(adjusted)
    skipped = format_point_line(
        {'name': 'pt_09', 'status': 'skipped', 'reason': '导航失败'})
    assert '跳过' in skipped and '导航失败' in skipped


def test_format_event_run_started_without_charging_point():
    line = format_event(record(
        'run_started', total=2, charging_point=None, output_dir='/tmp/out'))
    assert '2 个点位' in line and '充电点 无' in line


def test_format_event_new_and_simulated_branches():
    assert format_event(record(
        'battery_low', 'pt_01', battery_percent=15.0,
        threshold_percent=20.0, simulated=True)) == (
        '[12:34:56]   电量不足（模拟）：15% < 20%，先记录进度再返回充电')
    assert '实测' in format_event(record(
        'battery_low', 'pt_01', battery_percent=15.0,
        threshold_percent=20.0, simulated=False))
    assert '（实测）' in format_event(record(
        'charging_progress', 'charger', battery_percent=48.0, simulated=False))
    assert '已拍照' in format_event(record(
        'photo_saved', 'pt_01', 1, photo='images/pt_01.png',
        exposure_gain=1.0, pose={'x': 1.0, 'y': 2.0}))
    assert '巡检条件通过' in format_event(record(
        'conditions_passed', 'pt_01', 1, effective_lux=200.0,
        exposure_gain=1.0))
    assert '已到达' in format_event(record('point_visited', 'pt_01'))
    assert '读取机器人位姿失败' in format_event(record(
        'pose_failed', 'pt_01', 1, reason='TF timeout'))
    assert '电量读数不可用' in format_event(record(
        'battery_unsupported', 'pt_01', reason='未收到有效电量读数'))
    assert '没有回到充电点' in format_event(record(
        'recharge_failed', 'charger', reason='timeout'))
    manual_failed = format_event(record(
        'recharge_failed', 'charger', reason='manual charging required'))
    assert '已回到充电点' in manual_failed and '等待人工换电/充电' in manual_failed
    assert '没有回到充电点' not in manual_failed
    generic = format_event(record('telemetry', 'pt_01', 1, note='x'))
    assert generic == "[12:34:56] telemetry pt_01 {'note': 'x'}"


def test_format_charging_line_uses_simulated_flag():
    assert format_charging_line({
        'status': 'charged', 'battery_percent': 100.0,
        'initial_percent': 35.0, 'simulated': True}) == (
        '充电：已回到充电点并充满（模拟充电，35% → 100%）')
    assert format_charging_line({
        'status': 'charged', 'battery_percent': 100.0,
        'initial_percent': 35.0, 'simulated': False}) == (
        '充电：已回到充电点并充满（35% → 100%）')
    assert format_charging_line({'status': 'manual'}) == (
        '充电：已回到充电点，等待人工换电/充电（未自动充电）')
    assert format_charging_line({'status': 'skipped'}) == (
        '充电：配置里没有充电点，未充电')


def test_format_recharge_line_simulated_manual_and_failure_states():
    base = {'triggered_after': 'pt_01', 'battery_percent': 15.0,
            'threshold_percent': 20.0}
    assert format_recharge_line(None) is None
    assert format_recharge_line({
        **base, 'status': 'charged', 'simulated': True,
        'next_waypoint': 'pt_02',
        'charging': {'status': 'charged', 'battery_percent': 100.0}}) == (
        '中途充电：pt_01 后电量不足（模拟 15% < 20%），已记录进度，'
        '返回充电点充满（15% → 100%），从 pt_02 继续巡检')
    assert format_recharge_line({
        **base, 'status': 'manual', 'simulated': False}) == (
        '中途充电：pt_01 后电量不足（实测 15% < 20%），已记录进度，'
        '返回充电点后等待人工换电/充电，剩余点位未巡检')
    assert '没有回到充电点' in format_recharge_line({
        **base, 'status': 'not_reached', 'simulated': True, 'reason': 'x'})
    assert '被中断' in format_recharge_line({
        **base, 'status': 'interrupted', 'simulated': True})
