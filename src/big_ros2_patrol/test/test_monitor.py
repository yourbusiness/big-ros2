"""Monitor state and formatting tests (pure state; no ROS runtime required)."""
import math

import pytest

from big_ros2_patrol.monitor import PatrolMonitor, MonitorState, pose_line, waiting_line


def test_state_tracks_new_success_events_and_battery_label():
    state = MonitorState()
    state.update({'event': 'point_started', 'point': 'p3',
                  'index': 3, 'total': 12})
    state.update({'event': 'photo_saved', 'point': 'p1'})
    state.update({'event': 'conditions_passed', 'point': 'p2'})
    state.update({'event': 'point_visited', 'point': 'p3'})
    state.update({'event': 'point_skipped', 'point': 'p4', 'reason': 'r'})
    state.update({'event': 'battery_low', 'battery_percent': 15.0,
                  'simulated': True})
    state.update({'event': 'run_finished', 'status': 'completed_with_skips'})
    assert state.succeeded == 3 and state.skipped == 1
    assert state.progress() == (
        '进度 3/12（p3）   成功 3  跳过 1   '
        '电量 15%（模拟）   状态 completed_with_skips')


def test_battery_simulated_suffix_only_when_marked_simulated():
    state = MonitorState()
    state.update({'event': 'battery_low', 'battery_percent': 15.0,
                  'simulated': False})
    assert '电量 15%' in state.progress()
    assert '模拟' not in state.progress()
    state.update({'event': 'charging_progress', 'battery_percent': 55.0,
                  'simulated': True})
    assert '电量 55%（模拟）' in state.progress()


def test_state_resets_on_run_started():
    state = MonitorState()
    state.update({'event': 'point_started', 'point': 'p1',
                  'index': 1, 'total': 2})
    state.update({'event': 'photo_saved', 'point': 'p1'})
    state.update({'event': 'charging_complete', 'battery_percent': 100.0,
                  'simulated': True})
    state.update({'event': 'run_started', 'total': 2, 'charging_point': 'c'})
    assert state.progress() == '进度 0/2   成功 0  跳过 0'


def test_pose_and_waiting_lines():
    state = MonitorState(total=12, index=4, point='p4', succeeded=3)
    assert pose_line(-0.654, 0.4, math.pi / 2.0, state) == (
        '位姿 x=-0.65 y=0.40 朝向 90.0°   进度 4/12（p4）   成功 3  跳过 0')
    assert 'site_map' in waiting_line('site_map', 'site_base')


def test_monitor_requires_frames_from_callers():
    with pytest.raises(ValueError, match='map_frame'):
        PatrolMonitor()
    with pytest.raises(ValueError, match='map_frame'):
        PatrolMonitor(map_frame='map')
