import math
from types import SimpleNamespace

import pytest

from big_ros2_ros.preflight_rules import (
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
    normalized_battery,
    odom_result,
    rate_hz,
    recent_stamps,
    scan_result,
    tf_result,
)


def profile():
    return SimpleNamespace(
        topics=SimpleNamespace(scan='/scan', odom='/odom', joints='/joints', camera='/camera'),
        frames=SimpleNamespace(map='map', odom='odom', base='base', scan='lidar'),
        sensors=SimpleNamespace(
            clock_min_rate_hz=5.0, scan_min_rate_hz=5.0,
            scan_min_valid_ratio=0.3, scan_expected_points=0,
            odom_min_rate_hz=10.0, joints_min_rate_hz=5.0,
            joints_expected_count=0, camera_min_rate_hz=1.0,
            camera_encoding='rgb8', map_resolution=0.05),
    )


def test_rate_requires_two_distinct_arrival_times():
    assert rate_hz([]) == 0.0
    assert rate_hz([1.0]) == 0.0
    assert rate_hz([1.0, 1.0]) == 0.0
    assert rate_hz([1.0, 1.1, 1.2]) == pytest.approx(10.0)


def test_clock_uses_profile_threshold_and_topic():
    cfg = profile()
    assert clock_result([0.0, 0.1], cfg).ok
    result = clock_result([], cfg)
    assert not result.ok and '/clock' in result.detail


def scan_message(total=360, valid=360):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id='lidar'), range_min=0.1, range_max=20.0,
        ranges=[5.0] * valid + [float('nan')] * (total - valid),
    )


def test_scan_validates_frame_points_valid_ratio_and_rate():
    cfg = profile()
    stamps = [index * 0.1 for index in range(10)]
    assert scan_result(scan_message(), stamps, cfg).ok
    assert not scan_result(scan_message(), [0.0], cfg).ok
    assert not scan_result(scan_message(valid=10), stamps, cfg).ok
    wrong_frame = scan_message()
    wrong_frame.header.frame_id = 'wrong'
    assert not scan_result(wrong_frame, stamps, cfg).ok
    assert not scan_result(None, stamps, cfg).ok


def test_scan_expected_points_zero_means_unlimited_not_zero():
    cfg = profile()
    stamps = [0.0, 0.1]
    assert scan_result(scan_message(total=17, valid=17), stamps, cfg).ok
    cfg.sensors.scan_expected_points = 17
    assert scan_result(scan_message(total=17, valid=17), stamps, cfg).ok
    assert not scan_result(scan_message(total=16, valid=16), stamps, cfg).ok


def test_odom_requires_exact_frame_pair_and_rate():
    cfg = profile()
    assert odom_result('odom', 'base', [0.0, 0.05], cfg).ok
    assert not odom_result('odom', 'wrong', [0.0, 0.05], cfg).ok
    assert not odom_result('odom', 'base', [0.0, 0.5], cfg).ok
    assert not odom_result(None, None, [], cfg).ok


def test_joints_zero_expected_count_still_requires_nonempty_and_rate():
    cfg = profile()
    assert joints_result(12, [0.0, 0.1], cfg).ok
    assert not joints_result(0, [0.0, 0.1], cfg).ok
    assert not joints_result(12, [0.0, 1.0], cfg).ok
    cfg.sensors.joints_expected_count = 12
    assert not joints_result(11, [0.0, 0.1], cfg).ok


def map_message():
    return SimpleNamespace(info=SimpleNamespace(
        width=20, height=30, resolution=0.05,
        origin=SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))


def test_map_checks_dimensions_resolution_and_finite_origin():
    cfg = profile()
    assert map_result(map_message(), cfg).ok
    assert not map_result(None, cfg).ok
    message = map_message()
    message.info.width = 1
    assert not map_result(message, cfg).ok
    message = map_message()
    message.info.resolution = 0.1
    assert not map_result(message, cfg).ok
    message.info.origin.position.x = float('nan')
    assert not map_result(message, cfg).ok


def test_camera_checks_encoding_rate_and_fresh_frame_age():
    cfg = profile()
    image = SimpleNamespace(width=10, height=20, encoding='rgb8')
    assert camera_result(image, [0.0, 0.1], cfg, 0.5, 5.0).ok
    assert not camera_result(None, [], cfg, None, 5.0).ok
    assert not camera_result(image, [0.0, 0.1], cfg, 5.1, 5.0).ok
    image.encoding = 'bgr8'
    assert not camera_result(image, [0.0, 0.1], cfg, 0.0, 5.0).ok
    cfg.sensors.camera_encoding = ''
    assert camera_result(image, [0.0, 0.1], cfg, 0.0, 5.0).ok


def test_tf_result_names_requested_target_and_failure_detail():
    assert tf_result(True, 'map', 'base', 'odom').ok
    result = tf_result(False, 'map', 'base', 'odom')
    assert not result.ok and 'map → base' in result.detail and 'map→odom' in result.detail


def test_lifecycle_waits_for_all_expected_nodes_and_requires_active():
    expected = ('map_server', 'planner_server')
    assert lifecycle_result({'map_server': 3, 'planner_server': 3}, expected).ok
    missing = lifecycle_result({'map_server': 3}, expected)
    assert not missing.ok and 'planner_server' in missing.detail
    inactive = lifecycle_result({'map_server': 3, 'planner_server': 2}, expected)
    assert not inactive.ok and 'inactive' in inactive.detail


def test_named_lifecycle_and_action_results():
    assert lifecycle_state_result('SLAM', '/slam_toolbox/get_state', 3).ok
    result = lifecycle_state_result('定位（AMCL）', '/amcl/get_state', 2)
    assert not result.ok and '/amcl/get_state' in result.detail and 'active' in result.detail
    assert action_result(True).ok
    assert not action_result(False).ok


def test_cmd_vel_type_requires_exact_ros_message_type():
    publishers = [SimpleNamespace(topic_type='geometry_msgs/msg/Twist')]
    assert cmd_vel_type_result(publishers, 'Twist', True, '/cmd_vel').ok
    mismatch = cmd_vel_type_result(publishers, 'TwistStamped', True, '/cmd_vel')
    assert not mismatch.ok and 'TwistStamped' in mismatch.detail
    assert cmd_vel_type_result([], 'Twist', False, '/cmd_vel').ok
    assert not cmd_vel_type_result([], 'Twist', True, '/cmd_vel').ok


def test_battery_uses_finite_normalized_range_and_age_rules():
    assert normalized_battery(0.5) == 50.0
    for value in (float('nan'), float('inf'), -0.1, 1.1, None):
        assert normalized_battery(value) is None
    assert battery_result(0.5, 4.9, 5.0).ok
    for value, age in ((None, 1.0), (float('nan'), 1.0), (1.1, 1.0),
                       (0.5, None), (0.5, 5.1)):
        result = battery_result(value, age, 5.0)
        assert not result.ok and result.detail


def test_recent_stamps_drops_samples_older_than_configured_window():
    stamps = [0.0, 1.0, 2.0]
    assert recent_stamps(stamps, now=2.5, min_rate_hz=5.0) == [1.0, 2.0]
    assert recent_stamps(stamps, now=5.0, min_rate_hz=5.0) == []
    assert recent_stamps(stamps, now=10.0, min_rate_hz=5.0) == []
    assert recent_stamps(stamps, now=5.0, min_rate_hz=0.5) == [0.0, 1.0, 2.0]
