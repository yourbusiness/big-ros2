"""Pure preflight rules; all thresholds and frames come from RobotProfile."""
from dataclasses import dataclass
import math


MAP_MIN_CELLS = 2
LIFECYCLE_ACTIVE = 3
STALE_WINDOW_FACTOR = 3.0
STALE_MIN_WINDOW_S = 2.0
LIFECYCLE_LABELS = {
    0: 'unknown', 1: 'unconfigured', 2: 'inactive', 3: 'active', 4: 'finalized',
}


@dataclass(frozen=True)
class CheckResult:
    name: str
    ok: bool
    detail: str


def rate_hz(stamps):
    if len(stamps) < 2:
        return 0.0
    span = stamps[-1] - stamps[0]
    return (len(stamps) - 1) / span if math.isfinite(span) and span > 0 else 0.0


def recent_stamps(stamps, now, min_rate_hz):
    window = STALE_MIN_WINDOW_S
    if min_rate_hz and min_rate_hz > 0:
        window = max(window, STALE_WINDOW_FACTOR / min_rate_hz)
    return [stamp for stamp in stamps if now - stamp <= window]


def clock_result(stamps, profile):
    minimum = profile.sensors.clock_min_rate_hz
    if not stamps:
        return CheckResult('仿真时钟', False, '没收到 /clock：仿真没起来，或桥接没通')
    rate = rate_hz(stamps)
    return CheckResult(
        '仿真时钟', rate >= minimum, f'{rate:.1f} Hz（要求 ≥ {minimum:g}）')


def scan_result(message, stamps, profile):
    topic = profile.topics.scan
    if message is None:
        return CheckResult('激光雷达', False, f'没收到 {topic}：雷达或驱动/桥接没通')
    total = len(message.ranges)
    valid = sum(
        1 for value in message.ranges
        if math.isfinite(value) and message.range_min <= value <= message.range_max)
    ratio = valid / total if total else 0.0
    rate = rate_hz(stamps)
    expected = profile.sensors.scan_expected_points
    points_ok = expected == 0 or total == expected
    ok = (message.header.frame_id == profile.frames.scan and points_ok
          and ratio >= profile.sensors.scan_min_valid_ratio
          and rate >= profile.sensors.scan_min_rate_hz)
    detail = (f'frame={message.header.frame_id}，{total} 点，'
              f'有效 {valid}（{ratio:.0%}），{rate:.1f} Hz')
    if not ok:
        points = '不限点数' if expected == 0 else f'{expected} 点'
        detail += (f'；要求 frame={profile.frames.scan}、{points}、有效 ≥ '
                   f'{profile.sensors.scan_min_valid_ratio:.0%}、'
                   f'≥ {profile.sensors.scan_min_rate_hz:g} Hz')
    return CheckResult('激光雷达', ok, detail)


def odom_result(frame_id, child_frame_id, stamps, profile):
    if frame_id is None:
        return CheckResult(
            '里程计', False, f'没收到 {profile.topics.odom}：里程计话题或驱动没通')
    rate = rate_hz(stamps)
    expected = (profile.frames.odom, profile.frames.base)
    ok = (frame_id, child_frame_id) == expected and rate >= profile.sensors.odom_min_rate_hz
    detail = f'{frame_id} → {child_frame_id}，{rate:.1f} Hz'
    if not ok:
        detail += (f'；要求 {" → ".join(expected)}、'
                   f'≥ {profile.sensors.odom_min_rate_hz:g} Hz')
    return CheckResult('里程计', ok, detail)


def joints_result(joint_count, stamps, profile):
    if joint_count is None:
        return CheckResult(
            '关节状态', False, f'没收到 {profile.topics.joints}：关节状态发布器或驱动没通')
    rate = rate_hz(stamps)
    expected = profile.sensors.joints_expected_count
    count_ok = joint_count > 0 and (expected == 0 or joint_count == expected)
    ok = count_ok and rate >= profile.sensors.joints_min_rate_hz
    detail = f'{joint_count} 个关节，{rate:.1f} Hz'
    if not ok:
        expected_text = '至少 1 个' if expected == 0 else f'{expected} 个'
        detail += (f'；要求 {expected_text}、'
                   f'≥ {profile.sensors.joints_min_rate_hz:g} Hz')
    return CheckResult('关节状态', ok, detail)


def tf_result(can_transform, map_frame, target_frame, odom_frame):
    if can_transform:
        return CheckResult('TF', True, f'{map_frame} → {target_frame} 可以变换')
    return CheckResult(
        'TF', False,
        f'{map_frame} → {target_frame} 变换不了：可能是定位/SLAM 还没发 '
        f'{map_frame}→{odom_frame}、里程计 TF 没桥接，或 robot_state_publisher 未就绪')


def map_result(message, profile):
    if message is None:
        return CheckResult('地图', False, '没收到 /map：地图服务器或 SLAM 还没出图')
    info = message.info
    origin = info.origin
    origin_values = (
        origin.position.x, origin.position.y, origin.position.z,
        origin.orientation.x, origin.orientation.y,
        origin.orientation.z, origin.orientation.w,
    )
    resolution = profile.sensors.map_resolution
    ok = (info.width >= MAP_MIN_CELLS and info.height >= MAP_MIN_CELLS
          and abs(info.resolution - resolution) <= 1e-9
          and all(math.isfinite(value) for value in origin_values))
    detail = (f'{info.width} × {info.height} 格，{info.resolution:g} m/格，'
              f'{info.width * info.resolution:.1f} × '
              f'{info.height * info.resolution:.1f} m')
    if not ok:
        detail += f'；要求至少 2×2、{resolution:g} m/格、原点全部有限'
    return CheckResult('地图', ok, detail)


def camera_result(message, stamps, profile, image_age, image_timeout_s):
    if message is None:
        return CheckResult('相机', False, f'没收到 {profile.topics.camera}：相机或桥接没通')
    rate = rate_hz(stamps)
    expected_encoding = profile.sensors.camera_encoding
    fresh = (image_age is not None and math.isfinite(image_age)
             and 0.0 <= image_age <= image_timeout_s)
    encoding_ok = not expected_encoding or message.encoding == expected_encoding
    ok = (rate >= profile.sensors.camera_min_rate_hz and encoding_ok and fresh)
    detail = (f'{message.width} × {message.height}，{message.encoding}，'
              f'{rate:.1f} Hz，图像年龄 {image_age if image_age is not None else "未知"}')
    if not ok:
        detail += (f'；要求 ≥ {profile.sensors.camera_min_rate_hz:g} Hz、'
                   f'年龄 ≤ {image_timeout_s:g} s')
        if expected_encoding:
            detail += f'、编码 {expected_encoding}'
    return CheckResult('相机', ok, detail)


def lifecycle_result(states, expected_nodes):
    missing = [name for name in expected_nodes if name not in states]
    if missing:
        return CheckResult(
            'Nav2 生命周期', False,
            f'还没等到 {len(missing)} 个节点的应答：{", ".join(missing)}')
    not_active = [
        f'{name}（{LIFECYCLE_LABELS.get(states[name], states[name])}）'
        for name in expected_nodes if states[name] != LIFECYCLE_ACTIVE
    ]
    if not_active:
        return CheckResult(
            'Nav2 生命周期', False,
            f'{len(not_active)} 个节点还不是 active：{", ".join(not_active)}')
    return CheckResult('Nav2 生命周期', True, f'{len(expected_nodes)} 个节点都是 active')


def lifecycle_state_result(name, service, state_id):
    if state_id is None:
        return CheckResult(name, False, f'没等到 {service} 的应答')
    label = LIFECYCLE_LABELS.get(state_id, state_id)
    return CheckResult(
        name, state_id == LIFECYCLE_ACTIVE,
        f'{service} 状态 {label}；要求 active（3）')


def action_result(ready):
    return CheckResult(
        'Nav2 动作服务器', ready,
        '/navigate_to_pose 可用' if ready else '等待 /navigate_to_pose 动作服务器')


def cmd_vel_type_result(publishers, expected_type, require_publisher, topic):
    expected = f'geometry_msgs/msg/{expected_type}'
    actual = sorted({
        item if isinstance(item, str) else item.topic_type for item in publishers
    })
    if not actual:
        if require_publisher:
            return CheckResult(
                'cmd_vel 类型', False, f'{topic} 未发现发布者；要求 {expected}')
        return CheckResult(
            'cmd_vel 类型', True, f'{topic} 未发现发布者；mapping 阶段允许稍后启动')
    ok = actual == [expected]
    return CheckResult(
        'cmd_vel 类型', ok,
        f'{topic} 实际类型 {", ".join(actual)}；要求 {expected}')


def normalized_battery(value):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not 0.0 <= value <= 1.0):
        return None
    return value * 100.0


def battery_result(value, age, timeout_s):
    percent = normalized_battery(value)
    fresh = (age is not None and isinstance(age, (int, float))
             and not isinstance(age, bool) and math.isfinite(age)
             and 0.0 <= age <= timeout_s)
    if percent is None:
        return CheckResult('电池', False, 'BatteryState.percentage 缺失、非有限数或超出 0–1')
    if not fresh:
        return CheckResult(
            '电池', False, f'电池样本过期或年龄无效；要求 ≤ {timeout_s:g} s')
    return CheckResult('电池', True, f'电量 {percent:.1f}%，样本年龄 {age:.2f} s')
