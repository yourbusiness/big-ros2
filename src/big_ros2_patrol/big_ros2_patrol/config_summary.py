"""Print a readable summary of the resolved patrol configuration."""
import argparse
import math
import os
import sys

import rclpy.utilities

from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile
from big_ros2_payload.providers import build_payload


def _format_waypoint(waypoint, lookup) -> str:
    measurements = lookup(waypoint)
    lux = measurements.get('illumination_lux')
    actions = ','.join(waypoint.actions) or '-'
    line = (f'  {waypoint.name:<20s} {(waypoint.device or "-"):<12s} '
            f'x={waypoint.x:6.2f}  y={waypoint.y:5.2f}  '
            f'朝向 {math.degrees(waypoint.yaw):6.1f}°  动作 {actions}')
    if lux is not None:
        line += f'  {lux:g} lux'
    return line


def format_summary(site) -> str:
    profile = site.profile
    task = site.task
    if task is None:
        raise ConfigError('site 未配置 task_config')
    bundle = build_payload(profile, site, task, None)
    lookup = bundle.measurements.lookup
    retry = task.policy.retry
    capture = task.policy.capture
    charging = task.policy.charging
    devices = {waypoint.device for waypoint in task.waypoints if waypoint.device}
    lines = [
        f'站点：{site.site_name}；巡检任务：{task.name}',
        f'巡检配置：{task.frame_id} 坐标系；{len(task.waypoints)} 个巡检点，覆盖 {len(devices)} 台设备',
        f'机器人配置：{profile.name}；mode={profile.mode}；base_frame={profile.frames.base}；'
        f'相机坐标系 {profile.frames.camera}',
        f'话题：相机 {profile.topics.camera or "-"}；里程计 {profile.topics.odom}',
        '巡检点（名称  设备  坐标  朝向  动作  光照）：',
        *(_format_waypoint(waypoint, lookup) for waypoint in task.waypoints),
    ]
    charger = task.charging_point
    if charger is None:
        lines.append('充电点：没有配置（巡检结束后不返航充电）')
    else:
        lines.append(f'充电点：{charger.name}  x={charger.x:.2f}  y={charger.y:.2f}  '
                     f'朝向 {math.degrees(charger.yaw):.1f}°')
    lines += [
        f'重试：每个阶段最多 {retry.max_retries} 次；等 Nav2 最多 '
        f'{retry.server_wait_timeout_s:g} s；单次导航超时 {retry.navigation_timeout_s:g} s',
        f'拍照：停稳判定 {capture.stable_linear_speed_mps:g} m/s、'
        f'{capture.stable_angular_speed_rps:g} rad/s（最多等 {capture.settle_timeout_s:g} s）；'
        f'等相机图像最多 {capture.image_timeout_s:g} s',
        f'      条件 {", ".join(capture.conditions)}；'
        f'光照 {capture.illumination_min:g}–{capture.illumination_max:g} lux；'
        f'曝光增益 {capture.exposure_gain_min:g}–{capture.exposure_gain_max:g}'
        f'（步长 {capture.exposure_gain_step:g}）',
        (f'充电：模拟 {charging.duration_s:g} s，电量 {charging.initial_percent:g}% → 100%'
         if profile.runtime.providers.charging == 'timed'
         else '充电：已回到充电点后需人工换电/充电（不自动充满）'),
    ]
    low_battery = task.policy.low_battery
    if low_battery is None:
        lines.append('中途电量不足：未配置')
    else:
        lines.append(
            f'中途电量不足：{low_battery.after_waypoint} 之后，电量 '
            f'{low_battery.battery_percent:g}% < {low_battery.threshold_percent:g}% 时'
            f'记录进度、返回充电点充满，再从下一个点继续巡检')
    lines.append('结果目录：默认在 $BIG_ROS2_OUTPUT_ROOT/patrol_results/<run_id>/')
    return '\n'.join(lines)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Print the resolved patrol configuration summary')
    parser.add_argument('--site', default=None,
                        help='Site id or site.yaml path (default: BIG_ROS2_SITE)')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None) -> int:
    args = parse_args(argv)
    site_ref = args.site or os.environ.get('BIG_ROS2_SITE')
    try:
        site = load_site_and_profile(site_ref)
        text = format_summary(site)
    except (ConfigError, OSError) as exc:
        print(f'读取巡检配置失败：{exc}', file=sys.stderr)
        return 1
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
