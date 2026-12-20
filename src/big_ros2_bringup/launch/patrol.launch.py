"""Generic patrol scenario: site adapter, navigation, preflight, and optional RViz."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from big_ros2_core.adapters import resolve_adapter
from big_ros2_core.dock_pose import launch_value
from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile


def adapter_arguments(site, spec):
    """Ordered arguments: standard site/profile values have the final say."""
    standard = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'x_pose': launch_value(site.dock.x),
        'y_pose': launch_value(site.dock.y),
        'yaw': launch_value(site.dock.yaw),
    }
    args = list(site.adapter_args.items())
    # z_pose 不在这里传：dock 没有 z，一律用适配器自己声明的默认值。
    args.extend((name, standard[name])
                for name in spec.standard_args if name in standard)
    if spec.supports_world:
        args.append(('world', str(site.world)))
    if spec.supports_headless:
        args.append(('headless', LaunchConfiguration('headless')))
    return args


def rviz_after_preflight(event, context, site):
    """Start RViz only after successful preflight and when a config exists."""
    if event.returncode != 0:
        return [LogInfo(msg='patrol preflight failed; RViz not started')]
    if site.rviz.patrol is None:
        return [LogInfo(msg='site has no patrol RViz file; RViz not started')]
    return [Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', str(site.rviz.patrol)],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_rviz'), "'.lower() == 'true'"])),
    )]


def generate_launch_description():
    try:
        site = load_site_and_profile()
        site.profile.require('navigation')
        site.profile.require('patrol')
        site.require_task()
        site.require_map_file()
        spec = resolve_adapter(site.profile.runtime.adapter)
    except ConfigError as exc:
        # 这里的异常会被 ros2 launch 包成一段 traceback；配置问题只报一行原因并以 1 退出。
        # 此时还没有任何进程被启动，直接退出不会留下孤儿进程。
        print(f'错误: patrol.launch.py 无法启动：{exc}', file=sys.stderr)
        raise SystemExit(1) from exc

    adapter_path = os.path.join(
        get_package_share_directory(spec.launch_package),
        'launch', spec.launch_file)
    adapter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(adapter_path),
        launch_arguments=adapter_arguments(site, spec),
    )

    navigation_dir = get_package_share_directory('big_ros2_navigation')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'launch', 'navigation.launch.py')),
        launch_arguments=[
            ('site', str(site.site_path)),
            ('use_sim_time', LaunchConfiguration('use_sim_time')),
        ],
    )
    preflight = Node(
        package='big_ros2_ros',
        executable='preflight',
        output='screen',
        arguments=[
            '--site', str(site.site_path),
            '--check-set', 'patrol',
            '--timeout', LaunchConfiguration('check_timeout'),
        ],
    )
    rviz_gate = RegisterEventHandler(OnProcessExit(
        target_action=preflight,
        on_exit=lambda event, context: rviz_after_preflight(
            event, context, site),
    ))

    return LaunchDescription([
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Request headless operation from adapters that support it'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start patrol RViz after successful preflight'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true' if site.profile.use_sim_time else 'false',
            description='Clock mode defaults to the selected robot profile'),
        DeclareLaunchArgument(
            'check_timeout', default_value='90.0',
            description='Maximum patrol preflight wait in seconds'),
        adapter,
        navigation,
        preflight,
        rviz_gate,
    ])
