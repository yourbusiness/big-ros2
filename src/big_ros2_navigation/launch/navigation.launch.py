"""Generic navigation layer: site map, AMCL, and Nav2."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from big_ros2_core.site_config import load_site_and_profile
from big_ros2_navigation.params import build_params_file


def resolve_use_sim_time(site, value):
    """Use an explicit true/false value, otherwise derive it from profile mode."""
    text = str(value).strip().lower()
    if text == '':
        return 'true' if site.profile.use_sim_time else 'false'
    if text not in ('true', 'false'):
        raise ValueError(f'use_sim_time 必须是 true 或 false，实际为 {value!r}')
    return text


def remove_temp_file(path):
    Path(path).unlink(missing_ok=True)


def _launch_setup(context, *args, **kwargs):
    site_ref = LaunchConfiguration('site').perform(context)
    if not site_ref:
        raise ValueError('navigation.launch.py 需要 site:=<site.yaml 路径>')
    site = load_site_and_profile(site_ref)
    site.require_map_file()
    use_sim_time = resolve_use_sim_time(
        site, LaunchConfiguration('use_sim_time').perform(context))
    autostart = LaunchConfiguration('autostart').perform(context)
    use_composition = LaunchConfiguration('use_composition').perform(context)
    composition_arg = 'True' if use_composition.lower() == 'true' else 'False'
    params_path = build_params_file(
        site.profile, site.dock, site.nav2_overrides)

    nav2_dir = get_package_share_directory('nav2_bringup')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments=[
            ('map', str(site.map_yaml)),
            ('params_file', str(params_path)),
            ('use_sim_time', use_sim_time),
            ('autostart', autostart),
            ('use_composition', composition_arg),
            ('slam', 'False'),
            ('use_localization', 'True'),
        ],
    )
    cleanup = RegisterEventHandler(OnShutdown(
        on_shutdown=lambda event, launch_context, path=str(params_path):
            remove_temp_file(path),
    ))
    return [navigation, cleanup]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'site', default_value='',
            description='Site yaml path (required; resolved site configuration)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='',
            description='Clock mode override; empty derives it from robot profile'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically activate Nav2 lifecycle nodes'),
        DeclareLaunchArgument(
            'use_composition', default_value='false',
            description='Run Nav2 servers in one container instead of separate processes'),
        OpaqueFunction(function=_launch_setup),
    ])
