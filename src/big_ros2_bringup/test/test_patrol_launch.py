import importlib.util
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.event_handlers import OnProcessExit
from launch.utilities import normalize_to_list_of_substitutions
from launch_ros.actions import Node

from big_ros2_core.site_config import load_site_and_profile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import site_fixture  # noqa: E402

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'patrol.launch.py'


def load_launch():
    spec = importlib.util.spec_from_file_location('big_patrol_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def prepare(tmp_path, monkeypatch):
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=True, with_map=True, with_rviz=True)
    adapter_share = site_fixture.write_adapter_share(tmp_path)
    navigation_share = tmp_path / 'navigation_share'
    navigation_launch = navigation_share / 'launch' / 'navigation.launch.py'
    navigation_launch.parent.mkdir(parents=True, exist_ok=True)
    navigation_launch.write_text(
        'from launch import LaunchDescription\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([])\n', encoding='utf-8')
    monkeypatch.setenv('BIG_ROS2_SITE', str(site_path))
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: site_fixture.adapter_spec())
    patrol = load_launch()
    monkeypatch.setattr(
        patrol, 'resolve_adapter', lambda _: site_fixture.adapter_spec())
    original = patrol.get_package_share_directory

    def share_for(name):
        if name == 'generic_adapter':
            return str(adapter_share)
        if name == 'big_ros2_navigation':
            return str(navigation_share)
        return original(name)

    monkeypatch.setattr(patrol, 'get_package_share_directory', share_for)
    return patrol, site_path, adapter_share


def perform(value, context):
    return ''.join(
        item.perform(context)
        for item in normalize_to_list_of_substitutions(value)
    )


def declared_defaults(description):
    context = LaunchContext()
    return {
        action.name: perform(action.default_value, context)
        for action in description.entities
        if isinstance(action, DeclareLaunchArgument)
    }


def test_patrol_defaults_are_generic_and_sim_time_comes_from_profile(
        tmp_path, monkeypatch):
    patrol, _, _ = prepare(tmp_path, monkeypatch)
    defaults = declared_defaults(patrol.generate_launch_description())
    assert defaults == {
        'headless': 'false',
        'use_rviz': 'true',
        'use_sim_time': 'true',
        'check_timeout': '90.0',
    }


def test_standard_adapter_arguments_override_conflicts(tmp_path, monkeypatch):
    patrol, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    site = replace(site, adapter_args={
        'headless': 'true', 'x_pose': '-99', 'world': '/wrong'})
    args = patrol.adapter_arguments(site, site_fixture.adapter_spec())
    context = LaunchContext()
    context.launch_configurations.update(headless='false', use_sim_time='true')
    values = [(perform(key, context), perform(value, context)) for key, value in args]
    assert values[-6:] == [
        ('use_sim_time', 'true'), ('x_pose', '1.50'), ('y_pose', '-2.00'),
        ('yaw', '0.30'), ('world', str(site.world)), ('headless', 'false')]
    assert values[0] == ('headless', 'true')
    assert ('x_pose', '-99') in values and ('world', '/wrong') in values


def test_only_standard_arguments_declared_by_the_adapter_are_passed(
        tmp_path, monkeypatch):
    """adapter 在 spec 里声明接受哪些标准参数，bringup 就只传哪些；z_pose 永远用适配器的默认值。"""
    patrol, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    spec = replace(site_fixture.adapter_spec(),
                   standard_args=('x_pose', 'z_pose', 'yaw'))
    keys = [key for key, _ in patrol.adapter_arguments(site, spec)]
    assert keys == ['x_pose', 'yaw', 'world', 'headless']


def test_rviz_is_gated_by_preflight_exit_code(tmp_path, monkeypatch):
    patrol, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    missing = SimpleNamespace(rviz=SimpleNamespace(patrol=None))
    assert isinstance(patrol.rviz_after_preflight(
        SimpleNamespace(returncode=1), None, site)[0], LogInfo)
    assert isinstance(patrol.rviz_after_preflight(
        SimpleNamespace(returncode=0), None, missing)[0], LogInfo)
    assert isinstance(patrol.rviz_after_preflight(
        SimpleNamespace(returncode=0), None, site)[0], Node)


def test_generation_wires_adapter_navigation_and_patrol_preflight(
        tmp_path, monkeypatch):
    patrol, site_path, _ = prepare(tmp_path, monkeypatch)
    description = patrol.generate_launch_description()
    includes = [
        item for item in description.entities
        if isinstance(item, IncludeLaunchDescription)
    ]
    assert len(includes) == 2
    context = LaunchContext()
    context.launch_configurations.update(
        use_sim_time='true', headless='false', use_rviz='true',
        check_timeout='90.0')
    locations = []
    for include in includes:
        args = {
            name: perform(value, context)
            for name, value in include.launch_arguments
        }
        source = include.launch_description_source
        source.get_launch_description(LaunchContext())
        locations.append(Path(source.location))
        if str(source.location).endswith('navigation.launch.py'):
            assert args['site'] == str(site_path)
            assert args['use_sim_time'] == 'true'
    assert any(path.name == 'adapter.launch.py' for path in locations)
    assert any(path.name == 'navigation.launch.py' for path in locations)
    preflight = next(
        item for item in description.entities if isinstance(item, Node))
    assert preflight._Node__node_executable == 'preflight'
    assert 'patrol' in preflight._Node__arguments
    handler = next(
        item for item in description.entities
        if type(item).__name__ == 'RegisterEventHandler')
    assert isinstance(handler.event_handler, OnProcessExit)
    source = LAUNCH.read_text(encoding='utf-8')
    assert 'site.require_task()' in source
    assert 'site.require_map_file()' in source


def test_patrol_capabilities_and_data_are_required(tmp_path, monkeypatch, capsys):
    patrol, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    for capability in ('navigation', 'patrol'):
        profile = replace(
            site.profile,
            capabilities=replace(site.profile.capabilities, **{capability: False}))
        monkeypatch.setattr(
            patrol, 'load_site_and_profile',
            lambda profile=profile: replace(site, profile=profile))
        with pytest.raises(SystemExit) as excinfo:
            patrol.generate_launch_description()
        assert excinfo.value.code == 1
        err = capsys.readouterr().err
        assert err.startswith('错误: patrol.launch.py 无法启动：')
        assert capability in err
    monkeypatch.setattr(
        patrol, 'load_site_and_profile', lambda: replace(site, task=None))
    with pytest.raises(SystemExit) as excinfo:
        patrol.generate_launch_description()
    assert excinfo.value.code == 1
    assert 'task_config' in capsys.readouterr().err
    broken = replace(site, map_yaml=site.map_yaml.with_name('missing.yaml'))
    monkeypatch.setattr(patrol, 'load_site_and_profile', lambda: broken)
    with pytest.raises(SystemExit) as excinfo:
        patrol.generate_launch_description()
    assert excinfo.value.code == 1
    assert '正式地图' in capsys.readouterr().err


def test_missing_site_is_reported_as_one_line_without_traceback(
        tmp_path, monkeypatch, capsys):
    """直接 ros2 launch 时异常会被 launch 包成一段 traceback；配置问题只报一行原因。"""
    monkeypatch.delenv('BIG_ROS2_SITE', raising=False)
    monkeypatch.chdir(tmp_path)
    with pytest.raises(SystemExit) as excinfo:
        load_launch().generate_launch_description()
    assert excinfo.value.code == 1
    err = capsys.readouterr().err
    assert err.startswith(
        '错误: patrol.launch.py 无法启动：必须通过 --site 或 BIG_ROS2_SITE 选择 site')
    assert 'Traceback' not in err
