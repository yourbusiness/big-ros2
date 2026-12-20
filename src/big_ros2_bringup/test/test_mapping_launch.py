import importlib.util
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.utilities import normalize_to_list_of_substitutions
from launch_ros.actions import Node

from big_ros2_core.site_config import load_site_and_profile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import site_fixture  # noqa: E402

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'mapping.launch.py'


def load_launch():
    spec = importlib.util.spec_from_file_location('big_mapping_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def prepare(tmp_path, monkeypatch, *, with_task=False, with_map=False,
            with_rviz=True):
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=with_task, with_map=with_map, with_rviz=with_rviz)
    adapter_share = site_fixture.write_adapter_share(tmp_path)
    mapping_share = tmp_path / 'mapping_share'
    slam_launch = mapping_share / 'launch' / 'slam.launch.py'
    slam_launch.parent.mkdir(parents=True, exist_ok=True)
    slam_launch.write_text(
        'from launch import LaunchDescription\n'
        'def generate_launch_description():\n'
        '    return LaunchDescription([])\n', encoding='utf-8')
    monkeypatch.setenv('BIG_ROS2_SITE', str(site_path))
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: site_fixture.adapter_spec())
    mapping = load_launch()
    monkeypatch.setattr(
        mapping, 'resolve_adapter', lambda _: site_fixture.adapter_spec())
    original = mapping.get_package_share_directory

    def share_for(name):
        if name == 'generic_adapter':
            return str(adapter_share)
        if name == 'big_ros2_mapping':
            return str(mapping_share)
        return original(name)

    monkeypatch.setattr(mapping, 'get_package_share_directory', share_for)
    return mapping, site_path, adapter_share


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


def test_mapping_defaults_are_generic_and_sim_time_comes_from_profile(
        tmp_path, monkeypatch):
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    defaults = declared_defaults(mapping.generate_launch_description())
    assert defaults == {
        'headless': 'true',
        'use_rviz': 'true',
        'use_sim_time': 'true',
        'check_timeout': '90.0',
    }


def test_standard_adapter_arguments_override_conflicts(tmp_path, monkeypatch):
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    site = replace(site, adapter_args={
        'headless': 'false', 'x_pose': '-99', 'world': '/wrong'})
    args = mapping.adapter_arguments(site, site_fixture.adapter_spec())
    context = LaunchContext()
    context.launch_configurations.update(headless='true', use_sim_time='true')
    values = [(perform(key, context), perform(value, context)) for key, value in args]
    assert values[-6:] == [
        ('use_sim_time', 'true'), ('x_pose', '1.50'), ('y_pose', '-2.00'),
        ('yaw', '0.30'), ('world', str(site.world)), ('headless', 'true')]
    assert values[0] == ('headless', 'false')
    assert ('x_pose', '-99') in values and ('world', '/wrong') in values


def test_only_standard_arguments_declared_by_the_adapter_are_passed(
        tmp_path, monkeypatch):
    """adapter 在 spec 里声明接受哪些标准参数，bringup 就只传哪些；z_pose 永远用适配器的默认值。"""
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    spec = replace(site_fixture.adapter_spec(),
                   standard_args=('x_pose', 'z_pose', 'yaw'))
    keys = [key for key, _ in mapping.adapter_arguments(site, spec)]
    assert keys == ['x_pose', 'yaw', 'world', 'headless']


def test_rviz_is_gated_by_preflight_exit_code(tmp_path, monkeypatch):
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    missing = SimpleNamespace(rviz=SimpleNamespace(mapping=None))
    failed = SimpleNamespace(returncode=1)
    assert isinstance(mapping.rviz_after_preflight(failed, None, site)[0], LogInfo)
    assert isinstance(mapping.rviz_after_preflight(
        SimpleNamespace(returncode=0), None, missing)[0], LogInfo)
    assert isinstance(mapping.rviz_after_preflight(
        SimpleNamespace(returncode=0), None, site)[0], Node)


def test_cold_site_without_task_or_promoted_map_generates_launch(
        tmp_path, monkeypatch):
    mapping, site_path, _ = prepare(
        tmp_path, monkeypatch, with_task=False, with_map=False, with_rviz=False)
    description = mapping.generate_launch_description()
    assert not (site_path.parent / 'map/map.yaml').exists()
    assert len([
        item for item in description.entities
        if isinstance(item, IncludeLaunchDescription)
    ]) == 2


def test_generated_adapter_launch_path_is_the_installed_launch_file(
        tmp_path, monkeypatch):
    mapping, _, adapter_share = prepare(tmp_path, monkeypatch)
    description = mapping.generate_launch_description()
    include = next(
        item for item in description.entities
        if isinstance(item, IncludeLaunchDescription))
    source = include.launch_description_source
    source.get_launch_description(LaunchContext())
    location = source.location
    assert Path(location) == adapter_share / 'launch' / 'adapter.launch.py'
    assert Path(location).is_file()


def test_mapping_capability_is_required(tmp_path, monkeypatch, capsys):
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    profile = replace(
        site.profile,
        capabilities=replace(site.profile.capabilities, mapping=False))
    monkeypatch.setattr(
        mapping, 'load_site_and_profile',
        lambda: replace(site, profile=profile))
    with pytest.raises(SystemExit) as excinfo:
        mapping.generate_launch_description()
    assert excinfo.value.code == 1
    err = capsys.readouterr().err
    assert err.startswith('错误: mapping.launch.py 无法启动：')
    assert 'mapping' in err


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
        '错误: mapping.launch.py 无法启动：必须通过 --site 或 BIG_ROS2_SITE 选择 site')
    assert 'Traceback' not in err


def test_generation_wires_adapter_slam_and_mapping_preflight(
        tmp_path, monkeypatch):
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    description = mapping.generate_launch_description()
    assert len([
        item for item in description.entities
        if isinstance(item, IncludeLaunchDescription)
    ]) == 2
    assert len([
        item for item in description.entities if isinstance(item, Node)
    ]) == 1
    source = LAUNCH.read_text(encoding='utf-8')
    assert 'launch_arguments=adapter_arguments(site, spec)' in source
    assert "'--check-set', 'mapping'" in source
    assert 'site.require_task' not in source
    assert 'site.require_map_file' not in source
