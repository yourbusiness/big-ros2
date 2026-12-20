"""Launch --show-args checks with a real site and installed adapter."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from big_ros2_core.adapters import resolve_adapter
from big_ros2_core.errors import ConfigError
from big_ros2_core.site_config import load_site_and_profile


def find_site():
    env = os.environ
    if env.get('BIG_ROS2_SITE'):
        return Path(env['BIG_ROS2_SITE'])
    workspace = Path(__file__).resolve().parents[3]
    sites_dir = workspace / 'sites'
    if sites_dir.is_dir():
        for child in sorted(sites_dir.iterdir()):
            if (child / 'site.yaml').is_file():
                return child / 'site.yaml'
    return None


def show_args(package, launch_file, site_path=None):
    """跑 ros2 launch ... --show-args，返回结果但不判断成败。"""
    env = os.environ.copy()
    if site_path is not None:
        env['BIG_ROS2_SITE'] = str(site_path)
    return subprocess.run(
        ['ros2', 'launch', package, launch_file, '--show-args'],
        capture_output=True, text=True, env=env, timeout=30)


def run_show_args(package, launch_file, site_path=None):
    if shutil.which('ros2') is None or not os.environ.get('ROS_DISTRO'):
        pytest.skip('需要先 source ROS 环境')
    proc = show_args(package, launch_file, site_path)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    return proc.stdout + proc.stderr


def adapter_missing(exc):
    seen = exc
    while seen is not None:
        if type(seen).__name__ == 'AdapterNotFoundError':
            return True
        seen = seen.__cause__
    return False


def test_bringup_launches_list_expected_arguments():
    site_path = find_site()
    if site_path is None:
        pytest.skip('site 数据由 site 仓库提供')
    try:
        site = load_site_and_profile(site_path)
    except ConfigError as exc:
        if adapter_missing(exc):
            pytest.skip('适配器未安装')
        raise
    mapping = run_show_args(
        'big_ros2_bringup', 'mapping.launch.py', site.site_path)
    for name in ('headless', 'use_rviz', 'use_sim_time', 'check_timeout'):
        assert name in mapping
    spec = resolve_adapter(site.profile.runtime.adapter)
    adapter = run_show_args(spec.launch_package, spec.launch_file)
    assert 'world' in adapter or 'headless' in adapter
    if site.task is None or not site.map_yaml.is_file():
        # 冷启动 site（方案 4.2 的第一级）：巡检层必须拒绝启动，
        # 并且只报一行原因，而不是让 ros2 launch 甩一段 traceback
        rejected = show_args('big_ros2_bringup', 'patrol.launch.py', site.site_path)
        assert rejected.returncode == 1, rejected.stdout + rejected.stderr
        assert 'Traceback' not in rejected.stderr
        assert ('site 未配置 task_config' in rejected.stderr
                or '正式地图不存在' in rejected.stderr)
        return
    patrol = run_show_args(
        'big_ros2_bringup', 'patrol.launch.py', site.site_path)
    for name in ('headless', 'use_rviz', 'use_sim_time', 'check_timeout'):
        assert name in patrol
    navigation = run_show_args(
        'big_ros2_navigation', 'navigation.launch.py', site.site_path)
    for name in ('site', 'use_sim_time', 'autostart', 'use_composition'):
        assert name in navigation
