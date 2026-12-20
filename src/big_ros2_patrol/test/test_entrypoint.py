"""Entrypoint capability gates, output-dir resolution, and exit codes."""
from types import SimpleNamespace

import pytest

from big_ros2_core.errors import ConfigError, SiteConfigError
from big_ros2_patrol import node


def test_build_patrol_client_requires_navigation_and_patrol(monkeypatch):
    calls = []

    class Profile:
        def require(self, capability):
            calls.append(capability)
            if capability == 'patrol':
                raise ConfigError('profile generic 未启用 capability: patrol')

    class Site:
        profile = Profile()

        def require_task(self):
            calls.append('task')
            return SimpleNamespace(name='task')

        def require_map_file(self):
            calls.append('map')
            return '/tmp/map.yaml'

    monkeypatch.setattr(node, 'load_site_and_profile', lambda ref: Site())
    with pytest.raises(ConfigError, match='patrol'):
        node.build_patrol_client('generic')
    assert calls == ['navigation', 'patrol']


def test_build_patrol_client_checks_capabilities_then_task_and_map(monkeypatch):
    calls = []

    class Profile:
        def require(self, capability):
            calls.append(capability)

    class Site:
        profile = Profile()

        def require_task(self):
            calls.append('task')
            return SimpleNamespace(name='task')

        def require_map_file(self):
            calls.append('map')
            return '/tmp/map.yaml'

    site = Site()
    monkeypatch.setattr(node, 'load_site_and_profile', lambda ref: site)
    monkeypatch.setattr(
        node, 'PatrolClient',
        lambda loaded, action_name: (loaded, action_name))
    assert node.build_patrol_client('generic', action_name='go') == (site, 'go')
    assert calls == ['navigation', 'patrol', 'task', 'map']


def test_missing_task_fails_before_creating_patrol_client(monkeypatch):
    def fail():
        raise SiteConfigError('site 未配置 task_config：先完成建图并测绘点位')

    site = SimpleNamespace(
        profile=SimpleNamespace(require=lambda capability: None),
        require_task=fail)
    created = []
    monkeypatch.setattr(node, 'load_site_and_profile', lambda ref: site)
    monkeypatch.setattr(node, 'PatrolClient', lambda *args, **kwargs: created.append(1))
    with pytest.raises(SiteConfigError, match='task_config'):
        node.build_patrol_client('generic')
    assert created == []


def test_resolve_output_dir_prefers_explicit_and_env(tmp_path, monkeypatch):
    workspace = tmp_path / 'ws'
    workspace.mkdir()
    monkeypatch.setenv('BIG_ROS2_WS_ROOT', str(workspace))
    monkeypatch.delenv('BIG_ROS2_OUTPUT_ROOT', raising=False)
    assert node.resolve_output_dir() == str(workspace / 'patrol_results')
    assert node.resolve_output_dir('custom') == str(workspace / 'custom')
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(tmp_path / 'root'))
    assert node.resolve_output_dir() == str(tmp_path / 'root' / 'patrol_results')


def test_main_maps_run_status_to_exit_codes(monkeypatch):
    initialized = []
    shutdowns = []
    monkeypatch.setattr(node.rclpy, 'init', lambda *a, **k: initialized.append(1))
    monkeypatch.setattr(node.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(node.rclpy, 'shutdown', lambda *a, **k: shutdowns.append(1))
    cases = (
        ('succeeded', 0),
        ('completed_with_skips', 0),
        ('interrupted', 130),
        ('failed', 1),
        ('charge_failed', 1),
    )
    for status, expected in cases:
        monkeypatch.setattr(node, 'run', lambda status=status: status)
        assert node.main([]) == expected
    assert len(initialized) == len(cases)
    assert len(shutdowns) == len(cases)


def test_run_returns_failed_when_site_config_cannot_load(tmp_path):
    missing = tmp_path / 'missing.yaml'
    assert node.run(['--site', str(missing)]) == 'failed'
    assert list(tmp_path.iterdir()) == []
