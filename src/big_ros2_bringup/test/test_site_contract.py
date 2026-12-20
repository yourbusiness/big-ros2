"""Generic contract checks for any configured site found on disk."""
import os
from pathlib import Path

import pytest

from big_ros2_core.site_config import load_site_and_profile
from big_ros2_mapping import map_check
from big_ros2_mapping.route_driver import load_route


def find_sites():
    env = os.environ
    if env.get('BIG_ROS2_SITE'):
        return [Path(env['BIG_ROS2_SITE'])]
    roots = []
    if env.get('BIG_ROS2_SITES_DIR'):
        roots.append(Path(env['BIG_ROS2_SITES_DIR']))
    workspace = Path(__file__).resolve().parents[3]
    if (workspace / 'sites').is_dir():
        roots.append(workspace / 'sites')
    found = []
    for root in roots:
        if not root.is_dir():
            continue
        for child in sorted(root.iterdir()):
            if (child / 'site.yaml').is_file():
                found.append(child / 'site.yaml')
    return found


def adapter_missing(exc):
    seen = exc
    while seen is not None:
        if type(seen).__name__ == 'AdapterNotFoundError':
            return True
        seen = seen.__cause__
    return False


def test_found_sites_satisfy_generic_contract(capsys):
    sites = find_sites()
    if not sites:
        pytest.skip('site 数据由 site 仓库提供')
    checked = 0
    for site_path in sites:
        try:
            site = load_site_and_profile(site_path)
        except Exception as exc:
            if adapter_missing(exc):
                pytest.skip('适配器未安装，跳过真实 site 契约检查')
            raise
        checked += 1
        assert site.map_yaml.is_file()
        assert site.map_yaml.parent == (site.site_dir / 'map').resolve()
        for asset in (site.dock_yaml, site.slam_params, site.world,
                      site.task_yaml, site.measurements, site.auto_route,
                      site.inner_route, site.runtime_env):
            if asset is not None:
                assert Path(asset).is_file(), asset
        if site.task is not None:
            for waypoint in site.task.waypoints:
                assert waypoint.name
            charging = site.task.charging_point
            if charging is not None:
                assert charging.x == pytest.approx(site.dock.x)
                assert charging.y == pytest.approx(site.dock.y)
                assert charging.yaw == pytest.approx(site.dock.yaw)
            code = map_check.main(
                [str(site.map_yaml), '--site', str(site.site_path)])
            output = capsys.readouterr().out
            assert code == 0, output
            assert '所有点位在空闲格' in output
        for route in (site.auto_route, site.inner_route):
            if route is not None:
                parsed = load_route(route, site.profile)
                assert parsed['segments']
    assert checked >= 1
