"""Generic contract checks for any configured site found on disk."""
import os
from pathlib import Path
import sys

import pytest
import yaml

from big_ros2_core.site_config import load_site_and_profile
from big_ros2_mapping import map_check
from big_ros2_mapping.route_driver import load_route

sys.path.insert(0, str(Path(__file__).resolve().parent))
import site_fixture  # noqa: E402

RVIZ_PLUGIN_PREFIXES = ('rviz_default_plugins/', 'nav2_rviz_plugins/')


def check_rviz_follows_the_profile(path, profile):
    """RViz 配置要能解析、固定坐标系跟 profile、只引用装得上的显示类型、地图显示看 /map。"""
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == profile.frames.map, path
    displays = manager['Displays']
    assert displays, f'{path} 没有任何显示项'
    for display in displays:
        assert display['Class'].startswith(RVIZ_PLUGIN_PREFIXES), (path, display['Class'])
    map_displays = [display for display in displays
                    if display['Class'] == 'rviz_default_plugins/Map'
                    and display.get('Name') == 'Map']
    assert map_displays, f'{path} 没有名为 Map 的地图显示'
    assert all(display['Topic']['Value'] == '/map' for display in map_displays), path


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
        assert site.map_yaml.parent == (site.site_dir / 'map').resolve()
        for asset in (site.dock_yaml, site.slam_params, site.world,
                      site.task_yaml, site.measurements, site.auto_route,
                      site.inner_route, site.runtime_env):
            if asset is not None:
                assert Path(asset).is_file(), asset
        for key in ('mapping', 'patrol'):
            rviz = getattr(site.rviz, key)
            if rviz is not None:
                check_rviz_follows_the_profile(rviz, site.profile)
        # 加载分两级（方案 4.2）：还没转正地图、还没配 task 的 site 也必须通过契约检查，
        # 地图与点位相关的断言只在对应数据存在时执行
        if site.task is not None:
            for waypoint in site.task.waypoints:
                assert waypoint.name
            charging = site.task.charging_point
            if charging is not None:
                assert charging.x == pytest.approx(site.dock.x)
                assert charging.y == pytest.approx(site.dock.y)
                assert charging.yaw == pytest.approx(site.dock.yaw)
        if site.map_yaml.exists():
            assert site.map_yaml.is_file()
            if site.task is not None:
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


def use_generic_site(monkeypatch, site_path):
    monkeypatch.setenv('BIG_ROS2_SITE', str(site_path))
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: site_fixture.adapter_spec())


def test_unmapped_site_without_task_passes_generic_contract(tmp_path, monkeypatch, capsys):
    """新建 site 先建图后配 task：这个阶段 00_selftest.sh 也要能跑过框架测试。"""
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=False, with_map=False, with_rviz=False)
    use_generic_site(monkeypatch, site_path)
    test_found_sites_satisfy_generic_contract(capsys)


def test_mapped_site_still_checks_points_against_map(tmp_path, monkeypatch, capsys):
    """放宽只针对还没有的数据：已建图、已配 task 的 site 照常检查点位。"""
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=True, with_map=True, with_rviz=False)
    use_generic_site(monkeypatch, site_path)
    # 夹具里的点位 (1.0, 1.0) 落在 1×1 的地图外
    with pytest.raises(AssertionError, match='点位不可用'):
        test_found_sites_satisfy_generic_contract(capsys)


def test_site_with_rviz_configs_passes_when_they_follow_the_profile(
        tmp_path, monkeypatch, capsys):
    """没有装 site 的机器上也要测到 RViz 检查：用夹具 site 的两份最小合法配置。"""
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=False, with_map=False, with_rviz=True)
    use_generic_site(monkeypatch, site_path)
    test_found_sites_satisfy_generic_contract(capsys)


def test_site_contract_rejects_rviz_whose_fixed_frame_is_not_the_map(
        tmp_path, monkeypatch, capsys):
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=False, with_map=False, with_rviz=True)
    rviz = site_path.parent / 'rviz/patrol.rviz'
    config = yaml.safe_load(rviz.read_text(encoding='utf-8'))
    config['Visualization Manager']['Global Options']['Fixed Frame'] = 'odom'
    rviz.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    use_generic_site(monkeypatch, site_path)
    with pytest.raises(AssertionError, match='patrol.rviz'):
        test_found_sites_satisfy_generic_contract(capsys)
