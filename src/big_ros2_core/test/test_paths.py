from pathlib import Path

import pytest

from big_ros2_core.errors import ConfigError, SiteConfigError
from big_ros2_core.paths import resolve_asset, resolve_site, resolve_workspace_root


def test_workspace_root_precedence_and_share_derivation(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    env = {'BIG_ROS2_WS_ROOT': str(tmp_path / 'env')}
    assert resolve_workspace_root(tmp_path / 'explicit', env) == tmp_path / 'explicit'
    assert resolve_workspace_root(None, env) == tmp_path / 'env'
    share = tmp_path / 'ws/install/big_ros2_core/share/big_ros2_core'
    assert resolve_workspace_root(
        None, {}, find_package=lambda name: share) == tmp_path / 'ws'
    assert resolve_workspace_root(None, {}, find_package=lambda name: (_ for _ in ()).throw(ImportError())) == tmp_path


def test_resolve_site_supports_absolute_relative_directory_and_id(tmp_path, monkeypatch):
    workspace = tmp_path / 'ws'
    sites = workspace / 'sites'
    site = sites / 'alpha' / 'site.yaml'
    site.parent.mkdir(parents=True)
    site.write_text('name: alpha\n', encoding='utf-8')
    assert resolve_site(str(site), workspace, {}) == site
    assert resolve_site(str(site.parent), workspace, {}) == site
    monkeypatch.chdir(tmp_path)
    relative = tmp_path / 'relative'
    relative.mkdir()
    (relative / 'site.yaml').write_text('name: relative\n', encoding='utf-8')
    assert resolve_site('relative', workspace, {}) == relative / 'site.yaml'
    assert resolve_site('alpha', workspace, {}) == site
    assert resolve_site('alpha', workspace, {'BIG_ROS2_SITE': str(site)}) == site


def test_missing_site_lists_available_ids(tmp_path):
    workspace = tmp_path / 'ws'
    available = workspace / 'sites/available/site.yaml'
    available.parent.mkdir(parents=True)
    available.write_text('name: available\n', encoding='utf-8')
    with pytest.raises(SiteConfigError, match='available'):
        resolve_site('missing', workspace, {})
    with pytest.raises(SiteConfigError, match='必须'):
        resolve_site(None, workspace, {})


def test_asset_absolute_relative_and_src_guard(tmp_path):
    absolute = tmp_path / 'asset.yaml'
    absolute.write_text('x: 1\n', encoding='utf-8')
    assert resolve_asset(str(absolute), tmp_path) == absolute
    assert resolve_asset('asset.yaml', tmp_path) == absolute
    with pytest.raises(ConfigError, match='src/'):
        resolve_asset('src/asset.yaml', tmp_path)
    with pytest.raises(ConfigError, match='尝试过'):
        resolve_asset('missing.yaml', tmp_path)


def test_pkg_asset_uses_ament_then_extension_prefixes(tmp_path):
    base = tmp_path / 'site'
    workspace = tmp_path / 'big-ros2'
    ext = tmp_path / 'big-ros2-extensions'
    asset = ext / 'install/demo/share/demo/config/profile.yaml'
    asset.parent.mkdir(parents=True)
    asset.write_text('name: generic\n', encoding='utf-8')
    assert resolve_asset(
        'pkg://demo/config/profile.yaml', base, workspace_root=workspace,
        env={}, find_package=lambda name: tmp_path / 'missing-share',
    ) == asset


def test_pkg_asset_falls_back_when_ament_is_unavailable_or_package_missing(tmp_path, monkeypatch):
    base = tmp_path / 'site'
    prefix = tmp_path / 'prefix'
    asset = prefix / 'share/demo/config/runtime.env'
    asset.parent.mkdir(parents=True)
    asset.write_text('# environment\n', encoding='utf-8')
    monkeypatch.setattr('big_ros2_core.paths._ament_finder', lambda: (None, ()))
    assert resolve_asset(
        'pkg://demo/config/runtime.env', base,
        env={'COLCON_PREFIX_PATH': str(prefix)}) == asset

    class Missing(Exception):
        pass

    def missing(name):
        raise Missing(name)

    monkeypatch.setattr('big_ros2_core.paths._ament_finder', lambda: (missing, Missing))
    assert resolve_asset(
        'pkg://demo/config/runtime.env', base,
        env={'AMENT_PREFIX_PATH': str(prefix)}) == asset


def test_pkg_asset_rejects_malformed_or_parent_traversal(tmp_path):
    for reference in ('pkg://demo', 'pkg://demo/../secret', 'pkg:///absolute',
                      'pkg://../secret', 'pkg://./config/x'):
        with pytest.raises(ConfigError):
            resolve_asset(reference, tmp_path)
