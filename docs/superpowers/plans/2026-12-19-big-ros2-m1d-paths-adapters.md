# big-ros2 M1d Paths and Adapters Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Implement deterministic site/asset/workspace resolution and isolated robot-adapter entry point discovery.

**Architecture:** Path resolution has explicit environment and package-finder injection for clean tests. Adapter discovery loads only the requested entry point during normal loading, while diagnostic listing reports invalid entries without silently dropping them.

**Tech Stack:** Python 3.11 standard library, ament index lazy loading, importlib.metadata, pytest.

---

### Task 1: Add failing path and adapter tests

**Files:**
- Create: `src/big_ros2_core/test/test_paths.py`
- Create: `src/big_ros2_core/test/test_adapters.py`

- [x] **Step 1: Write path tests**

### src/big_ros2_core/test/test_paths.py
```python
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
    for reference in ('pkg://demo', 'pkg://demo/../secret', 'pkg:///absolute'):
        with pytest.raises(ConfigError):
            resolve_asset(reference, tmp_path)
```

- [x] **Step 2: Write adapter tests**

### src/big_ros2_core/test/test_adapters.py
```python
import pytest

from big_ros2_core.adapters import (
    AdapterLoadError,
    AdapterNotFoundError,
    RobotAdapterSpec,
    list_adapters,
    resolve_adapter,
)


class EntryPoint:
    def __init__(self, name, factory):
        self.name = name
        self._factory = factory

    def load(self):
        return self._factory


def spec(adapter_id='generic', mode='sim'):
    return RobotAdapterSpec(
        id=adapter_id, mode=mode, launch_package='generic_package',
        launch_file='bringup.launch.py', supports_world=True,
        supports_headless=True,
    )


def test_resolve_loads_only_the_matching_entry_point(monkeypatch):
    calls = []

    def good():
        calls.append('good')
        return spec()

    def broken():
        calls.append('broken')
        raise RuntimeError('broken plugin')

    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('broken', broken), EntryPoint('generic', good)])
    assert resolve_adapter('generic') == spec()
    assert calls == ['good']


def test_resolve_reports_matching_plugin_failure(monkeypatch):
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('generic', lambda: (_ for _ in ()).throw(RuntimeError('bad describe')))])
    with pytest.raises(AdapterLoadError, match='generic.*bad describe'):
        resolve_adapter('generic')


def test_missing_adapter_lists_other_valid_ids(monkeypatch):
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('generic', lambda: spec())])
    with pytest.raises(AdapterNotFoundError, match='generic'):
        resolve_adapter('missing')


def test_list_skips_invalid_entries_but_reports_stderr(monkeypatch, capsys):
    entries = [
        EntryPoint('good', lambda: spec('good')),
        EntryPoint('raises', lambda: (_ for _ in ()).throw(RuntimeError('bad'))),
        EntryPoint('wrong_type', lambda: object()),
        EntryPoint('id_mismatch', lambda: spec('other')),
        EntryPoint('bad_mode', lambda: spec('bad_mode', mode='auto')),
    ]
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: entries)
    assert set(list_adapters()) == {'good'}
    errors = capsys.readouterr().err
    for name in ('raises', 'wrong_type', 'id_mismatch', 'bad_mode'):
        assert name in errors


def test_adapter_defaults_and_frozen_spec():
    value = spec()
    assert value.standard_args == ('use_sim_time', 'x_pose', 'y_pose', 'z_pose', 'yaw')
    with pytest.raises((AttributeError, TypeError)):
        value.id = 'changed'
```

- [x] **Step 3: Verify RED**

Run both test files with `PYTHONPATH=src/big_ros2_core`; expected collection failure for `paths.py` and `adapters.py`.

### Task 2: Implement path resolution

**Files:**
- Modify: `src/big_ros2_core/big_ros2_core/errors.py`
- Create: `src/big_ros2_core/big_ros2_core/paths.py`

- [x] **Step 1: Add SiteConfigError**

Append to `errors.py`:

```python
class SiteConfigError(ConfigError):
    """Site selection, loading, or cross-file validation failed."""
```

- [x] **Step 2: Implement paths**

### src/big_ros2_core/big_ros2_core/paths.py
```python
import os
from pathlib import Path

from .errors import ConfigError, SiteConfigError


def _absolute(path):
    return Path(path).expanduser().absolute()


def _ament_finder():
    try:
        from ament_index_python.packages import (
            PackageNotFoundError,
            get_package_share_directory,
        )
    except ImportError:
        return None, ()
    return get_package_share_directory, PackageNotFoundError


def resolve_workspace_root(explicit=None, env=None, find_package=None):
    env = os.environ if env is None else env
    if explicit:
        return _absolute(explicit)
    if env.get('BIG_ROS2_WS_ROOT'):
        return _absolute(env['BIG_ROS2_WS_ROOT'])
    default_finder, missing_error = _ament_finder()
    finder = find_package or default_finder
    if finder is not None:
        try:
            share = Path(finder('big_ros2_core'))
            return _absolute(share).parents[3]
        except missing_error:
            pass
        except ImportError:
            pass
    return Path.cwd().absolute()


def _site_file(path):
    path = _absolute(path)
    return path / 'site.yaml' if path.is_dir() else path


def _available_sites(directory):
    if not directory.is_dir():
        return []
    return sorted(
        path.name for path in directory.iterdir()
        if path.is_dir() and (path / 'site.yaml').is_file())


def resolve_site(site_ref, workspace_root, env=None):
    env = os.environ if env is None else env
    reference = site_ref or env.get('BIG_ROS2_SITE')
    workspace_root = _absolute(workspace_root)
    sites_dir = _absolute(env.get('BIG_ROS2_SITES_DIR', workspace_root / 'sites'))
    available = _available_sites(sites_dir)
    if not reference:
        raise SiteConfigError(
            f'必须通过 --site 或 BIG_ROS2_SITE 选择 site；可用: {available}')
    reference = str(reference).strip()
    path = Path(reference).expanduser()
    candidates = [path] if path.is_absolute() else [Path.cwd() / path, workspace_root / path]
    tried = []
    for candidate in candidates:
        resolved = _site_file(candidate)
        tried.append(resolved)
        if resolved.is_file():
            return resolved.resolve()
    if not path.is_absolute() and len(path.parts) == 1:
        resolved = sites_dir / reference / 'site.yaml'
        tried.append(resolved)
        if resolved.is_file():
            return resolved.resolve()
    raise SiteConfigError(
        f'找不到 site {reference!r}；尝试过: {tried}；可用 site id: {available}')


def _pkg_parts(reference):
    body = reference[6:]
    package, separator, relative = body.partition('/')
    relative_path = Path(relative)
    if (not package or not separator or not relative or relative_path.is_absolute()
            or '..' in relative_path.parts):
        raise ConfigError(f'非法 pkg:// 引用: {reference}')
    return package, relative


def resolve_asset(ref, base_dir, find_package=None, workspace_root=None, env=None):
    env = os.environ if env is None else env
    if not isinstance(ref, str) or not ref.strip():
        raise ConfigError('资产路径必须是非空字符串')
    ref = ref.strip()
    path = Path(ref).expanduser()
    if not ref.startswith('pkg://'):
        if not path.is_absolute() and path.parts and path.parts[0] == 'src':
            raise ConfigError('资产引用禁止以 src/ 开头')
        candidate = path if path.is_absolute() else Path(base_dir) / path
        candidate = _absolute(candidate)
        if candidate.exists():
            return candidate
        raise ConfigError(f'资产不存在: {ref}；尝试过: {[candidate]}')

    package, relative = _pkg_parts(ref)
    workspace = resolve_workspace_root(workspace_root, env, find_package)
    candidates = []
    default_finder, missing_error = _ament_finder()
    finder = find_package or default_finder
    if finder is not None:
        try:
            candidates.append(Path(finder(package)) / relative)
        except missing_error:
            pass
    install_roots = []
    if env.get('BIG_ROS2_EXT_WS'):
        install_roots.append(Path(env['BIG_ROS2_EXT_WS']) / 'install')
    default_ext = workspace.parent / 'big-ros2-extensions' / 'install'
    if default_ext.is_dir():
        install_roots.append(default_ext)
    for root in install_roots:
        candidates.append(root / package / 'share' / package / relative)
        candidates.append(root / 'share' / package / relative)
    for variable in ('COLCON_PREFIX_PATH', 'AMENT_PREFIX_PATH'):
        for item in env.get(variable, '').split(os.pathsep):
            if item:
                candidates.append(Path(item) / 'share' / package / relative)
    tried = []
    seen = set()
    for candidate in candidates:
        candidate = _absolute(candidate)
        if candidate in seen:
            continue
        seen.add(candidate)
        tried.append(candidate)
        if candidate.exists():
            return candidate
    raise ConfigError(f'找不到资产 {ref!r}；尝试过: {tried}')
```

- [x] **Step 3: Run path tests**

Expected: all path tests pass. Note that `resolve_workspace_root` deliberately does not resolve symlinks on the share path, preserving isolated-install ancestry under `--symlink-install`.

### Task 3: Implement adapter discovery

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/adapters.py`

- [x] **Step 1: Write adapter implementation**

### src/big_ros2_core/big_ros2_core/adapters.py
```python
from dataclasses import dataclass
from importlib import metadata
import sys

from .errors import ConfigError


ENTRY_POINT_GROUP = 'big_ros2.robot_adapters'


class AdapterError(ConfigError):
    pass


class AdapterLoadError(AdapterError):
    pass


class AdapterNotFoundError(AdapterError):
    pass


@dataclass(frozen=True)
class RobotAdapterSpec:
    id: str
    mode: str
    launch_package: str
    launch_file: str
    supports_world: bool = False
    supports_headless: bool = False
    standard_args: tuple[str, ...] = (
        'use_sim_time', 'x_pose', 'y_pose', 'z_pose', 'yaw')


def _entry_points():
    points = metadata.entry_points()
    if hasattr(points, 'select'):
        return tuple(points.select(group=ENTRY_POINT_GROUP))
    return tuple(points.get(ENTRY_POINT_GROUP, ()))


def _validated_spec(entry_point):
    value = entry_point.load()
    spec = value()
    if not isinstance(spec, RobotAdapterSpec):
        raise ValueError('describe() 必须返回 RobotAdapterSpec')
    if spec.id != entry_point.name:
        raise ValueError(f'spec.id={spec.id!r} 与 entry point 名不一致')
    if not spec.id or spec.mode not in ('sim', 'real'):
        raise ValueError('adapter id 必须非空且 mode 必须是 sim 或 real')
    if not spec.launch_package or not spec.launch_file:
        raise ValueError('launch_package 和 launch_file 必须非空')
    if not isinstance(spec.supports_world, bool) or not isinstance(spec.supports_headless, bool):
        raise ValueError('supports_world/supports_headless 必须是 bool')
    if (not isinstance(spec.standard_args, tuple)
            or any(not isinstance(item, str) or not item for item in spec.standard_args)):
        raise ValueError('standard_args 必须是非空字符串 tuple')
    return spec


def list_adapters():
    result = {}
    for entry_point in _entry_points():
        try:
            spec = _validated_spec(entry_point)
            result[spec.id] = spec
        except Exception as exc:
            print(f'adapter entry point {entry_point.name} 加载失败: {exc}', file=sys.stderr)
    return result


def resolve_adapter(adapter_id):
    matches = [item for item in _entry_points() if item.name == adapter_id]
    if not matches:
        available = ', '.join(sorted(list_adapters())) or '<none>'
        raise AdapterNotFoundError(
            f'找不到 adapter {adapter_id!r}；合法可用 id: {available}')
    if len(matches) != 1:
        raise AdapterLoadError(f'adapter {adapter_id!r} 注册了重复 entry point')
    entry_point = matches[0]
    try:
        return _validated_spec(entry_point)
    except Exception as exc:
        raise AdapterLoadError(
            f'adapter entry point {entry_point.name} 加载失败: {exc}') from exc
```

- [x] **Step 2: Run adapter tests**

Expected: all adapter tests pass, matching bad plugins raise `AdapterLoadError`, unrelated bad plugins are not loaded by `resolve_adapter`.

### Task 4: Regression verification

- [x] **Step 1: Run all core source tests and colcon core tests**

Expected: all tests pass with zero errors/failures. Run the same build/test commands as M1b.

- [x] **Step 2: Verify boundaries and plan state**

Ensure no ROS runtime or concrete robot identifiers appear in production core modules and both new modules remain below 500 lines. Mark completed steps only after observed passing output.
