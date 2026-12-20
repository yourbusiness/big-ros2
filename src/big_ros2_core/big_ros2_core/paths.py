import os
from pathlib import Path
import re

from .errors import ConfigError, SiteConfigError


_PACKAGE_NAME = re.compile(r'^[A-Za-z0-9_][A-Za-z0-9_.-]*$')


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
    if (not package or not _PACKAGE_NAME.fullmatch(package) or '..' in package
            or not separator or not relative or relative_path.is_absolute()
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
