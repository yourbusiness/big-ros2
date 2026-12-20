import argparse
import json
import os
from pathlib import Path
import sys


def _parser():
    parser = argparse.ArgumentParser(prog='big_ros2_site')
    subparsers = parser.add_subparsers(dest='command', required=True)
    for command in ('bootstrap', 'get', 'validate'):
        sub = subparsers.add_parser(command)
        sub.add_argument('--site')
        sub.add_argument('--workspace-root')
        if command == 'bootstrap':
            sub.add_argument('--format', choices=('shell', 'json'), default='shell')
            sub.add_argument('--json', action='store_const', dest='format',
                             const='json', default=argparse.SUPPRESS,
                             help='debug JSON output (equivalent to --format json)')
        if command == 'get':
            sub.add_argument('key')
        if command == 'validate':
            sub.add_argument('--need', choices=('mapping', 'patrol'), default='patrol')
    return parser


def _quote(value):
    return "'" + str(value).replace("'", "'\\''") + "'"


def _services():
    from .adapters import resolve_adapter
    from .paths import resolve_asset, resolve_site
    from .site_config import load_site_and_profile, load_site_config
    return (resolve_adapter, resolve_asset, resolve_site,
            load_site_and_profile, load_site_config)


def _bootstrap(args, env, services):
    from .paths import resolve_workspace_root

    _, resolve_asset, resolve_site, _, load_site_config = services
    workspace = resolve_workspace_root(args.workspace_root, env)
    site_path = resolve_site(args.site, workspace, env)
    config = load_site_config(site_path)
    runtime_env = None
    if config.runtime_env:
        runtime_env = resolve_asset(
            config.runtime_env, site_path.parent,
            workspace_root=workspace, env=env)
    values = {
        'BIG_ROS2_SITE': str(site_path),
        'BIG_ROS2_SITE_DIR': str(site_path.parent),
        'BIG_ROS2_RUNTIME_ENV': str(runtime_env) if runtime_env else '',
        'BIG_ROS2_RUNTIME_PATTERN': config.runtime_pattern,
    }
    if args.format == 'json':
        print(json.dumps(values, ensure_ascii=False))
    else:
        for key, value in values.items():
            print(f'{key}={_quote(value)}')
    return 0


def _get(args, env, services):
    resolve_adapter, _, _, load_site_and_profile, _ = services
    site = load_site_and_profile(args.site, args.workspace_root, env)
    values = {
        'site_dir': site.site_dir, 'site_path': site.site_path,
        'site_name': site.site_name, 'mode': site.profile.mode,
        'map_yaml': site.map_yaml, 'map_name': site.map_name,
        'dock_yaml': site.dock_yaml, 'task_yaml': site.task_yaml,
        'measurements': site.measurements, 'slam_params': site.slam_params,
        'world': site.world, 'nav2_overrides': site.nav2_overrides,
        'auto_route': site.auto_route, 'inner_route': site.inner_route,
        'rviz.mapping': site.rviz.mapping, 'rviz.patrol': site.rviz.patrol,
        'runtime_env': site.runtime_env, 'runtime_pattern': site.runtime_pattern,
        'adapter_id': site.profile.runtime.adapter,
        'profile.sensors.require_clock': site.profile.sensors.require_clock,
    }
    for name in ('scan', 'odom', 'joints', 'camera', 'clock', 'cmd_vel', 'battery'):
        values[f'profile.topics.{name}'] = getattr(site.profile.topics, name)
    for name in ('map', 'odom', 'base', 'scan', 'camera'):
        values[f'profile.frames.{name}'] = getattr(site.profile.frames, name)
    if args.key == 'adapter_launch_package':
        value = resolve_adapter(site.profile.runtime.adapter).launch_package
    elif args.key == 'adapter_launch_file':
        value = resolve_adapter(site.profile.runtime.adapter).launch_file
    elif args.key in values:
        value = values[args.key]
    else:
        raise ValueError(f'未知 key: {args.key}')
    if value is None:
        value = ''
    elif isinstance(value, bool):
        value = 'true' if value else 'false'
    print(value)
    return 0


def _validate(args, env, services):
    _, _, _, load_site_and_profile, _ = services
    site = load_site_and_profile(args.site, args.workspace_root, env)
    if args.need == 'patrol':
        site.require_task()
        site.require_map_file()
    print(f'校验通过: {site.site_name} ({args.need})')
    return 0


def main(argv=None, env=None):
    args = _parser().parse_args(argv)
    env = os.environ if env is None else env
    try:
        services = _services()
        if args.command == 'bootstrap':
            return _bootstrap(args, env, services)
        if args.command == 'get':
            return _get(args, env, services)
        return _validate(args, env, services)
    except ImportError as exc:
        if exc.name == 'yaml':
            print(
                '缺少 PyYAML：请安装 python3-yaml，或把 BIG_ROS2_PYTHON 设为已 source ROS 的 Python',
                file=sys.stderr)
            return 2
        raise
    except (ValueError, OSError) as exc:
        print(f'错误: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
