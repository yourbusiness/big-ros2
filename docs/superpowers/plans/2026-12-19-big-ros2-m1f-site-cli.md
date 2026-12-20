# big-ros2 M1f Site CLI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Add bootstrap/get/validate CLI commands that shell scripts can consume without ROS, jq, or pre-sourced runtime environments.

**Architecture:** Keep all YAML-dependent imports inside command execution so `--help` always works and missing PyYAML produces exit code 2 with an actionable message. Bootstrap loads only site YAML and runtime paths; get/validate use the full two-level loader without implicitly requiring task/map.

**Tech Stack:** Python 3.11 argparse, json, shlex-compatible shell quoting, pytest subprocesses.

---

### Task 1: Write failing CLI tests

**Files:**
- Create: `src/big_ros2_core/test/test_site_cli.py`

- [x] **Step 1: Add CLI tests**

### src/big_ros2_core/test/test_site_cli.py
```python
import os
from pathlib import Path
import shlex
import subprocess
import sys

import yaml

from big_ros2_core.adapters import RobotAdapterSpec
from big_ros2_core.site_cli import main
from test_site_config import adapter, make_site, write_yaml


def test_help_and_missing_yaml_have_no_traceback(tmp_path):
    env = dict(os.environ)
    env['PYTHONPATH'] = str(Path(__file__).resolve().parents[1])
    help_result = subprocess.run(
        [sys.executable, '-S', '-m', 'big_ros2_core.site_cli', '--help'],
        env=env, text=True, capture_output=True, check=False)
    assert help_result.returncode == 0
    assert 'Traceback' not in help_result.stderr
    result = subprocess.run(
        [sys.executable, '-S', '-m', 'big_ros2_core.site_cli', 'bootstrap',
         '--site', 'unused', '--workspace-root', str(tmp_path)],
        env=env, text=True, capture_output=True, check=False)
    assert result.returncode == 2
    assert 'PyYAML' in result.stderr
    assert 'Traceback' not in result.stderr


def test_bootstrap_does_not_load_profile_or_adapter(tmp_path, capsys):
    site_path = make_site(tmp_path / 'with space')
    (site_path.parent / 'profile.yaml').unlink()
    (site_path.parent / 'runtime.env').write_text('# runtime\n', encoding='utf-8')
    data = yaml.safe_load(site_path.read_text())
    data['runtime_env'] = 'runtime.env'
    data['runtime_pattern'] = "process it's running"
    write_yaml(site_path, data)
    assert main(['bootstrap', '--site', str(site_path),
                 '--workspace-root', str(tmp_path)], env={}) == 0
    lines = capsys.readouterr().out.splitlines()
    values = dict(item.split('=', 1) for item in shlex.split('\n'.join(lines)))
    assert values['BIG_ROS2_SITE'] == str(site_path)
    assert values['BIG_ROS2_SITE_DIR'] == str(site_path.parent)
    assert values['BIG_ROS2_RUNTIME_ENV'] == str(site_path.parent / 'runtime.env')
    assert values['BIG_ROS2_RUNTIME_PATTERN'] == "process it's running"


def test_bootstrap_resolves_pkg_runtime_before_ros_is_sourced(tmp_path, capsys):
    workspace = tmp_path / 'big-ros2'
    site_path = make_site(workspace / 'site')
    runtime = (tmp_path / 'big-ros2-extensions/install/demo/share/demo/config/runtime.env')
    runtime.parent.mkdir(parents=True)
    runtime.write_text('# runtime\n', encoding='utf-8')
    data = yaml.safe_load(site_path.read_text())
    data['runtime_env'] = 'pkg://demo/config/runtime.env'
    write_yaml(site_path, data)
    assert main(['bootstrap', '--site', str(site_path),
                 '--workspace-root', str(workspace)], env={}) == 0
    output = capsys.readouterr().out
    assert str(runtime) in output


def test_get_paths_adapter_and_profile_scalars(tmp_path, monkeypatch, capsys):
    site_path = make_site(tmp_path)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    monkeypatch.setattr('big_ros2_core.adapters.resolve_adapter', lambda _: adapter())
    base = ['get', '--site', str(site_path), '--workspace-root', str(tmp_path)]
    for key, expected in (
        ('site_name', 'generic_site'), ('mode', 'sim'),
        ('adapter_id', 'generic'), ('adapter_launch_package', 'generic'),
        ('adapter_launch_file', 'launch.py'), ('profile.topics.scan', '/scan'),
        ('profile.frames.base', 'base'), ('profile.sensors.require_clock', 'true'),
        ('task_yaml', ''), ('rviz.mapping', ''),
    ):
        assert main(base + [key], env={}) == 0
        assert capsys.readouterr().out == expected + '\n'
    assert main(base + ['unknown'], env={}) == 1
    assert '未知 key' in capsys.readouterr().err


def test_validate_levels_enforce_task_and_map_only_for_patrol(
        tmp_path, monkeypatch, capsys):
    site_path = make_site(tmp_path)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    base = ['validate', '--site', str(site_path), '--workspace-root', str(tmp_path)]
    assert main(base + ['--need', 'mapping'], env={}) == 0
    capsys.readouterr()
    assert main(base + ['--need', 'patrol'], env={}) == 1
    assert 'task_config' in capsys.readouterr().err
    complete = make_site(tmp_path / 'complete', with_task=True)
    base = ['validate', '--site', str(complete),
            '--workspace-root', str(tmp_path)]
    assert main(base + ['--need', 'patrol'], env={}) == 1
    assert '正式地图' in capsys.readouterr().err
    map_path = complete.parent / 'map/map.yaml'
    map_path.parent.mkdir()
    map_path.write_text('image: map.pgm\n', encoding='utf-8')
    assert main(base + ['--need', 'patrol'], env={}) == 0
```

- [x] **Step 2: Verify RED**

Run with source `PYTHONPATH` and the test directory on `PYTHONPATH` so the shared generic fixture module can be imported. Expected collection failure because `site_cli.py` does not exist.

### Task 2: Implement the CLI

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/site_cli.py`

- [x] **Step 1: Write complete CLI implementation**

### src/big_ros2_core/big_ros2_core/site_cli.py
```python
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
```

- [x] **Step 2: Run CLI tests and verify GREEN**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
PYTHONPATH=src/big_ros2_core:src/big_ros2_core/test python3 -m pytest src/big_ros2_core/test/test_site_cli.py -q -p no:cacheprovider
```

Expected: all CLI tests pass; no traceback in the missing-YAML subprocess.

### Task 3: M1 final verification

- [x] **Step 1: Run all core tests**

Run source pytest over the full core test directory with both source and test paths on `PYTHONPATH`, then rebuild and run `colcon test --packages-select big_ros2_core` after sourcing install. Expected: zero errors/failures/skips.

- [x] **Step 2: Verify file and dependency contracts**

Check all core production modules are below 500 lines, contain no concrete adapter/site ids, and do not import ROS runtime/messages. Check `site_cli.py` has no top-level `yaml` import.

- [x] **Step 3: Record observed M1 results**

Append exact passing test totals and the CLI behaviors to `docs/migration.md`. Leave changes uncommitted unless explicitly requested.
