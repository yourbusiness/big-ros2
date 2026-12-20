import json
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


def test_bootstrap_accepts_json_debug_flag(tmp_path, capsys):
    site_path = make_site(tmp_path)
    assert main(['bootstrap', '--site', str(site_path),
                 '--workspace-root', str(tmp_path), '--json'], env={}) == 0
    values = json.loads(capsys.readouterr().out)
    assert values['BIG_ROS2_SITE'] == str(site_path)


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
