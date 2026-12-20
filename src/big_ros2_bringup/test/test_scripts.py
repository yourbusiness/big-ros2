"""Fast contract tests for the installed shell entry points."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

import yaml

PKG = Path(__file__).resolve().parents[1]
MAPPING = PKG / 'scripts' / 'mapping'
PATROL = PKG / 'scripts' / 'patrol'
COMMON = PKG / 'scripts' / '_common.sh'
WORKSPACE = Path(__file__).resolve().parents[3]


def clean_env(**extra):
    env = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'),
           'HOME': os.environ.get('HOME', '/tmp')}
    env.update(extra)
    return env


def run_bash(command, env=None, cwd=None):
    return subprocess.run(
        ['bash', '-c', command], env=env or clean_env(), cwd=cwd,
        capture_output=True, text=True, timeout=30)


def make_source_ws(base):
    scripts = base / 'src' / 'big_ros2_bringup' / 'scripts'
    scripts.mkdir(parents=True)
    (scripts.parent / 'package.xml').write_text('<package/>\n', encoding='utf-8')
    shutil.copy(COMMON, scripts / '_common.sh')
    return scripts / '_common.sh'


def make_install_ws(base):
    scripts = (base / 'install' / 'big_ros2_bringup' / 'share'
               / 'big_ros2_bringup' / 'scripts')
    scripts.mkdir(parents=True)
    shutil.copy(COMMON, scripts / '_common.sh')
    return scripts / '_common.sh'


def test_entry_scripts_are_executable_and_common_is_not():
    common = PKG / 'scripts' / '_common.sh'
    assert common.is_file() and not os.access(common, os.X_OK)
    for directory, names in (
            (MAPPING, ['00_selftest.sh', '01_start.sh', '02_pre_drive_check.sh',
                       '03_record_bag.sh', '04_drive.sh', '05_save_map.sh',
                       '06_monitor.sh', '07_cleanup.sh']),
            (PATROL, ['00_selftest.sh', '01_start.sh', '02_run_patrol.sh',
                      '03_monitor.sh', '04_record_bag.sh', '05_cleanup.sh'])):
        for name in names:
            path = directory / name
            assert path.is_file(), path
            assert os.access(path, os.X_OK), path


def test_help_works_without_ros_or_site_for_all_entry_scripts():
    scripts = [MAPPING / name for name in (
        '00_selftest.sh', '01_start.sh', '02_pre_drive_check.sh',
        '03_record_bag.sh', '04_drive.sh', '05_save_map.sh',
        '06_monitor.sh', '07_cleanup.sh')]
    scripts += [PATROL / name for name in (
        '00_selftest.sh', '01_start.sh', '02_run_patrol.sh',
        '03_monitor.sh', '04_record_bag.sh', '05_cleanup.sh')]
    for script in scripts:
        proc = subprocess.run(
            ['bash', str(script), '--help'], env=clean_env(),
            capture_output=True, text=True, timeout=15)
        assert proc.returncode == 0, (script, proc.stderr)
        assert '用法' in proc.stdout, script


def test_common_direct_execution_is_silent_and_cleanup_needs_no_site(tmp_path):
    proc = subprocess.run(
        ['bash', str(COMMON)], env=clean_env(),
        capture_output=True, text=True, timeout=15)
    assert proc.returncode == 0 and proc.stdout == '' and proc.stderr == ''
    copied = tmp_path / 'random' / 'scripts' / '_common.sh'
    copied.parent.mkdir(parents=True)
    shutil.copy(COMMON, copied)
    proc = subprocess.run(
        ['bash', str(copied)], env=clean_env(),
        capture_output=True, text=True, timeout=15)
    assert proc.returncode == 0 and proc.stdout == '' and proc.stderr == ''
    proc = subprocess.run(
        ['bash', str(PATROL / '05_cleanup.sh'), '--force'], env=clean_env(),
        capture_output=True, text=True, timeout=15)
    assert proc.returncode == 2
    assert '--kill' in proc.stderr


def test_clean_shell_bootstrap_resolves_site_and_runtime_without_ros(tmp_path):
    site_dir = tmp_path / 'site'
    site_dir.mkdir()
    ext = tmp_path / 'big-ros2-extensions'
    runtime = (ext / 'install' / 'demo_pkg' / 'share' / 'demo_pkg'
               / 'config' / 'runtime.env')
    runtime.parent.mkdir(parents=True)
    runtime.write_text('# generic runtime\n', encoding='utf-8')
    site_path = site_dir / 'site.yaml'
    site_path.write_text(yaml.safe_dump({
        'name': 'generic_site', 'mode': 'sim',
        'robot_profile': 'profile.yaml', 'map_yaml': 'map/map.yaml',
        'dock_yaml': 'dock.yaml', 'slam_params': 'slam_params.yaml',
        'runtime_env': 'pkg://demo_pkg/config/runtime.env',
    }), encoding='utf-8')
    env = clean_env(
        BIG_ROS2_EXT_WS=str(ext), BIG_ROS2_PYTHON=sys.executable)
    command = (
        'big_common_need=none; '
        f'source {shlex.quote(str(COMMON))}; '
        '_big_ros2_site_cli bootstrap --site '
        f'{shlex.quote(str(site_path))} --workspace-root '
        f'{shlex.quote(str(WORKSPACE))} --format shell')
    proc = run_bash(command, env=env)
    assert proc.returncode == 0, proc.stderr
    values = dict(
        line.split('=', 1) for line in shlex.split(proc.stdout))
    assert values['BIG_ROS2_SITE'] == str(site_path)
    assert values['BIG_ROS2_RUNTIME_ENV'] == str(runtime)


def test_common_derives_workspace_root_for_source_and_install_layouts(tmp_path):
    source_ws = tmp_path / 'source_ws'
    common = make_source_ws(source_ws)
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'printf "%s\\n" "$BIG_ROS2_WS_ROOT"')
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == str(source_ws)

    install_ws = tmp_path / 'install_ws'
    common = make_install_ws(install_ws)
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'printf "%s\\n" "$BIG_ROS2_WS_ROOT"')
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == str(install_ws)


def test_common_rejects_unknown_install_layout(tmp_path):
    common = tmp_path / 'random' / 'scripts' / '_common.sh'
    common.parent.mkdir(parents=True)
    shutil.copy(COMMON, common)
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}')
    assert proc.returncode != 0
    assert 'isolated install' in proc.stderr


def test_common_warns_and_overrides_mismatched_workspace_root(tmp_path):
    install_ws = tmp_path / 'install_ws'
    common = make_install_ws(install_ws)
    env = clean_env(BIG_ROS2_WS_ROOT='/tmp/other_workspace')
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'printf "%s\\n" "$BIG_ROS2_WS_ROOT"', env=env)
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == str(install_ws)
    assert '警告' in proc.stderr and '不一致' in proc.stderr


def test_common_exports_default_extension_workspace(tmp_path):
    root = tmp_path / 'plain'
    install_ws = root / 'big-ros2'
    common = make_install_ws(install_ws)
    ext = root / 'big-ros2-extensions'
    (ext / 'install').mkdir(parents=True)
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'printf "%s\\n" "$BIG_ROS2_EXT_WS"')
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == str(ext)


def test_cli_pythonpath_only_adds_build_and_src_packages_with_initializer(tmp_path):
    base = tmp_path / 'ws'
    (base / 'build' / 'big_ros2_core').mkdir(parents=True)
    (base / 'src' / 'big_ros2_core').mkdir(parents=True)
    common = make_install_ws(tmp_path / 'layout')
    command = (
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        f'_big_ros2_cli_pythonpath {shlex.quote(str(base))}')
    proc = run_bash(command)
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout == ''

    for root in ('build', 'src'):
        package = base / root / 'big_ros2_core' / 'big_ros2_core'
        package.mkdir(parents=True)
        (package / '__init__.py').write_text('', encoding='utf-8')
    site_packages = (base / 'install' / 'big_ros2_core' / 'lib'
                     / 'python3.11' / 'site-packages')
    site_packages.mkdir(parents=True)
    proc = run_bash(command)
    assert proc.returncode == 0, proc.stderr
    parts = proc.stdout.split(':')
    assert parts == [
        str(site_packages),
        str(base / 'build' / 'big_ros2_core'),
        str(base / 'src' / 'big_ros2_core'),
    ]


def test_common_uses_big_ros2_python_override(tmp_path):
    common = make_install_ws(tmp_path / 'ws')
    fake = tmp_path / 'fake_python.sh'
    log = tmp_path / 'invocations.log'
    fake.write_text(
        '#!/usr/bin/env bash\n'
        'printf "%s\\n" "$*" >> "$FAKE_LOG"\n'
        "printf \"BIG_ROS2_SITE='/tmp/site.yaml'\\n"
        "BIG_ROS2_SITE_DIR='/tmp'\\n"
        "BIG_ROS2_RUNTIME_ENV=''\\n"
        "BIG_ROS2_RUNTIME_PATTERN=''\\n\"\n",
        encoding='utf-8')
    fake.chmod(0o755)
    env = clean_env(BIG_ROS2_PYTHON=str(fake), FAKE_LOG=str(log))
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        '_big_ros2_site_cli bootstrap --site /tmp/site.yaml '
        '--workspace-root /tmp --format shell', env=env)
    assert proc.returncode == 0, proc.stderr
    assert "BIG_ROS2_SITE='/tmp/site.yaml'" in proc.stdout
    assert 'bootstrap' in log.read_text(encoding='utf-8')


def test_record_bag_scripts_use_profile_cmd_vel_topic():
    for relative in ('mapping/03_record_bag.sh', 'patrol/04_record_bag.sh'):
        text = (PKG / 'scripts' / relative).read_text(encoding='utf-8')
        assert 'profile.topics.cmd_vel' in text
        assert ' /cmd_vel ' not in text


def test_mapping_monitor_snapshot_uses_installed_health_snapshot():
    text = (MAPPING / '06_monitor.sh').read_text(encoding='utf-8')
    assert 'big_common_tools_script health_snapshot.sh' in text
    for key in ('profile.topics.scan', 'profile.topics.joints',
                'profile.topics.cmd_vel', 'profile.sensors.require_clock'):
        assert key in text


def test_cleanup_hint_rejects_force_without_kill():
    proc = subprocess.run(
        ['bash', str(MAPPING / '07_cleanup.sh'), '--force'], env=clean_env(),
        capture_output=True, text=True, timeout=15)
    assert proc.returncode == 2 and '--kill' in proc.stderr


def test_common_init_reports_build_hint_when_core_is_missing(tmp_path):
    common = make_install_ws(tmp_path / 'ws')
    env = clean_env(BIG_ROS2_SITE='/tmp/site.yaml')
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'big_common_init', env=env)
    assert proc.returncode != 0
    assert 'colcon build --symlink-install' in proc.stderr


def test_common_tools_script_resolves_installed_script(tmp_path):
    ws = tmp_path / 'ws'
    common = make_install_ws(ws)
    script = (ws / 'install/big_ros2_tools/share/big_ros2_tools/scripts'
              / 'health_snapshot.sh')
    script.parent.mkdir(parents=True)
    script.write_text('#!/usr/bin/env bash\n', encoding='utf-8')
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'big_common_tools_script health_snapshot.sh')
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout == str(script)
    missing = run_bash(
        f'big_common_need=none; source {shlex.quote(str(common))}; '
        'big_common_tools_script missing.sh')
    assert missing.returncode != 0
    assert '找不到工具脚本' in missing.stderr


def test_pre_drive_verbose_runs_health_snapshot_with_profile_topics(tmp_path):
    ws = tmp_path / 'ws'
    scripts = (ws / 'install/big_ros2_bringup/share/big_ros2_bringup'
               / 'scripts')
    (scripts / 'mapping').mkdir(parents=True)
    shutil.copy(COMMON, scripts / '_common.sh')
    entry = scripts / 'mapping' / '02_pre_drive_check.sh'
    shutil.copy(MAPPING / '02_pre_drive_check.sh', entry)
    entry.chmod(0o755)
    (ws / 'install/big_ros2_core/lib/python3.11/site-packages').mkdir(
        parents=True)
    tools = ws / 'install/big_ros2_tools/share/big_ros2_tools/scripts'
    tools.mkdir(parents=True)
    snapshot = tools / 'health_snapshot.sh'
    snapshot.write_text(
        '#!/usr/bin/env bash\nprintf "%s\\n" "$*" > "$SNAPSHOT_LOG"\n',
        encoding='utf-8')
    snapshot.chmod(0o755)
    fake_python = tmp_path / 'fake_python.sh'
    fake_python.write_text(
        '#!/usr/bin/env bash\n'
        'case " $* " in\n'
        '  *" bootstrap "*) printf '
        '"BIG_ROS2_SITE=\'/tmp/site.yaml\'\\n'
        'BIG_ROS2_SITE_DIR=\'/tmp\'\\n'
        'BIG_ROS2_RUNTIME_ENV=\'\'\\n'
        'BIG_ROS2_RUNTIME_PATTERN=\'\'\\n" ;;\n'
        '  *" validate "*) ;;\n'
        '  *" profile.sensors.require_clock "*) '
        'printf "%s\\n" "${FAKE_REQUIRE_CLOCK:-true}" ;;\n'
        '  *" profile.topics.scan "*) printf "/scan\\n" ;;\n'
        '  *" profile.topics.odom "*) printf "/odom\\n" ;;\n'
        '  *" profile.topics.joints "*) printf "/joint_states\\n" ;;\n'
        '  *" profile.topics.clock "*) printf "/clock\\n" ;;\n'
        'esac\n',
        encoding='utf-8')
    fake_python.chmod(0o755)
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    fake_ros2 = bin_dir / 'ros2'
    fake_ros2.write_text(
        '#!/usr/bin/env bash\nprintf "%s\\n" "$*" > "$ROS_LOG"\n',
        encoding='utf-8')
    fake_ros2.chmod(0o755)
    base_env = clean_env(
        PATH=f'{bin_dir}:{os.environ.get("PATH", "/usr/bin:/bin")}',
        BIG_ROS2_PYTHON=str(fake_python), SNAPSHOT_LOG=str(tmp_path / 'snap'),
        ROS_LOG=str(tmp_path / 'ros'))
    for require_clock, expected in (
            ('true', '/scan /odom /tf /clock /map /joint_states'),
            ('false', '/scan /odom /tf /map /joint_states')):
        env = dict(base_env, FAKE_REQUIRE_CLOCK=require_clock)
        proc = subprocess.run(
            ['bash', str(entry), '--verbose', '--timeout', '1'],
            env=env, capture_output=True, text=True, timeout=15)
        assert proc.returncode == 0, proc.stderr
        assert (tmp_path / 'snap').read_text(encoding='utf-8').strip() == expected
        assert 'preflight' in (tmp_path / 'ros').read_text(encoding='utf-8')

