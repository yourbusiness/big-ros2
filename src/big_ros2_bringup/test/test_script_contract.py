"""脚本的静态契约：bash 3.2 兼容、语法、exec、参数接线、残留进程模式。

不启动 ROS 节点，不读真实 site。
"""
import os
from pathlib import Path
import re
import shlex
import subprocess

PKG = Path(__file__).resolve().parents[1]
SCRIPTS = PKG / 'scripts'
COMMON = SCRIPTS / '_common.sh'
MAPPING = SCRIPTS / 'mapping'
PATROL = SCRIPTS / 'patrol'
TOOLS_SCRIPTS = PKG.parent / 'big_ros2_tools' / 'scripts'
ALL_SCRIPTS = sorted(SCRIPTS.rglob('*.sh')) + sorted(TOOLS_SCRIPTS.glob('*.sh'))


def read(path):
    return path.read_text(encoding='utf-8')


def clean_env(**extra):
    env = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'),
           'HOME': os.environ.get('HOME', '/tmp')}
    env.update(extra)
    return env


def run_bash(command, env=None):
    # errors='replace'：脚本的输出不保证是合法 UTF-8（例如 bash 把被截断的多字节字符打进变量名）
    return subprocess.run(['bash', '-c', command], env=env or clean_env(),
                          capture_output=True, encoding='utf-8', errors='replace',
                          timeout=60)


def test_scripts_brace_variables_that_touch_non_ascii_text():
    """macOS 自带的 bash 3.2 在 UTF-8 区域下，会把紧跟在变量名后面的多字节字符的首字节算进
    变量名："$var）" 会去找一个不存在的变量，在 set -u 下直接以 unbound variable 退出。"""
    unbraced = re.compile(r'\$[A-Za-z_][A-Za-z0-9_]*(?=[^\x00-\x7F])')
    offenders = []
    for path in ALL_SCRIPTS:
        for number, line in enumerate(read(path).split('\n'), start=1):
            if not line.lstrip().startswith('#') and unbraced.search(line):
                offenders.append(f'{path.name}:{number}: {line.strip()}')
    assert not offenders, '这些变量后面紧跟中文，要改成 ${var}：\n' + '\n'.join(offenders)


def test_error_messages_survive_utf8_locale_under_nounset():
    """报错路径在用户的 UTF-8 终端里也要给出原本的提示，而不是 unbound variable。"""
    env = clean_env(LANG='en_US.UTF-8', LC_ALL='en_US.UTF-8')
    cases = (
        ('big_common_tools_script missing.sh', '找不到工具脚本'),
        ('BIG_ROS2_RUNTIME_PATTERN=zz_no_such_process_zz big_common_require_sim',
         '仿真/运行环境没在跑'),
    )
    for call, expected in cases:
        proc = run_bash(
            'set -euo pipefail; big_common_need=none; '
            f'source {shlex.quote(str(COMMON))}; {call}; echo "不应到达这里"', env=env)
        output = proc.stdout + proc.stderr
        assert proc.returncode == 1, (call, output)
        assert expected in output, (call, output)
        assert 'unbound variable' not in output, (call, output)
        assert '不应到达这里' not in proc.stdout, call


BAG_SCRIPTS = (MAPPING / '03_record_bag.sh', PATROL / '04_record_bag.sh')


def test_record_bag_scripts_use_the_topics_option():
    for script in BAG_SCRIPTS:
        source = read(script)
        record_lines = [line for line in source.splitlines()
                        if line.startswith('ros2 bag record')]
        assert len(record_lines) == 1, script
        assert '--topics' in record_lines[0], record_lines[0]
        assert 'ros2 bag info' in source and 'trap on_exit EXIT' in source


def shell_variable(name):
    """取出 _common.sh 里的一个变量（不解析 site；变量没定义时直接报错）。"""
    proc = run_bash(
        'set -euo pipefail; big_common_need=none; '
        f'source {shlex.quote(str(COMMON))}; printf "%s" "${{{name}}}"')
    assert proc.returncode == 0, (name, proc.stderr)
    return proc.stdout


WS = '<ws>'


def test_leftover_pattern_matches_every_process_the_stack_starts():
    """命令行取自运行中的真实巡检栈（launch、preflight、Nav2 各节点、桥接、仿真）。"""
    pattern = shell_variable('BIG_LEFTOVER_PATTERN')
    leftovers = (
        '<py> <ros>/bin/ros2 launch big_ros2_bringup patrol.launch.py headless:=true',
        f'<py> {WS}/install/big_ros2_ros/lib/big_ros2_ros/preflight --site /s/site.yaml',
        f'<py> {WS}/install/big_ros2_patrol/lib/big_ros2_patrol/big_patrol_client --site /s',
        f'<py> {WS}/install/big_ros2_patrol/lib/big_ros2_patrol/big_patrol_monitor --site /s',
        f'{WS}/install/big_ros2_patrol/lib/big_ros2_patrol/big_patrol_config_summary --site /s',
        f'{WS}/install/big_ros2_tools/lib/big_ros2_tools/teleop_arrow --site /s/site.yaml',
        'python3 -m big_ros2_mapping.route_driver --site /s/site.yaml --route /r.yaml',
        'python3 -m big_ros2_mapping.map_check /m.yaml --site /s/site.yaml',
        'python3 -m big_ros2_mapping.map_promote list --maps-dir /m --name map',
        '<ros>/lib/nav2_map_server/map_server --ros-args -r __node:=map_server',
        '<ros>/lib/nav2_map_server/map_saver_cli -f /s/map/candidates/t/map',
        '<ros>/lib/nav2_amcl/amcl --ros-args',
        '<ros>/lib/nav2_controller/controller_server --ros-args',
        '<ros>/lib/nav2_smoother/smoother_server --ros-args',
        '<ros>/lib/nav2_planner/planner_server --ros-args',
        '<ros>/lib/nav2_route/route_server --ros-args',
        '<ros>/lib/nav2_behaviors/behavior_server --ros-args',
        '<ros>/lib/nav2_bt_navigator/bt_navigator --ros-args',
        '<ros>/lib/nav2_waypoint_follower/waypoint_follower --ros-args',
        '<ros>/lib/nav2_velocity_smoother/velocity_smoother --ros-args',
        '<ros>/lib/nav2_collision_monitor/collision_monitor --ros-args',
        '<ros>/lib/opennav_docking/opennav_docking --ros-args',
        '<ros>/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args',
        '<ros>/lib/slam_toolbox/async_slam_toolbox_node --ros-args',
        '<ros>/lib/robot_state_publisher/robot_state_publisher --ros-args',
        '<ros>/lib/ros_gz_bridge/parameter_bridge --ros-args',
        '<ros>/lib/ros_gz_sim/create -topic robot_description -name robot',
        '<ros>/lib/rviz2/rviz2 -d /s/rviz/patrol.rviz',
        'ruby /opt/homebrew/bin/gz sim -r -s -v 3 /tmp/world.sdf',
        '<py> <ros>/bin/ros2 bag record -o /bags/x --topics /scan',
    )
    for command in leftovers:
        assert re.search(pattern, command), f'规则没有匹配到应该算作残留的进程：{command}'


def test_process_patterns_do_not_match_unrelated_commands():
    """规则不能宽到把脚本自己、跑测试的命令、翻代码的工具都当成残留进程。"""
    unrelated = (
        'bash <ws>/install/big_ros2_bringup/share/big_ros2_bringup/scripts/patrol/05_cleanup.sh --kill',
        'bash <ws>/src/big_ros2_bringup/scripts/mapping/00_selftest.sh --no-build',
        'python3 -m pytest <ws>/src/big_ros2_bringup/test -q',
        'python3 -m pytest <ws>/src/big_ros2_mapping/test/test_route_driver.py -q',
        'vim <ws>/src/big_ros2_tools/big_ros2_tools/teleop_arrow.py',
        'vim <ws>/src/big_ros2_mapping/big_ros2_mapping/map_check.py',
        'git diff -- <ws>/src/big_ros2_ros/big_ros2_ros/preflight.py',
        'rg -n big_patrol_client <ws>/docs',
        'git log --oneline -- <ws>/src/big_ros2_patrol/big_ros2_patrol/node.py',
        'python3 -m big_ros2_core.site_cli validate --site /s/site.yaml',
        'python3 -m big_ros2_ros.odom_snapshot /odom',
    )
    for name in ('BIG_LEFTOVER_PATTERN', 'BIG_DRIVER_PATTERN', 'BIG_PATROL_CLIENT_PATTERN'):
        pattern = shell_variable(name)
        for command in unrelated:
            assert not re.search(pattern, command), f'{name} 误伤了：{command}'


def test_driver_and_client_patterns_match_their_own_processes():
    driver = shell_variable('BIG_DRIVER_PATTERN')
    assert re.search(driver, 'python3 -m big_ros2_mapping.route_driver --site /s')
    assert re.search(
        driver, f'{WS}/install/big_ros2_tools/lib/big_ros2_tools/teleop_arrow --site /s')
    client = shell_variable('BIG_PATROL_CLIENT_PATTERN')
    assert re.search(
        client, f'{WS}/install/big_ros2_patrol/lib/big_ros2_patrol/big_patrol_client --site /s')
