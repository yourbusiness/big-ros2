"""入口脚本的流程级测试：用替身驱动真实脚本，断言它们实际交给了下游什么。"""
import os
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import script_fixture  # noqa: E402
from script_fixture import MAPPING, PATROL, SITE, lines  # noqa: E402


@pytest.fixture
def sandbox(tmp_path):
    return script_fixture.Sandbox(tmp_path)


@pytest.mark.parametrize('directory, launch', ((MAPPING, 'mapping'), (PATROL, 'patrol')))
def test_start_script_passes_explicit_switches_to_the_launch(sandbox, directory, launch):
    script = directory / '01_start.sh'
    proc = sandbox.run(script)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert lines(sandbox.ros_log) == [
        f'launch big_ros2_bringup {launch}.launch.py headless:=false use_rviz:=true']
    sandbox.ros_log.unlink()
    proc = sandbox.run(script, '--headless', '--no-rviz', '--', 'check_timeout:=5')
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert lines(sandbox.ros_log) == [
        f'launch big_ros2_bringup {launch}.launch.py headless:=true use_rviz:=false '
        'check_timeout:=5']


def test_start_script_refuses_to_launch_while_a_leftover_process_is_running(sandbox):
    leftover = script_fixture.leftover_process('gz sim -r -s /tmp/world.sdf')
    try:
        proc = sandbox.run(PATROL / '01_start.sh', env=sandbox.with_real_pgrep())
    finally:
        script_fixture.stop(leftover)
    assert proc.returncode == 1
    assert '上一轮的进程还在' in proc.stderr
    assert not sandbox.ros_log.exists()


def test_site_argument_reaches_bootstrap_and_wins_over_the_environment(sandbox):
    env = dict(sandbox.env, BIG_ROS2_SITE='/from/environment/site.yaml')
    proc = sandbox.run(MAPPING / '02_pre_drive_check.sh', '--site=demo', env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    bootstrap = [line for line in lines(sandbox.cli_log) if ' bootstrap ' in line]
    assert len(bootstrap) == 1 and ' --site demo ' in bootstrap[0]
    assert lines(sandbox.ros_log) == [
        f'run big_ros2_ros preflight --site {SITE} --check-set mapping --timeout 90']


def test_run_patrol_checks_health_first_then_starts_the_client(sandbox):
    proc = sandbox.run(PATROL / '02_run_patrol.sh')
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert lines(sandbox.ros_log) == [
        f'run big_ros2_ros preflight --site {SITE} --check-set patrol --timeout 30',
        f'run big_ros2_patrol big_patrol_client --site {SITE}']
    sandbox.ros_log.unlink()
    proc = sandbox.run(PATROL / '02_run_patrol.sh', '--skip-precheck', '--output-dir=out')
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert lines(sandbox.ros_log) == [
        f'run big_ros2_patrol big_patrol_client --site {SITE} --ros-args -p output_dir:=out']
    assert '跳过巡检前体检' in proc.stdout


def test_run_patrol_refuses_a_second_client(sandbox):
    other = script_fixture.leftover_process(
        '/ws/install/big_ros2_patrol/lib/big_ros2_patrol/big_patrol_client '
        '--site /sites/other/site.yaml')
    try:
        proc = sandbox.run(PATROL / '02_run_patrol.sh', env=sandbox.with_real_pgrep())
    finally:
        script_fixture.stop(other)
    assert proc.returncode == 1
    assert '已经有一个巡检客户端在运行' in proc.stderr
    assert not sandbox.ros_log.exists()


def test_runtime_check_blocks_when_the_site_declares_a_pattern(sandbox):
    env = dict(sandbox.env, FAKE_RUNTIME_PATTERN='zz_no_such_process_zz')
    for script, args in ((PATROL / '02_run_patrol.sh', ()),
                         (MAPPING / '03_record_bag.sh', ()),
                         (MAPPING / '04_drive.sh', ('auto',))):
        proc = sandbox.run(script, *args, env=env)
        assert proc.returncode == 1, script
        assert '仿真/运行环境没在跑' in proc.stderr, script
    assert not sandbox.ros_log.exists()


def bag_info(counts):
    return ''.join(
        f'Topic information: Topic: {topic} | Type: demo_msgs/msg/Demo | Count: {count} | '
        'Serialization Format: cdr\n' for topic, count in counts.items())


def test_mapping_record_bag_uses_topics_and_verifies_required_topics(sandbox, tmp_path):
    info = tmp_path / 'bag_info.txt'
    info.write_text(bag_info({'/scan': 120, '/odom': 300, '/tf': 400}), encoding='utf-8')
    env = dict(sandbox.env, FAKE_BAG_INFO=str(info))
    proc = sandbox.run(MAPPING / '03_record_bag.sh', env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    record, report = lines(sandbox.ros_log)
    assert record.startswith(f'bag record -o {sandbox.out}/bags/demo_mapping_')
    assert record.endswith(' --topics /scan /odom /tf /clock /tf_static /map /cmd_vel /joint_states')
    bag = record[len('bag record -o '):].split(' --topics')[0]
    assert report == f'bag info {bag}'
    assert 'bag 可用' in proc.stdout

    sandbox.ros_log.unlink()
    info.write_text(bag_info({'/scan': 120, '/tf': 400}), encoding='utf-8')
    proc = sandbox.run(MAPPING / '03_record_bag.sh', env=env)
    assert proc.returncode == 1
    assert '/odom 一条都没录到' in proc.stderr and 'bag 不完整' in proc.stderr


def test_patrol_record_bag_makes_the_camera_opt_in(sandbox, tmp_path):
    info = tmp_path / 'bag_info.txt'
    info.write_text(bag_info({
        '/scan': 1, '/odom': 1, '/tf': 1, '/amcl_pose': 1, '/patrol/event': 1,
        '/camera/image_raw': 1}), encoding='utf-8')
    env = dict(sandbox.env, FAKE_BAG_INFO=str(info))
    optional = ' /clock /tf_static /map /cmd_vel /joint_states /plan'
    proc = sandbox.run(PATROL / '04_record_bag.sh', env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert lines(sandbox.ros_log)[0].endswith(
        ' --topics /scan /odom /tf /amcl_pose /patrol/event' + optional)
    sandbox.ros_log.unlink()
    proc = sandbox.run(PATROL / '04_record_bag.sh', '--with-camera', env=env)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    record = lines(sandbox.ros_log)[0]
    assert record.startswith(f'bag record -o {sandbox.out}/bags/demo_patrol_')
    assert record.endswith(
        ' --topics /scan /odom /tf /amcl_pose /patrol/event /camera/image_raw' + optional)


def write_map(directory, tag):
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'map.yaml').write_text(
        'image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0]\n', encoding='utf-8')
    (directory / 'map.pgm').write_text(tag, encoding='utf-8')


def with_real_map_promote(sandbox):
    """让替身 python3 把 `python3 -m big_ros2_mapping.map_promote` 转给真解释器（源码树里的模块）。"""
    source = script_fixture.PKG.parent
    env = dict(sandbox.env)
    env['PYTHONPATH'] = os.pathsep.join(
        str(source / name) for name in ('big_ros2_mapping', 'big_ros2_core'))
    return env


def test_save_map_script_lists_promotes_and_rolls_back_without_a_running_sim(
        sandbox, tmp_path):
    site_map = tmp_path / 'site/map'
    write_map(site_map, 'old')
    write_map(site_map / 'candidates/20261220_100000', 'new')
    env = with_real_map_promote(sandbox)
    script = MAPPING / '05_save_map.sh'

    listed = sandbox.run(script, '--list', env=env)
    assert listed.returncode == 0, listed.stdout + listed.stderr
    assert '20261220_100000' in listed.stdout

    promoted = sandbox.run(script, '--promote', '20261220_100000', env=env)
    assert promoted.returncode == 0, promoted.stdout + promoted.stderr
    assert (site_map / 'map.pgm').read_text(encoding='utf-8') == 'new'
    backup = site_map / 'backup/20261220_100000/map.pgm'
    assert backup.read_text(encoding='utf-8') == 'old'

    rolled_back = sandbox.run(script, '--rollback', '20261220_100000', env=env)
    assert rolled_back.returncode == 0, rolled_back.stdout + rolled_back.stderr
    assert (site_map / 'map.pgm').read_text(encoding='utf-8') == 'old'
    calls = [line.split('.map_promote ')[1]
             for line in lines(sandbox.cli_log)
             if line.startswith('-m big_ros2_mapping.map_promote ')]
    assert calls == [
        f'list --maps-dir {site_map} --name map',
        f'promote --maps-dir {site_map} --name map --candidate 20261220_100000',
        f'rollback --maps-dir {site_map} --name map --to 20261220_100000']


def test_save_map_script_refuses_to_promote_without_a_candidate(sandbox, tmp_path):
    proc = sandbox.run(
        MAPPING / '05_save_map.sh', '--promote', env=with_real_map_promote(sandbox))
    assert proc.returncode == 1
    assert '找不到候选地图' in proc.stdout
    assert not (tmp_path / 'site/map/map.pgm').exists()


def test_mapping_monitor_pose_delegates_to_the_odom_snapshot_module(sandbox):
    proc = sandbox.run(MAPPING / '06_monitor.sh', 'pose')
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert proc.stdout.strip() == script_fixture.Sandbox.ODOM_LINE.strip()
    assert '-m big_ros2_ros.odom_snapshot /odom' in lines(sandbox.cli_log)


def test_patrol_monitor_passes_the_interval_through_to_the_node(sandbox):
    proc = sandbox.run(PATROL / '03_monitor.sh', '--interval=2')
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert lines(sandbox.ros_log) == [
        f'run big_ros2_patrol big_patrol_monitor --site {SITE} --interval=2']


def test_drive_script_runs_site_routes_then_teleop(sandbox):
    proc = sandbox.run(MAPPING / '04_drive.sh', 'all')
    assert proc.returncode == 0, proc.stdout + proc.stderr
    routes = [line.split('.route_driver ')[1] for line in lines(sandbox.cli_log)
              if line.startswith('-m big_ros2_mapping.route_driver ')]
    assert routes == [
        f'--site {SITE} --route {sandbox.values["auto_route"]}',
        f'--site {SITE} --route {sandbox.values["inner_route"]}']
    assert lines(sandbox.ros_log) == [f'run big_ros2_tools teleop_arrow --site {SITE}']


def test_drive_script_rejects_unknown_modes_and_missing_routes(sandbox, tmp_path):
    proc = sandbox.run(MAPPING / '04_drive.sh', 'sideways')
    assert proc.returncode == 2 and '不认识的参数' in proc.stderr
    bare = script_fixture.Sandbox(tmp_path / 'noroute', values={'inner_route': ''})
    proc = bare.run(MAPPING / '04_drive.sh', 'inner')
    assert proc.returncode == 1 and '没有配置这条路线' in proc.stderr


def test_unknown_site_is_rejected_before_any_ros_command(tmp_path):
    sandbox = script_fixture.Sandbox(tmp_path)
    env = dict(sandbox.env, BIG_ROS2_PYTHON=sys.executable,
               BIG_ROS2_SITE='no_such_site_zz')
    proc = sandbox.run(MAPPING / '02_pre_drive_check.sh', env=env)
    assert proc.returncode == 1
    assert '找不到 site' in proc.stderr
    assert not sandbox.ros_log.exists()
