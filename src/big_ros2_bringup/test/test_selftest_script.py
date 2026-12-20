"""00_selftest.sh 的流程级测试：在假的安装布局与假的源码树布局里各跑一遍。"""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import script_fixture  # noqa: E402
from script_fixture import SITE, lines  # noqa: E402


def site_packages(ws):
    """让 _common.sh 能找到 big_ros2_core 的位置（只要求目录存在，site_cli 由替身顶替）。"""
    (ws / 'install/big_ros2_core/lib/python3.11/site-packages').mkdir(parents=True)


@pytest.mark.parametrize('folder', ('mapping', 'patrol'))
def test_selftest_skips_build_when_only_the_install_tree_exists(tmp_path, folder):
    ws = tmp_path / 'ws'
    scripts = script_fixture.install_scripts(
        ws / 'install/big_ros2_bringup/share/big_ros2_bringup/scripts')
    site_packages(ws)
    sandbox = script_fixture.Sandbox(tmp_path)

    proc = sandbox.run(scripts / folder / '00_selftest.sh')

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert 'install-only：未找到源码树，跳过构建与测试' in proc.stdout
    assert '该 site 没有自带测试' in proc.stdout and '自测通过' in proc.stdout
    assert not sandbox.colcon_log.exists()
    assert (f'launch big_ros2_bringup {folder}.launch.py --show-args'
            in lines(sandbox.ros_log))
    assert 'launch demo_adapter adapter.launch.py --show-args' in lines(sandbox.ros_log)
    # site_cli 的日志行以 “-m big_ros2_core.site_cli ” 开头，所以按结尾比对
    assert any(line.endswith(
        f'validate --site {SITE} --workspace-root {ws} --need {folder}')
        for line in lines(sandbox.cli_log))


@pytest.mark.parametrize('folder', ('mapping', 'patrol'))
def test_selftest_builds_and_tests_in_a_source_tree_under_nounset(tmp_path, folder):
    ws = tmp_path / 'ws'
    scripts = script_fixture.install_scripts(ws / 'src/big_ros2_bringup/scripts')
    (ws / 'src/big_ros2_bringup/package.xml').write_text('<package/>\n', encoding='utf-8')
    site_packages(ws)
    # selftest 第 3 步核对的是安装目录里的入口脚本：源码树布局下也要有一份构建产物
    script_fixture.install_scripts(
        ws / 'install/big_ros2_bringup/share/big_ros2_bringup/scripts')
    # 模拟 ROS 的 setup 文件：引用一个没有定义的变量。set -u 开着时直接 source 会让脚本当场退出。
    (ws / 'install/setup.bash').write_text(
        'printf "%s\\n" "$BIG_ROS2_SELFTEST_UNSET_VARIABLE"\n', encoding='utf-8')
    sandbox = script_fixture.Sandbox(tmp_path)

    proc = sandbox.run(scripts / folder / '00_selftest.sh')

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert '自测通过' in proc.stdout and 'install-only' not in proc.stdout
    assert lines(sandbox.colcon_log) == [
        f'{ws} | build --symlink-install', f'{ws} | test', f'{ws} | test-result --verbose']
