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
