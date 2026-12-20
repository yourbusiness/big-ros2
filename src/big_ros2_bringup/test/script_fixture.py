"""脚本流程测试的替身与沙箱：假的 site_cli / ros2 / colcon / pgrep。不启动 ROS，不读真实 site。"""
import os
from pathlib import Path
import shlex
import shutil
import sys
import subprocess

PKG = Path(__file__).resolve().parents[1]
SCRIPTS = PKG / 'scripts'
MAPPING = SCRIPTS / 'mapping'
PATROL = SCRIPTS / 'patrol'
SITE = '/sites/demo/site.yaml'
ENTRY_SCRIPTS = (
    'mapping/00_selftest.sh', 'mapping/01_start.sh', 'mapping/02_pre_drive_check.sh',
    'mapping/03_record_bag.sh', 'mapping/04_drive.sh', 'mapping/05_save_map.sh',
    'mapping/06_monitor.sh', 'mapping/07_cleanup.sh',
    'patrol/00_selftest.sh', 'patrol/01_start.sh', 'patrol/02_run_patrol.sh',
    'patrol/03_monitor.sh', 'patrol/04_record_bag.sh', 'patrol/05_cleanup.sh',
)

FAKE_PYTHON = r'''#!/usr/bin/env bash
# 测试替身：顶替 python3。site_cli 的三个子命令直接给出预设结果；odom_snapshot、pytest、
# route_driver 打印一行可断言的文字；其余命令原样转给真解释器。
printf '%s\n' "$*" >> "$FAKE_CLI_LOG"
case " $* " in
  *" -m big_ros2_core.site_cli bootstrap "*)
    printf "BIG_ROS2_SITE='%s'\nBIG_ROS2_SITE_DIR='%s'\n" "$FAKE_SITE" "$FAKE_SITE_DIR"
    printf "BIG_ROS2_RUNTIME_ENV=''\nBIG_ROS2_RUNTIME_PATTERN='%s'\n" "$FAKE_RUNTIME_PATTERN" ;;
  *" -m big_ros2_core.site_cli validate "*) ;;
  *" -m big_ros2_core.site_cli get "*)
    for key; do :; done        # 循环结束后 key 就是最后一个参数（要取的字段名）
    case "$key" in
@@CASES@@
    esac ;;
  *" -m big_ros2_ros.odom_snapshot "*)
    printf '%s\n' "$FAKE_ODOM_LINE" ;;
  *" -m big_ros2_mapping.route_driver "*)
    printf 'fake route_driver: %s\n' "$*" ;;
  *" -m pytest "*)
    printf 'fake pytest: %s\n' "$*" ;;
  *) exec "$REAL_PYTHON" "$@" ;;
esac
'''

FAKE_ROS2 = '''#!/usr/bin/env bash
# 测试替身：顶替 ros2，只记录参数；bag info 吐出预设文本。
printf '%s\\n' "$*" >> "$FAKE_ROS_LOG"
case " $* " in
  *" bag info "*) cat "$FAKE_BAG_INFO" ;;
esac
'''

FAKE_COLCON = '''#!/usr/bin/env bash
# 测试替身：顶替 colcon，记录在哪个目录下收到什么参数。
printf '%s | %s\\n' "$(pwd)" "$*" >> "$FAKE_COLCON_LOG"
'''

FAKE_PGREP = '''#!/usr/bin/env bash
# 测试替身：顶替 pgrep，永远报告“没有这样的进程”。
exit 1
'''


def write_executable(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    path.chmod(0o755)
    return path


def fake_python(values):
    cases = [f"      '{key}') printf '%s\\n' {shlex.quote(str(value))} ;;"
             for key, value in sorted(values.items())]
    cases.append("      *) printf 'site_cli: 未知 key: %s\\n' \"$key\" >&2; exit 1 ;;")
    return FAKE_PYTHON.replace('@@CASES@@', '\n'.join(cases))


def lines(path):
    """日志文件的行；日志还没生成时是空列表。"""
    return Path(path).read_text(encoding='utf-8').splitlines() if Path(path).exists() else []


def install_scripts(scripts_dir):
    """把真实的 _common.sh 和全部入口脚本拷进一个假布局的 scripts/ 目录。"""
    scripts_dir = Path(scripts_dir)
    scripts_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy(SCRIPTS / '_common.sh', scripts_dir / '_common.sh')
    for relative in ENTRY_SCRIPTS:
        write_executable(scripts_dir / relative, (SCRIPTS / relative).read_text(encoding='utf-8'))
    return scripts_dir


def leftover_process(*command_line):
    """起一个只会睡觉的进程，它的命令行里有给定的文字，用来冒充“残留进程”。
    不用 sleep：macOS 的 sleep 不接受多余参数，bash -c 又会把单条命令直接 exec 掉。"""
    return subprocess.Popen(
        [sys.executable, '-c', 'import time; time.sleep(60)', ' '.join(command_line)])


def stop(process):
    process.kill()
    process.wait()


class Sandbox:
    """假的 site、假的工具和日志目录。用法：sandbox.run(脚本, *参数)。"""

    ODOM_LINE = ('  位姿 x=1.00 m  y=2.00 m  朝向 90°     '
                 '速度  前进 0.25 m/s  转向 0.00 rad/s')

    def __init__(self, root, runtime_pattern='', values=None, stub_pgrep=True):
        root = Path(root)
        self.out = root / 'out'
        self.bin = root / 'bin'
        self.cli_log = root / 'site_cli.log'
        self.ros_log = root / 'ros2.log'
        self.colcon_log = root / 'colcon.log'
        self.values = {
            'site_dir': str(root / 'site'), 'site_name': 'demo', 'mode': 'sim',
            'map_yaml': str(root / 'site/map/map.yaml'), 'map_name': 'map',
            'auto_route': str(root / 'site/routes/auto.yaml'),
            'inner_route': str(root / 'site/routes/inner.yaml'),
            'adapter_launch_package': 'demo_adapter',
            'adapter_launch_file': 'adapter.launch.py',
            'profile.sensors.require_clock': 'true',
            'profile.topics.scan': '/scan', 'profile.topics.odom': '/odom',
            'profile.topics.joints': '/joint_states',
            'profile.topics.camera': '/camera/image_raw',
            'profile.topics.clock': '/clock', 'profile.topics.cmd_vel': '/cmd_vel',
        }
        self.values.update(values or {})
        write_executable(self.bin / 'python3', fake_python(self.values))
        write_executable(self.bin / 'ros2', FAKE_ROS2)
        write_executable(self.bin / 'colcon', FAKE_COLCON)
        if stub_pgrep:
            write_executable(self.bin / 'pgrep', FAKE_PGREP)
        self.env = {
            'PATH': f'{self.bin}:{os.environ.get("PATH", "/usr/bin:/bin")}',
            'HOME': os.environ.get('HOME', '/tmp'),
            'REAL_PYTHON': sys.executable,
            'FAKE_CLI_LOG': str(self.cli_log), 'FAKE_ROS_LOG': str(self.ros_log),
            'FAKE_COLCON_LOG': str(self.colcon_log),
            'FAKE_SITE': SITE, 'FAKE_SITE_DIR': str(root / 'site'),
            'FAKE_RUNTIME_PATTERN': runtime_pattern,
            'FAKE_ODOM_LINE': self.ODOM_LINE,
            'BIG_ROS2_PYTHON': str(self.bin / 'python3'),
            'BIG_ROS2_OUTPUT_ROOT': str(self.out),
        }

    def run(self, script, *args, env=None):
        # 固定用系统自带的 /bin/bash（macOS 上是 3.2）：脚本必须兼容它，测试也只在它上面跑才有意义
        return subprocess.run(
            ['/bin/bash', str(script), *args], env=env or self.env,
            capture_output=True, encoding='utf-8', errors='replace', timeout=60)

    def with_real_pgrep(self):
        """保留替身工具，但用真的 pgrep（要检测测试自己起的“残留进程”时用）。"""
        directory = self.bin.parent / 'real-bin'
        directory.mkdir(parents=True, exist_ok=True)
        link = directory / 'pgrep'
        if not link.exists():
            link.symlink_to(shutil.which('pgrep'))
        env = dict(self.env)
        env['PATH'] = f'{directory}:{env["PATH"]}'
        return env
