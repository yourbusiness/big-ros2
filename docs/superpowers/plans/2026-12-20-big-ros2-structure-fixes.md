# big-ros2 框架结构修复 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 落实 2026-12-20 第二轮“框架结构复核”里用户点头的三组改动：① 依赖声明、废弃用法、死值与卫生项；② `build_command` 提到 ros、`standard_args` 接线；③ 补回迁移时丢失的测试断言并订正施工图。

**Architecture:** 不新增包、不改分层。把两处逐字重复的 cmd_vel 构造提到 ROS 适配层（`big_ros2_ros`），把脚本里内嵌的 Python 收进可测试的模块；用“测试先行”给每个修复配一条会先红的断言；把旧仓库有、迁移时丢掉的脚本/契约断言移植回来，并借此收紧残留进程模式、修掉 bash 3.2 在 UTF-8 区域下的两个真 bug；最后让 `package.xml` 与真实 import 的一致性、施工图的过时条目都有测试或文档兜底。

**Tech Stack:** ROS 2 Jazzy（rclpy、launch、nav2）、Python 3.11、pytest、macOS 自带 bash 3.2、colcon。

**约束（来自用户规则）：** 直接在 `main` 上改并原子提交，不建分支；每个修复先写失败测试、看到红再改；不改公开 API 签名（`PatrolEngine` 构造参数保持不变）；单文件不超过 500 行；不放宽已有断言。

---

## 接口与行为变更一览

| 位置 | 变更 | 性质 |
|---|---|---|
| `big_ros2_ros/cmd_vel.py`（新） | `build_command(cmd_vel_type, frame_id, stamp, linear_x, angular_z)` | 迁入；`route_driver.build_command` / `teleop_arrow.build_command` 两个旧名字保留（转出口） |
| `big_ros2_ros/odom_snapshot.py`（新） | `format_odom(message)`、`read_odom(topic, timeout_s)`、`main(argv)`；`python3 -m big_ros2_ros.odom_snapshot <topic>` | 新模块，取代 `06_monitor.sh` 内嵌 Python；恢复旧版的速度输出 |
| `big_ros2_core/timestamps.py`（新） | `utc_timestamp() -> str` | 新模块；点位结果的 `timestamp` 统一为 UTC ISO |
| `ResolvedSite.measurement_values` | 新增字段（末尾，默认 `None`） | 追加字段，不影响位置参数 |
| `BatteryProvider.simulated` | 协议新增 `simulated: bool` | 追加属性；引擎不再硬编码 `'scripted'` |
| `_common.sh` | `BIG_PATROL_CLIENT_PATTERN`（新）；`BIG_LEFTOVER_PATTERN` / `BIG_DRIVER_PATTERN` 收紧到安装路径或模块写法 | 行为变更：不再误伤编辑器/测试/检索命令 |
| `mapping/03_record_bag.sh` | `ros2 bag record … --topics …` | 废弃的位置参数改为具名选项 |
| bringup 两个 launch 的 `adapter_arguments()` | 按 `spec.standard_args` 决定传哪些标准参数 | `standard_args` 从“只校验”变成“被使用” |

---

## 文件结构

**新建**

| 文件 | 职责 |
|---|---|
| `src/big_ros2_ros/big_ros2_ros/cmd_vel.py` | Twist / TwistStamped 速度指令构造（唯一实现） |
| `src/big_ros2_ros/big_ros2_ros/odom_snapshot.py` | 读一帧里程计并打印位姿与速度 |
| `src/big_ros2_core/big_ros2_core/timestamps.py` | 报告里机器可读时间戳的唯一出处 |
| `src/big_ros2_ros/test/test_cmd_vel.py` | 两种 cmd_vel 类型的构造断言 |
| `src/big_ros2_ros/test/test_odom_snapshot.py` | 格式化、超时、真实进程端到端 |
| `src/big_ros2_core/test/test_timestamps.py` | 时间戳可解析且为 UTC |
| `src/big_ros2_bringup/test/script_fixture.py` | 脚本流程测试的替身与沙箱（非测试模块） |
| `src/big_ros2_bringup/test/test_script_contract.py` | 脚本静态契约：bash 3.2、语法、exec、参数接线、进程模式 |
| `src/big_ros2_bringup/test/test_script_flows.py` | 用替身驱动真实脚本的流程级断言 |
| `src/big_ros2_bringup/test/test_selftest_script.py` | `00_selftest.sh` 在安装布局 / 源码树布局下的流程 |
| `src/big_ros2_bringup/test/test_source_contract.py` | package.xml ↔ 真实依赖、生产模块无未使用导入 |

**修改**：`_common.sh`、`02_run_patrol.sh`、`03_record_bag.sh`、`06_monitor.sh`、两个 bringup launch、`route_driver.py`、`teleop_arrow.py`、`battery.py`、`engine.py`、`config_summary.py`、`capture.py`、`charging.py`、`providers.py`、`site_config.py`、`robot_profile.py`、`task_config.py`、`_validation.py`、`site_cli.py`、`preflight.py`、各 `package.xml`、`docs/index.md`、`docs/migration.md`。

---

## 通用命令

所有命令在仓库根执行。需要 ROS 的测试先 source：

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.bash
source install/setup.bash
source ../big-ros2-extensions/install/setup.bash
```

- 聚焦跑一个测试：`cd src/<pkg> && python3 -m pytest test/<file>.py -q -p no:cacheprovider`
- 提交前：`colcon build --symlink-install && colcon test && colcon test-result --test-result-base build --verbose`
  （必须 source 扩展工作空间，否则 bringup 有 2 项以“适配器未安装”skip）

---

### Task 0: 提交计划

- [x] **Step 1: 写入本文件并提交**

```bash
git add docs/superpowers/plans/2026-12-20-big-ros2-structure-fixes.md
git commit -m "docs: 框架结构复核后的修复计划"
```

---

### Task 1: bash 3.2 在 UTF-8 区域下两条报错路径崩溃

系统 bash 3.2 在 UTF-8 locale 下把 `$path（` 的全角括号首字节并入变量名，`set -u` 时直接
`unbound variable` 退出（实测：`LANG=en_US.UTF-8` 下 `big_common_tools_script missing.sh` 与
`big_common_require_sim` 都崩，C locale 下正常）。施工图 §7.4 自己规定“变量后紧跟中文写 `${var}`”。

**Files:**
- Create: `src/big_ros2_bringup/test/test_script_contract.py`
- Modify: `src/big_ros2_bringup/scripts/_common.sh:123,182`

- [x] **Step 1: 写失败测试**（新文件，全文）

```python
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
    return subprocess.run(['bash', '-c', command], env=env or clean_env(),
                          capture_output=True, text=True, timeout=60)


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
```

- [x] **Step 2: 确认是红的**

Run: `python3 -m pytest src/big_ros2_bringup/test/test_script_contract.py -q -p no:cacheprovider`
Expected: 2 failed —— 一条列出 `_common.sh:123`、`:182`；一条报 `unbound variable`

- [x] **Step 3: 最小修复**

```bash
# _common.sh:123
    big_fail "找不到工具脚本：${path}（先构建 big_ros2_tools）"
# _common.sh:182
    big_fail "仿真/运行环境没在跑（需要匹配 ${pattern}）"
```

- [x] **Step 4: 确认是绿的**，`/bin/bash -n src/big_ros2_bringup/scripts/_common.sh` 通过
- [x] **Step 5: Commit** `fix(bringup): 报错提示里的变量加花括号，bash 3.2 的 UTF-8 区域下不再崩`

---

### Task 2: 建图录包脚本用了已废弃的位置参数

本机 Jazzy 的 `ros2 bag record --help` 把位置参数标为 `(deprecated)`；巡检那份已用 `--topics`。

**Files:**
- Modify: `src/big_ros2_bringup/scripts/mapping/03_record_bag.sh:80`
- Test: `src/big_ros2_bringup/test/test_script_contract.py`（追加）

- [x] **Step 1: 写失败测试**（追加到 `test_script_contract.py`）

```python
BAG_SCRIPTS = (MAPPING / '03_record_bag.sh', PATROL / '04_record_bag.sh')


def test_record_bag_scripts_use_the_topics_option():
    for script in BAG_SCRIPTS:
        source = read(script)
        record_lines = [line for line in source.splitlines()
                        if line.startswith('ros2 bag record')]
        assert len(record_lines) == 1, script
        assert '--topics' in record_lines[0], record_lines[0]
        assert 'ros2 bag info' in source and 'trap on_exit EXIT' in source
```

- [x] **Step 2: 确认是红的**（`03_record_bag.sh` 那一项）
- [x] **Step 3: 最小修复**

```bash
ros2 bag record -o "$BAG" --topics $REQUIRED_TOPICS $OPTIONAL_TOPICS
```

- [x] **Step 4: 确认是绿的**
- [x] **Step 5: Commit** `fix(bringup): 建图录包改用 --topics，不再用已废弃的位置参数`

---

### Task 3: 残留进程模式误伤无关命令、漏掉 map_saver、含不存在的可执行名

真实进程命令行取自运行中的无界面巡检栈（21 个进程）。现在的模式里 `teleop_arrow`、
`big_ros2_ros/preflight`、`big_ros2_mapping/(…)`、`big_patrol_client` 是裸名字，会匹配
`vim …/teleop_arrow.py`、`git diff -- …/preflight.py`、`rg big_patrol_client` —— `cleanup --kill`
会把编辑器、测试、检索命令当成残留杀掉。框架自己的可执行文件一律按安装路径
（`lib/<pkg>/<exe>`）或模块写法（`python3 -m big_ros2_mapping.<tool>`）匹配。

**Files:**
- Modify: `src/big_ros2_bringup/scripts/_common.sh:129-130`
- Modify: `src/big_ros2_bringup/scripts/patrol/02_run_patrol.sh:34`
- Test: `src/big_ros2_bringup/test/test_script_contract.py`（追加）

- [x] **Step 1: 写失败测试**（追加）

```python
def shell_variable(name):
    """取出 _common.sh 里的一个变量（不解析 site）。"""
    proc = run_bash(
        f'big_common_need=none; source {shlex.quote(str(COMMON))}; printf "%s" "${name}"')
    assert proc.returncode == 0, proc.stderr
    return proc.stdout


WS = '<ws>'


def test_leftover_pattern_matches_every_process_the_stack_starts():
    pattern = shell_variable('BIG_LEFTOVER_PATTERN')
    leftovers = (
        f'<py> <ros>/bin/ros2 launch big_ros2_bringup patrol.launch.py headless:=true',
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
```

- [x] **Step 2: 确认是红的**：`map_saver_cli` 不匹配；`teleop_arrow`、`map_check.py`、`preflight.py`、`rg big_patrol_client` 被误伤；`BIG_PATROL_CLIENT_PATTERN` 未定义
- [x] **Step 3: 修复**

```bash
# _common.sh（替换原两行）
BIG_LEFTOVER_PATTERN='ros2 launch|ros_gz|ros2 bag|gz sim|slam_toolbox|rviz2|parameter_bridge|robot_state_publisher|nav2_map_server/map_server|nav2_map_server/map_saver_cli|nav2_amcl/amcl|nav2_controller/controller_server|nav2_smoother/smoother_server|nav2_planner/planner_server|nav2_route/route_server|nav2_behaviors/behavior_server|nav2_velocity_smoother/velocity_smoother|nav2_collision_monitor/collision_monitor|nav2_bt_navigator/bt_navigator|nav2_waypoint_follower/waypoint_follower|opennav_docking/opennav_docking|nav2_lifecycle_manager/lifecycle_manager|lib/big_ros2_patrol/big_patrol_|lib/big_ros2_ros/preflight|big_ros2_mapping\.(route_driver|map_check|map_promote)|lib/big_ros2_tools/teleop_arrow'
BIG_DRIVER_PATTERN='big_ros2_mapping\.route_driver|lib/big_ros2_tools/teleop_arrow'
BIG_PATROL_CLIENT_PATTERN='lib/big_ros2_patrol/big_patrol_client'
```

```bash
# patrol/02_run_patrol.sh:34
big_common_matching_processes "$BIG_PATROL_CLIENT_PATTERN"
```

- [x] **Step 4: 确认是绿的**
- [x] **Step 5: Commit** `fix(bringup): 残留进程模式按安装路径匹配，不再误伤编辑器与测试`

---

### Task 4: 移植其余脚本静态断言（旧仓库有、迁移时丢掉的）

这些断言对现在的代码应当直接是绿的，作用是把“契约”重新固定下来。

**Files:**
- Test: `src/big_ros2_bringup/test/test_script_contract.py`（追加）

- [x] **Step 1: 追加测试**

```python
def test_every_script_passes_the_bash_syntax_check():
    for script in ALL_SCRIPTS:
        proc = subprocess.run(['/bin/bash', '-n', str(script)],
                              capture_output=True, text=True, timeout=60)
        assert proc.returncode == 0, f'{script.name}: {proc.stderr}'


def test_long_running_scripts_exec_their_command_so_ctrl_c_reaches_it():
    for script, command in (
            (MAPPING / '01_start.sh', 'exec ros2 launch big_ros2_bringup mapping.launch.py'),
            (PATROL / '01_start.sh', 'exec ros2 launch big_ros2_bringup patrol.launch.py'),
            (MAPPING / '02_pre_drive_check.sh', 'exec ros2 run big_ros2_ros preflight'),
            (MAPPING / '04_drive.sh', 'exec ros2 run big_ros2_tools teleop_arrow'),
            (PATROL / '02_run_patrol.sh', 'exec ros2 run big_ros2_patrol big_patrol_client'),
            (PATROL / '03_monitor.sh', 'exec ros2 run big_ros2_patrol big_patrol_monitor')):
        assert command in read(script), (script.name, command)


def test_start_scripts_pass_explicit_switches_and_check_for_leftovers():
    for directory, launch in ((MAPPING, 'mapping'), (PATROL, 'patrol')):
        source = read(directory / '01_start.sh')
        for needle in ('big_common_require_no_leftovers',
                       f'exec ros2 launch big_ros2_bringup {launch}.launch.py',
                       '"headless:=$HEADLESS" "use_rviz:=$USE_RVIZ"'):
            assert needle in source, (launch, needle)


def test_run_patrol_checks_health_first_and_refuses_a_second_client():
    source = read(PATROL / '02_run_patrol.sh')
    for needle in ('big_common_require_sim', '"$BIG_PATROL_CLIENT_PATTERN"',
                   '--check-set patrol --timeout 30', '--skip-precheck',
                   'output_dir:=', '--ros-args'):
        assert needle in source, needle


def test_monitor_scripts_are_read_only():
    for script in (MAPPING / '06_monitor.sh', PATROL / '03_monitor.sh'):
        assert 'big_common_require_sim' not in read(script), script


@pytest.mark.parametrize('folder, launch', (('mapping', 'mapping'), ('patrol', 'patrol')))
def test_selftests_follow_the_fixed_steps(folder, launch):
    source = read(SCRIPTS / folder / '00_selftest.sh')
    for needle in (
            'big_common_require_no_leftovers', 'colcon build --symlink-install',
            'colcon test && colcon test-result --verbose',
            'big_common_source_safe "$BIG_ROS2_WS_ROOT/install/setup.bash"',
            'install-only：未找到源码树，跳过构建与测试',
            f'ros2 launch big_ros2_bringup {launch}.launch.py --show-args',
            'ros2 launch "$adapter_pkg" "$adapter_file" --show-args',
            'python3 -m pytest "$site_dir/tests" -q -p no:cacheprovider',
            '该 site 没有自带测试', '自测通过'):
        assert needle in source, (folder, needle)


def test_unknown_argument_is_rejected_before_touching_ros():
    proc = subprocess.run(
        ['bash', str(PATROL / '05_cleanup.sh'), '--bogus'], env=clean_env(),
        capture_output=True, text=True, timeout=60)
    assert proc.returncode == 2
    assert '不认识的参数' in proc.stderr
```

（文件顶部补 `import pytest`。）

- [x] **Step 2: 全绿**（若有红的，按调试协议单独定位，不放宽断言）
- [x] **Step 3: Commit** `test(bringup): 补回迁移时丢掉的脚本静态契约断言`

---

### Task 5: `build_command` 两份逐字重复，提到 `big_ros2_ros`

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/cmd_vel.py`
- Create: `src/big_ros2_ros/test/test_cmd_vel.py`
- Modify: `src/big_ros2_mapping/big_ros2_mapping/route_driver.py:16,91-103`
- Modify: `src/big_ros2_tools/big_ros2_tools/teleop_arrow.py:13,31-42`
- Modify: `src/big_ros2_tools/package.xml`

- [x] **Step 1: 写失败测试**

```python
"""Twist / TwistStamped 速度指令构造（mapping 与 tools 共用）。"""
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped

from big_ros2_ros.cmd_vel import build_command


def test_plain_twist_carries_only_the_commanded_components():
    message = build_command('Twist', 'base_link', None, 0.25, -0.8)
    assert type(message) is Twist
    assert message.linear.x == 0.25 and message.linear.y == 0.0
    assert message.angular.z == -0.8


def test_stamped_twist_fills_header_and_twist():
    stamp = Time(sec=5, nanosec=250)
    message = build_command('TwistStamped', 'base_footprint', stamp, -0.1, 1.9)
    assert type(message) is TwistStamped
    assert message.header.frame_id == 'base_footprint'
    assert message.header.stamp == stamp
    assert message.twist.linear.x == -0.1 and message.twist.angular.z == 1.9


def test_both_callers_share_the_one_implementation():
    from big_ros2_mapping import route_driver
    from big_ros2_tools import teleop_arrow
    assert route_driver.build_command is build_command
    assert teleop_arrow.build_command is build_command
```

- [x] **Step 2: 确认是红的**（`ModuleNotFoundError: big_ros2_ros.cmd_vel`）
- [x] **Step 3: 实现**

```python
"""Twist / TwistStamped 速度指令构造；话题与类型由 profile 决定。"""
from geometry_msgs.msg import Twist, TwistStamped


def build_command(cmd_vel_type, frame_id, stamp, linear_x, angular_z):
    """构造 Twist 或 TwistStamped 命令；stamped 必须填 frame 与时间戳。"""
    if cmd_vel_type == 'TwistStamped':
        message = TwistStamped()
        message.header.frame_id = frame_id
        message.header.stamp = stamp
        twist = message.twist
    else:
        message = Twist()
        twist = message
    twist.linear.x = float(linear_x)
    twist.angular.z = float(angular_z)
    return message
```

两个调用方删除各自的 `build_command` 定义，改为：

```python
from big_ros2_ros.cmd_vel import build_command
```

（`geometry_msgs` 的导入保留：两个模块仍用它选择发布者的消息类型。）

`src/big_ros2_tools/package.xml` 在 `<depend>sensor_msgs</depend>` 后加：

```xml
  <depend>big_ros2_ros</depend>
```

- [x] **Step 4: 确认是绿的**；`colcon test --packages-select big_ros2_ros big_ros2_mapping big_ros2_tools` 全过
- [x] **Step 5: Commit** `refactor(ros): cmd_vel 构造提到 big_ros2_ros，mapping 与 tools 共用一份`

---

### Task 6: `06_monitor.sh` 内嵌 Python → `big_ros2_ros.odom_snapshot`，恢复速度输出

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/odom_snapshot.py`
- Create: `src/big_ros2_ros/test/test_odom_snapshot.py`
- Modify: `src/big_ros2_bringup/scripts/mapping/06_monitor.sh:37-62`
- Test: `src/big_ros2_bringup/test/test_script_contract.py`（追加）

- [x] **Step 1: 写失败测试**

`src/big_ros2_ros/test/test_odom_snapshot.py`：

```python
"""一帧里程计的位姿与速度快照。"""
import math
import subprocess
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry

from big_ros2_core.pose_utils import yaw_to_quaternion
from big_ros2_ros import odom_snapshot


def odometry(x, y, yaw, linear, angular):
    message = Odometry()
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    qx, qy, qz, qw = yaw_to_quaternion(yaw)
    message.pose.pose.orientation.x = qx
    message.pose.pose.orientation.y = qy
    message.pose.pose.orientation.z = qz
    message.pose.pose.orientation.w = qw
    message.twist.twist.linear.x = linear
    message.twist.twist.angular.z = angular
    return message


def test_format_odom_prints_pose_and_speed():
    line = odom_snapshot.format_odom(
        odometry(1.234, -2.0, math.pi / 2, 0.251, -0.8))
    assert line == ('位姿 x=1.23 m  y=-2.00 m  朝向 90°     '
                    '速度  前进 0.25 m/s  转向 -0.80 rad/s')


def test_main_reports_a_missing_stream_without_failing(capsys):
    assert odom_snapshot.main(['/odom_never_published_zz', '--timeout', '0.3']) == 0
    assert '[WARN] 没收到 /odom_never_published_zz' in capsys.readouterr().out


def test_module_prints_one_snapshot_from_a_live_stream():
    topic = '/odom_snapshot_test'
    rclpy.init()
    node = rclpy.create_node('odom_snapshot_test_publisher')
    publisher = node.create_publisher(Odometry, topic, 10)
    stop = threading.Event()

    def publish():
        while not stop.is_set():
            publisher.publish(odometry(3.0, 4.0, 0.0, 0.5, 1.9))
            time.sleep(0.05)

    worker = threading.Thread(target=publish, daemon=True)
    worker.start()
    try:
        proc = subprocess.run(
            [sys.executable, '-m', 'big_ros2_ros.odom_snapshot', topic],
            capture_output=True, text=True, timeout=60)
    finally:
        stop.set()
        worker.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == ('位姿 x=3.00 m  y=4.00 m  朝向 0°     '
                                   '速度  前进 0.50 m/s  转向 1.90 rad/s')
```

追加到 `test_script_contract.py`：

```python
def test_mapping_monitor_pose_delegates_to_the_shared_odom_snapshot_module():
    source = read(MAPPING / '06_monitor.sh')
    assert 'python3 -m big_ros2_ros.odom_snapshot "$TOPIC_ODOM"' in source
    assert 'rclpy' not in source and 'import yaml' not in source
```

- [x] **Step 2: 确认是红的**
- [x] **Step 3: 实现** `src/big_ros2_ros/big_ros2_ros/odom_snapshot.py`：

```python
"""打印一帧里程计的位姿与速度；只读，收不到也不算失败。

用法：
  python3 -m big_ros2_ros.odom_snapshot <odom 话题> [--timeout <秒>]
"""
import argparse
import math
import sys
import time

import rclpy
import rclpy.utilities
from nav_msgs.msg import Odometry
from rclpy.node import Node

from big_ros2_core.pose_utils import quaternion_to_yaw

DEFAULT_TIMEOUT_S = 5.0


def format_odom(message) -> str:
    """一帧里程计 -> 终端里的一行：位姿（朝向按角度）加线速度、角速度。"""
    pose = message.pose.pose
    orientation = pose.orientation
    yaw = quaternion_to_yaw(
        (orientation.x, orientation.y, orientation.z, orientation.w))
    twist = message.twist.twist
    return (f'位姿 x={pose.position.x:.2f} m  y={pose.position.y:.2f} m  '
            f'朝向 {math.degrees(yaw):.0f}°     速度  前进 {twist.linear.x:.2f} m/s  '
            f'转向 {twist.angular.z:.2f} rad/s')


def read_odom(topic, timeout_s=DEFAULT_TIMEOUT_S):
    """等到一帧里程计就返回它；超时返回 None。"""
    rclpy.init(args=None)
    node = Node('big_ros2_odom_snapshot')
    received = []
    try:
        node.create_subscription(Odometry, topic, received.append, 10)
        deadline = time.monotonic() + timeout_s
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return received[0] if received else None


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('topic', help='Odometry 话题')
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_S,
                        help=f'最多等多少秒（默认 {DEFAULT_TIMEOUT_S:g}）')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None) -> int:
    args = parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        print('--timeout 必须是大于 0 的有限数字', file=sys.stderr)
        return 2
    message = read_odom(args.topic, args.timeout)
    if message is None:
        print(f'  [WARN] 没收到 {args.topic}：仿真/机器人没起来，'
              '或这个终端的 domain / RMW 与运行中的不一致')
        return 0
    print(format_odom(message))
    return 0


if __name__ == '__main__':
    sys.exit(main())
```

`06_monitor.sh` 的 `print_pose` 整段（heredoc）换成：

```bash
print_pose() {
  python3 -m big_ros2_ros.odom_snapshot "$TOPIC_ODOM"
}
```

用法行同步为“只打印一次位姿和速度”。

- [x] **Step 4: 确认是绿的**；`colcon test --packages-select big_ros2_ros big_ros2_bringup`
- [x] **Step 5: Commit** `refactor(ros,bringup): 建图监控的位姿打印收进 odom_snapshot 模块，恢复速度输出`

---

### Task 7: `standard_args` 声明了但框架从不读

**Files:**
- Modify: `src/big_ros2_bringup/launch/mapping.launch.py:25-38`
- Modify: `src/big_ros2_bringup/launch/patrol.launch.py:25-38`
- Test: `src/big_ros2_bringup/test/test_mapping_launch.py`、`test_patrol_launch.py`（各追加）

- [x] **Step 1: 写失败测试**（两个文件各加一条，函数体相同，只是 `mapping` / `patrol` 不同）

```python
def test_only_standard_arguments_declared_by_the_adapter_are_passed(
        tmp_path, monkeypatch):
    mapping, _, _ = prepare(tmp_path, monkeypatch)
    site = load_site_and_profile()
    spec = replace(site_fixture.adapter_spec(),
                   standard_args=('x_pose', 'z_pose', 'yaw'))
    keys = [key for key, _ in mapping.adapter_arguments(site, spec)]
    assert keys == ['x_pose', 'yaw', 'world', 'headless']
```

- [x] **Step 2: 确认是红的**（实际多出 `use_sim_time`、`y_pose`）
- [x] **Step 3: 修复**（两个 launch 文件相同）

```python
def adapter_arguments(site, spec):
    """Ordered arguments: standard site/profile values have the final say."""
    standard = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'x_pose': launch_value(site.dock.x),
        'y_pose': launch_value(site.dock.y),
        'yaw': launch_value(site.dock.yaw),
    }
    args = list(site.adapter_args.items())
    args.extend((name, standard[name])
                for name in spec.standard_args if name in standard)
    if spec.supports_world:
        args.append(('world', str(site.world)))
    if spec.supports_headless:
        args.append(('headless', LaunchConfiguration('headless')))
    return args
```

- [x] **Step 4: 确认是绿的**
- [x] **Step 5: Commit** `fix(bringup): 适配 launch 的标准参数按 spec.standard_args 传`

---

### Task 8: `package.xml` 与真实依赖对不上（加契约测试守住）

**Files:**
- Create: `src/big_ros2_bringup/test/test_source_contract.py`
- Modify: `src/big_ros2_mapping/package.xml`、`big_ros2_patrol/package.xml`、`big_ros2_navigation/package.xml`、`big_ros2_tools/package.xml`、`big_ros2_payload/package.xml`、`big_ros2_bringup/package.xml`、`big_ros2_ros/package.xml`

- [x] **Step 1: 写失败测试**

```python
"""源码级契约：package.xml 与代码的真实依赖一致；生产模块没有未使用的导入。"""
import ast
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

WORKSPACE = Path(__file__).resolve().parents[3]
PACKAGES = (
    'big_ros2_core', 'big_ros2_ros', 'big_ros2_payload', 'big_ros2_mapping',
    'big_ros2_navigation', 'big_ros2_patrol', 'big_ros2_safety',
    'big_ros2_bringup', 'big_ros2_tools',
)
MESSAGE_PACKAGES = {
    'action_msgs', 'builtin_interfaces', 'geometry_msgs', 'lifecycle_msgs',
    'nav2_msgs', 'nav_msgs', 'rosgraph_msgs', 'sensor_msgs', 'std_msgs',
}
MODULE_TO_PACKAGE = {
    'yaml': 'python3-yaml', 'pytest': 'python3-pytest', 'rclpy': 'rclpy',
    'launch': 'launch', 'launch_ros': 'launch_ros',
    'ament_index_python': 'ament_index_python', 'tf2_ros': 'tf2_ros',
}
# 施工图 §3 要求 bringup 依赖全部框架包（聚合包，保证构建顺序与安装完整）
DECLARED_ON_PURPOSE = {
    'big_ros2_bringup': {'big_ros2_payload', 'big_ros2_safety'},
}
STDLIB = set(sys.stdlib_module_names)


def package_of(token):
    """python 模块名或被按名字引用的包 -> package.xml 里的依赖名。"""
    if token in PACKAGES or token in MESSAGE_PACKAGES:
        return token
    return MODULE_TO_PACKAGE.get(token, token)


def references(path):
    """一个文件里 import 的模块，以及按名字引用的包（ros2 run/launch、python -m、
    package=…、get_package_share_directory）。"""
    text = path.read_text(encoding='utf-8')
    found = set()
    if path.suffix == '.py':
        for node in ast.walk(ast.parse(text)):
            if isinstance(node, ast.Import):
                found.update(alias.name.split('.')[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                found.add(node.module.split('.')[0])
    for pattern in (r'(?:ros2 run|ros2 launch|python3 -m) ([A-Za-z0-9_]+)',
                    r"package='([A-Za-z0-9_]+)'",
                    r"get_package_share_directory\('([A-Za-z0-9_]+)'\)"):
        found.update(match.group(1) for match in re.finditer(pattern, text))
    return found - STDLIB


def usage(package_dir, name):
    """(生产代码用到的依赖, 测试用到的依赖)。"""
    production, tests = set(), set()
    for path in sorted(package_dir.rglob('*')):
        if (not path.is_file() or path.suffix not in ('.py', '.sh')
                or path.name == 'setup.py'):
            continue
        target = tests if 'test' in path.relative_to(package_dir).parts else production
        target.update(package_of(token) for token in references(path)
                      if token != name)
    return production, tests


def manifest(package_dir):
    root = ET.parse(package_dir / 'package.xml').getroot()
    declared, test_declared = set(), set()
    for node in root:
        if node.tag in ('depend', 'exec_depend', 'build_depend'):
            declared.add(node.text.strip())
        elif node.tag == 'test_depend':
            test_declared.add(node.text.strip())
    return declared, test_declared


def test_manifests_match_real_dependencies():
    problems = []
    for name in PACKAGES:
        package_dir = WORKSPACE / 'src' / name
        declared, test_declared = manifest(package_dir)
        production, tests = usage(package_dir, name)
        for dependency in sorted(production - declared):
            problems.append(
                f'{name}: 生产代码用了 {dependency}，package.xml 没有声明为 <depend>')
        for dependency in sorted(tests - declared - test_declared):
            problems.append(f'{name}: 测试用了 {dependency}，package.xml 没有声明')
        unused = declared - production - DECLARED_ON_PURPOSE.get(name, set())
        for dependency in sorted(unused):
            where = '只有测试在用，应声明为 <test_depend>' if dependency in tests \
                else '包里没有任何地方用到'
            problems.append(f'{name}: 声明了 {dependency}，但{where}')
        for dependency in sorted(test_declared & production):
            problems.append(
                f'{name}: {dependency} 生产代码也在用，不能只声明为 <test_depend>')
    assert not problems, '\n'.join(problems)
```

（Task 13 会往这个文件追加“未使用导入”的检查。）

- [x] **Step 2: 确认是红的**，预期报出：

```
big_ros2_mapping: 生产代码用了 python3-yaml，package.xml 没有声明为 <depend>
big_ros2_patrol: 声明了 action_msgs，但包里没有任何地方用到
big_ros2_patrol: 声明了 geometry_msgs，但只有测试在用，应声明为 <test_depend>   （nav_msgs / nav2_msgs / sensor_msgs / tf2_ros 同）
big_ros2_patrol: 测试用了 python3-yaml，package.xml 没有声明
big_ros2_navigation: 声明了 launch_ros，但包里没有任何地方用到
big_ros2_payload / big_ros2_navigation / big_ros2_tools: 测试用了 python3-yaml，package.xml 没有声明
big_ros2_ros / big_ros2_mapping / big_ros2_tools: 测试用了 builtin_interfaces，package.xml 没有声明
big_ros2_bringup: 生产代码用了 nav2_map_server，package.xml 没有声明为 <depend>
big_ros2_bringup: python3-pytest 生产代码也在用，不能只声明为 <test_depend>
big_ros2_bringup: 测试用了 big_ros2_mapping / python3-yaml，package.xml 没有声明
```

- [x] **Step 3: 订正 package.xml**

| 包 | 改动 |
|---|---|
| `big_ros2_mapping` | 加 `<depend>python3-yaml</depend>`；加 `<test_depend>builtin_interfaces</test_depend>`（测试也用 yaml，已被生产依赖覆盖） |
| `big_ros2_patrol` | `geometry_msgs`、`nav2_msgs`、`nav_msgs`、`sensor_msgs`、`tf2_ros` 从 `<depend>` 挪到 `<test_depend>`；删 `action_msgs`；加 `<test_depend>python3-yaml</test_depend>` |
| `big_ros2_navigation` | 删 `launch_ros`（`python3-yaml` 已是生产依赖，测试用它不需要另加 test_depend） |
| `big_ros2_tools` | 加 `<test_depend>python3-yaml</test_depend>`、`<test_depend>builtin_interfaces</test_depend>` |
| `big_ros2_payload` | 加 `<test_depend>python3-yaml</test_depend>` |
| `big_ros2_ros` | 加 `<test_depend>builtin_interfaces</test_depend>` |
| `big_ros2_bringup` | 加 `<depend>nav2_map_server</depend>`、`<depend>python3-pytest</depend>`（原 `<test_depend>python3-pytest</test_depend>` 删除）；加 `<test_depend>big_ros2_mapping</test_depend>`、`<test_depend>python3-yaml</test_depend>` |

- [x] **Step 4: 确认是绿的**；`colcon build --symlink-install` 9/9
- [x] **Step 5: Commit** `fix: package.xml 与真实依赖对齐，并加契约测试守住`

---

### Task 9: 电池 provider 对称地暴露 `simulated`

`ChargingBehavior` 有 `simulated`，`BatteryProvider` 没有，引擎只能硬编码 `'scripted'`。

**Files:**
- Modify: `src/big_ros2_payload/big_ros2_payload/battery.py`
- Modify: `src/big_ros2_patrol/big_ros2_patrol/engine.py:246`
- Test: `src/big_ros2_payload/test/test_battery.py`、`src/big_ros2_patrol/test/test_engine.py`

- [x] **Step 1: 写失败测试**

`test_battery.py` 追加：

```python
def test_only_scripted_battery_is_simulated():
    assert ScriptedBattery(task()).simulated is True
    assert TopicBattery(FakeSampler(80.0)).simulated is False
    assert NoBattery().simulated is False
```

`test_engine.py` 追加：

```python
def test_recharge_simulated_flag_follows_the_battery_provider(tmp_path):
    task = make_task(
        [waypoint('pt_01'), waypoint('pt_02', x=2.0)],
        low_battery=LowBatteryPolicy(
            after_waypoint='pt_01', battery_percent=15.0, threshold_percent=20.0))

    class MeasuredBattery:        # 读数是实测的，即使 profile 写的是 scripted
        simulated = False

        def sample(self, waypoint):
            return 15.0

    engine, reporter = build_engine(tmp_path, task, battery=MeasuredBattery())
    assert engine.run() == 'succeeded'
    assert engine.summary['recharge']['simulated'] is False
    battery_low = next(e for e in events(reporter) if e['event'] == 'battery_low')
    assert battery_low['simulated'] is False
```

- [x] **Step 2: 确认是红的**
- [x] **Step 3: 实现**

`battery.py`：协议加 `simulated: bool`；三个实现各加类属性（`ScriptedBattery.simulated = True`，其余 `False`）。

`engine.py:246`：`simulated = self.profile.runtime.providers.battery == 'scripted'` → `simulated = bool(self.battery.simulated)`。

- [x] **Step 4: 确认是绿的**（顺带检查 `test_engine.py` 的 `make_profile(battery=…)` 参数是否还有调用方；没有就一并去掉）
- [x] **Step 4b: 在带真实 ROS 的集成测试上确认** `colcon test --packages-select big_ros2_patrol`
- [x] **Step 5: Commit** `refactor(payload,patrol): 电池 provider 暴露 simulated，引擎不再硬编码 scripted`

---

### Task 10: `config_summary` 绕过 `require_task()`

**Files:**
- Modify: `src/big_ros2_patrol/big_ros2_patrol/config_summary.py:28-30`
- Test: `src/big_ros2_patrol/test/test_config_summary.py`

- [x] **Step 1: 写失败测试**

```python
def test_summary_without_task_reports_the_standard_require_task_error(
        tmp_path, monkeypatch):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter', lambda _: GENERIC_ADAPTER)
    site = replace(load_site_and_profile(make_site(tmp_path)), task=None)
    with pytest.raises(SiteConfigError, match='先完成建图并测绘点位'):
        config_summary.format_summary(site)
```

（文件顶部补 `from dataclasses import replace`、`from big_ros2_core.errors import SiteConfigError`。）

- [x] **Step 2: 确认是红的**
- [x] **Step 3: 修复**

```python
    profile = site.profile
    task = site.require_task()
```

- [x] **Step 4: 确认是绿的**
- [x] **Step 5: Commit** `fix(patrol): 巡检配置摘要走 require_task()，缺 task 的提示与其它入口一致`

---

### Task 11: 点位结果的 `timestamp` 两种格式

拍照点的 `timestamp` 是 UTC、微秒；`[]` 与 `[check_conditions]` 点是本地时区、秒——同一个列表里
两种格式。统一为拍照点现有的格式（UTC ISO），并把同一个表达式的三处出现收进
`big_ros2_core.timestamps`。运行级的 `started_at`/`finished_at`、事件时间戳保持本地时间不动
（那是给人看时间轴用的，终端里显示的是本地时间）。

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/timestamps.py`
- Create: `src/big_ros2_core/test/test_timestamps.py`
- Modify: `src/big_ros2_payload/big_ros2_payload/capture.py:2,62`
- Modify: `src/big_ros2_payload/big_ros2_payload/charging.py:2,23-24,59`
- Modify: `src/big_ros2_patrol/big_ros2_patrol/engine.py:106,169`
- Test: `src/big_ros2_patrol/test/test_engine.py`（追加）

- [x] **Step 1: 写失败测试**

`src/big_ros2_core/test/test_timestamps.py`：

```python
from datetime import datetime, timezone

from big_ros2_core.timestamps import utc_timestamp


def test_utc_timestamp_is_a_parseable_utc_instant():
    before = datetime.now(timezone.utc)
    value = utc_timestamp()
    after = datetime.now(timezone.utc)
    parsed = datetime.fromisoformat(value)
    assert parsed.tzinfo == timezone.utc
    assert before <= parsed <= after
```

追加到 `test_engine.py`：

```python
def test_point_timestamps_are_utc_for_visit_only_and_condition_only_points(tmp_path):
    for run_id, actions in (('run_1', ()), ('run_2', ('check_conditions',))):
        task = make_task([waypoint('pt_01', actions=actions)])
        engine, _ = build_engine(tmp_path, task, run_id=run_id)
        assert engine.run() == 'succeeded'
        stamp = datetime.fromisoformat(engine.summary['points'][0]['timestamp'])
        assert stamp.tzinfo == timezone.utc, actions
```

（文件顶部补 `from datetime import datetime, timezone`。）

- [x] **Step 2: 确认是红的**：core 那条 `ModuleNotFoundError`；引擎那条 `tzinfo` 是本地时区
- [x] **Step 3: 实现**

`src/big_ros2_core/big_ros2_core/timestamps.py`：

```python
"""报告里机器可读时间戳的唯一出处：点位 timestamp 与充电 finished_at 同格式。"""
from datetime import datetime, timezone


def utc_timestamp() -> str:
    """UTC、带时区、微秒精度的 ISO 8601 字符串。"""
    return datetime.now(timezone.utc).isoformat()
```

`capture.py`：删 `from datetime import datetime, timezone`，加
`from big_ros2_core.timestamps import utc_timestamp`；`timestamp=datetime.now(timezone.utc).isoformat()`
→ `timestamp=utc_timestamp()`。

`charging.py`：删 `from datetime import datetime, timezone` 与 `_finished_at()`，加
`from big_ros2_core.timestamps import utc_timestamp`；`finished_at=_finished_at()` →
`finished_at=utc_timestamp()`。

`engine.py`：加 `from big_ros2_core.timestamps import utc_timestamp`；两处
`'timestamp': wall_time()` → `'timestamp': utc_timestamp()`（`wall_time` 仍用于进度文件与事件）。

- [x] **Step 4: 确认是绿的**；`colcon test --packages-select big_ros2_core big_ros2_payload big_ros2_patrol`
- [x] **Step 5: Commit** `fix(patrol,payload): 点位 timestamp 统一为 UTC ISO，时间戳表达式收进 core`

---

### Task 12: measurements.yaml 被读盘解析两次

`load_site_and_profile` 在第二级校验时已经解析并校验过 measurements，`build_payload` 又读一遍。
`ResolvedSite` 新增 `measurement_values` 带上解析结果。

**Files:**
- Modify: `src/big_ros2_core/big_ros2_core/site_config.py:84,257-277,283-298`
- Modify: `src/big_ros2_payload/big_ros2_payload/providers.py:5,33-43`
- Test: `src/big_ros2_core/test/test_site_config.py`、`src/big_ros2_payload/test/test_providers.py`

- [x] **Step 1: 写失败测试**

追加到 `test_site_config.py`：

```python
def test_loaded_site_carries_the_parsed_measurements(tmp_path, monkeypatch):
    assert load(tmp_path, monkeypatch, with_task=False).measurement_values is None
    site = load(tmp_path, monkeypatch, with_task=True)
    assert set(site.measurement_values) == {
        waypoint.name for waypoint in site.require_task().waypoints}
    assert isinstance(
        site.measurement_values[site.require_task().waypoints[0].name]['illumination_lux'],
        float)
```

`test_providers.py`：夹具改为同时给出解析结果，并新增一条“不再读盘”的断言。

```python
def loaded_site(tmp_path, synthetic=True):
    path = write_measurements(tmp_path, synthetic=synthetic)
    provider = 'synthetic' if synthetic else 'table'
    return SimpleNamespace(
        measurements=path,
        measurement_values=load_measurements(path, TASK, provider))
```

（原四处 `SimpleNamespace(measurements=write_measurements(...))` 改为 `loaded_site(...)`；
`SimpleNamespace(measurements=None)` 改为 `SimpleNamespace(measurements=None, measurement_values=None)`。）

```python
def test_factory_reuses_measurements_parsed_by_site_loading(monkeypatch):
    """measurements.yaml 只在加载 site 时读一次；build_payload 不再碰文件。"""
    site = SimpleNamespace(
        measurements='/must/not/be/read.yaml',
        measurement_values={WP.name: {'illumination_lux': 300.0, 'ranges': {}}})
    monkeypatch.setattr(
        'big_ros2_core.task_config.load_measurements',
        lambda *args: pytest.fail('build_payload 不应该再读 measurements 文件'))
    bundle = build_payload(profile(), site, TASK, object())
    assert bundle.measurements.lookup(WP)['illumination_lux'] == 300.0
```

（文件顶部补 `from big_ros2_core.task_config import load_measurements`。）

- [x] **Step 2: 确认是红的**：core 报 `AttributeError: measurement_values`；payload 的“不再读盘”那条 `pytest.fail`
- [x] **Step 3: 实现**

`site_config.py`：

```python
@dataclass(frozen=True)
class ResolvedSite:
    ...
    runtime_pattern: str
    measurement_values: dict | None = None    # 第二级校验时解析并校验过的 measurements 数据
```

`_load` 里：`measurement_values = None` 与 `task = None` 同时初始化；原来的
`values = load_measurements(measurements, task, profile.runtime.providers.measurements)` 改名为
`measurement_values = load_measurements(...)`，后面的 `values[waypoint.name]` 同步改名；
构造 `ResolvedSite(...)` 时加 `measurement_values=measurement_values`。

`providers.py`：

```python
    if site.measurements is None or site.measurement_values is None:
        raise PayloadConfigError(
            f'measurements provider={provider_id} 需要 site.measurements 文件')
    # 加载 site 时已经解析并校验过（第二级校验），这里不再读盘
    cls = TableMeasurements if provider_id == 'table' else SyntheticMeasurements
    return cls(site.measurement_values)
```

并删掉 `from big_ros2_core.task_config import load_measurements`。

- [x] **Step 4: 确认是绿的**；`colcon test --packages-select big_ros2_core big_ros2_payload big_ros2_patrol big_ros2_bringup`
- [x] **Step 5: Commit** `refactor(core,payload): 解析过的 measurements 随 ResolvedSite 带下去，不再读盘两次`

---

### Task 13: 3 处未使用的导入（加 AST 守卫）

**Files:**
- Modify: `src/big_ros2_bringup/test/test_source_contract.py`（追加）
- Modify: `src/big_ros2_core/big_ros2_core/site_cli.py:4`、`site_config.py:7`、`src/big_ros2_ros/big_ros2_ros/preflight.py:32`

- [x] **Step 1: 写失败测试**（追加到 `test_source_contract.py`）

```python
def test_production_modules_have_no_unused_imports():
    problems = []
    for name in PACKAGES:
        package_dir = WORKSPACE / 'src' / name
        for path in sorted(package_dir.rglob('*.py')):
            if ('test' in path.relative_to(package_dir).parts
                    or path.name in ('setup.py', '__init__.py')):
                continue
            tree = ast.parse(path.read_text(encoding='utf-8'))
            imported = {}
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        imported[(alias.asname or alias.name).split('.')[0]] = node.lineno
                elif isinstance(node, ast.ImportFrom):
                    for alias in node.names:
                        imported[alias.asname or alias.name] = node.lineno
            used = {node.id for node in ast.walk(tree) if isinstance(node, ast.Name)}
            for symbol, line in imported.items():
                if symbol not in used:
                    problems.append(
                        f'{path.relative_to(WORKSPACE)}:{line} 未使用的导入 {symbol}')
    assert not problems, '\n'.join(problems)
```

- [x] **Step 2: 确认是红的**，预期 3 行：

```
src/big_ros2_core/big_ros2_core/site_cli.py:4 未使用的导入 Path
src/big_ros2_core/big_ros2_core/site_config.py:7 未使用的导入 require_bool
src/big_ros2_ros/big_ros2_ros/preflight.py:32 未使用的导入 CheckResult
```

- [x] **Step 3: 最小修复**：删掉这三个导入（`site_config.py` 从导入列表里去掉 `require_bool`，`preflight.py` 的导入列表里去掉 `CheckResult,`）
- [x] **Step 4: 确认是绿的**
- [x] **Step 5: Commit** `chore: 删掉 3 处未使用的导入，并加静态检查防止再出现`

---

### Task 14: `_names()` 在 core 里三份相同

触发“第三次重复必须抽象”：`robot_profile.py`、`site_config.py`、`task_config.py` 各有一份相同的
两行函数。并进已有的共享模块 `_validation.py`，改名 `field_names`。纯重构，行为不变，由 core 现有
147 项测试守住。

**Files:**
- Modify: `src/big_ros2_core/big_ros2_core/_validation.py`
- Modify: `src/big_ros2_core/big_ros2_core/robot_profile.py:115-127`
- Modify: `src/big_ros2_core/big_ros2_core/site_config.py`
- Modify: `src/big_ros2_core/big_ros2_core/task_config.py`

- [x] **Step 1: 实现**

`_validation.py` 顶部加 `from dataclasses import fields`，并新增：

```python
def field_names(dataclass_type):
    """dataclass 的字段名元组，按声明顺序。"""
    return tuple(item.name for item in fields(dataclass_type))
```

三个模块：删掉各自的 `_names` 定义，从 `._validation` 导入 `field_names`，把 `_names(` 全部换成
`field_names(`。`RobotProfile.supports` 里的
`{item.name for item in fields(self.capabilities)}` 换成 `set(field_names(self.capabilities))`。
随后 `site_config.py`、`task_config.py`、`robot_profile.py` 的 `from dataclasses import fields`
都不再需要，一并删除（Task 13 的守卫会确认没有漏）。

- [x] **Step 2: 确认是绿的**：`colcon test --packages-select big_ros2_core big_ros2_bringup`
- [x] **Step 3: 确认仓库里不再有 `_names(`**：`grep -rn '_names(' src/big_ros2_core` 无输出
- [x] **Step 4: Commit** `refactor(core): dataclass 字段名函数三份合一`

---

### Task 15: 入口脚本的流程级测试（替身驱动真实脚本）

13 个脚本此前基本只测 `--help`。这里用替身顶替 `site_cli`（`BIG_ROS2_PYTHON`）、`ros2`、`colcon`、
`pgrep`，跑真实脚本，断言它们**实际**交给了下游什么。预期对现在的代码直接是绿的；哪条红了就按调试
协议单独定位，不放宽断言。

**Files:**
- Create: `src/big_ros2_bringup/test/script_fixture.py`
- Create: `src/big_ros2_bringup/test/test_script_flows.py`

- [x] **Step 1: 写替身与沙箱** `src/big_ros2_bringup/test/script_fixture.py`：

```python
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
```

- [x] **Step 2: 写流程测试** `src/big_ros2_bringup/test/test_script_flows.py`：

```python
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
```

- [x] **Step 3: 全绿**：`cd src/big_ros2_bringup && python3 -m pytest test/test_script_flows.py -q -p no:cacheprovider`

执行时订正（上面的代码块已替换为实际提交的文件）：替身脚本里两条 `case` 分支结尾误写成
`")*)`（应为 `"*)`）；取最后一个参数的 `${*##* }` 在 bash 里是对每个位置参数分别删除、等于没删，
改为 `for key; do :; done`；冒充残留进程的 `sleep 30 <文字>` 在 macOS 上不成立（sleep 不接受多余
参数，bash -c 会把单条命令直接 exec 掉），改为纯 Python 的睡眠进程把文字放进参数；两处日志过滤
误以为行首有空格，改为 `startswith`。
- [x] **Step 4: Commit** `test(bringup): 用替身驱动真实脚本的流程级测试`

---

### Task 16: `00_selftest.sh` 的流程级测试

施工图 §11 点名要有的两条断言：“重新 source setup 时在 `set -u` 下不退出”与“源码树不在时打印
install-only”。此前只有人工验收覆盖。

**Files:**
- Create: `src/big_ros2_bringup/test/test_selftest_script.py`

- [x] **Step 1: 写测试** `src/big_ros2_bringup/test/test_selftest_script.py`：

```python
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
```

- [x] **Step 2: 全绿**
- [x] **Step 3: 反向验证守卫有效**（一次性、不提交）：把脚本拷到 /tmp，把 selftest 里的
  `big_common_source_safe "$BIG_ROS2_WS_ROOT/install/setup.bash"` 换成裸 `source`，确认
  `test_selftest_builds_and_tests_in_a_source_tree_under_nounset` 会红（退出码 1、
  `unbound variable`）。记下输出，写进 migration.md。
- [x] **Step 4: Commit** `test(bringup): selftest 在安装布局与源码树布局下的流程测试`

执行时订正：`validate` 那条断言原来用 `in lines(...)`（整行相等），而 site_cli 的日志行带
`-m big_ros2_core.site_cli ` 前缀，改为按结尾比对；源码树布局的夹具补上安装目录里的入口脚本
（selftest 第 3 步核对的是安装产物）。上面的代码块已替换为实际提交的文件。

---

### Task 17: RViz 配置的通用检查（旧仓库 3 条 RViz 断言的通用版）

旧仓库断言“配置能解析、只引用装得上的显示类型”。迁进框架的通用 site 契约：固定坐标系等于
`profile.frames.map`、显示类型只来自 rviz_default_plugins / nav2_rviz_plugins、名为 `Map` 的地图
显示订阅 `/map`。

**Files:**
- Modify: `src/big_ros2_bringup/test/site_fixture.py`（夹具里的 rviz 从 `Panels: []` 换成最小合法配置）
- Modify: `src/big_ros2_bringup/test/test_site_contract.py`

- [x] **Step 1: 写检查**（追加到 `test_site_contract.py`，并在遍历 site 的循环里、资产检查之后调用；
文件顶部补 `import yaml`）

```python
RVIZ_PLUGIN_PREFIXES = ('rviz_default_plugins/', 'nav2_rviz_plugins/')


def check_rviz_follows_the_profile(path, profile):
    """RViz 配置要能解析、固定坐标系跟 profile、只引用装得上的显示类型、地图显示看 /map。"""
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == profile.frames.map, path
    displays = manager['Displays']
    assert displays, f'{path} 没有任何显示项'
    for display in displays:
        assert display['Class'].startswith(RVIZ_PLUGIN_PREFIXES), (path, display['Class'])
    map_displays = [display for display in displays
                    if display['Class'] == 'rviz_default_plugins/Map'
                    and display.get('Name') == 'Map']
    assert map_displays, f'{path} 没有名为 Map 的地图显示'
    assert all(display['Topic']['Value'] == '/map' for display in map_displays), path
```

```python
        for key in ('mapping', 'patrol'):
            rviz = getattr(site.rviz, key)
            if rviz is not None:
                check_rviz_follows_the_profile(rviz, site.profile)
```

- [x] **Step 2: 确认夹具那条先红**（`Panels: []` 解析不出 `Visualization Manager`），再把
  `site_fixture.write_generic_site` 的 rviz 部分换成：

```python
RVIZ_VIEW = {
    'Visualization Manager': {
        'Global Options': {'Fixed Frame': 'map'},
        'Displays': [{
            'Name': 'Map', 'Class': 'rviz_default_plugins/Map',
            'Topic': {'Value': '/map'},
        }],
    },
}
```

```python
    if with_rviz:
        for name in ('mapping', 'patrol'):
            write_yaml(site_dir / 'rviz' / f'{name}.rviz', RVIZ_VIEW)
        site['rviz'] = {
            'mapping': 'rviz/mapping.rviz', 'patrol': 'rviz/patrol.rviz',
        }
```

- [x] **Step 3: 全绿**，且现有 site（`go2_factory_20x15` 的两份 rviz）也通过这条检查（0 skipped）

执行时补充：site 契约测试里原有两条用夹具的测试都是 `with_rviz=False`，新检查在没装 site 的机器上
根本不会被测到。另加两条用夹具的测试：合法的最小配置通过；把 patrol.rviz 的 Fixed Frame 改成
`odom` 后被拒（`match='patrol.rviz'`）。这两条在夹具还是 `Panels: []` 时红（KeyError）。
- [x] **Step 4: Commit** `test(bringup): site 契约测试检查 RViz 配置`

---

### Task 18: 订正施工图、记台账

**Files:**
- Modify: `docs/index.md`
- Modify: `docs/migration.md`

- [x] **Step 1: `docs/index.md` 逐处订正**

| 位置 | 改动 |
|---|---|
| §3 包清单表（L124-134） | mapping 加 `python3-yaml`、`launch`、`ament_index_python`；navigation 删 `launch_ros`；patrol 的依赖改为 `big_ros2_core`、`big_ros2_ros`、`big_ros2_payload`、`rclpy`、`std_msgs`，另注“测试依赖 geometry_msgs / nav2_msgs / nav_msgs / sensor_msgs / tf2_ros / python3-yaml”；bringup 加 `nav2_map_server`、`python3-pytest`；tools 加 `big_ros2_ros`；ros 的“内容”加 `cmd_vel.py`、`odom_snapshot.py` |
| §3 表后说明 | 加一段：`package.xml` 与真实 import 的一致性由 `big_ros2_bringup/test/test_source_contract.py` 守住 |
| §4.1 文件清单（L166-178） | 补 `errors.py`、`_validation.py`、`timestamps.py`；`paths.py` 行去掉 `ResolvedSite` |
| §4.2 `ResolvedSite` 字段（L248） | 末尾加 `measurement_values`（第二级校验时解析并校验过的测量数据，`dict | None`） |
| §4.3 适配包契约 | 加一句：bringup 的 `adapter_arguments()` 按 `spec.standard_args` 决定传哪些标准参数，`z_pose` 一律用适配器默认值 |
| §5 `BatteryProvider` 协议 | 加 `simulated: bool`（scripted=True，其余 False）；L962 伪代码 `simulated = (… == 'scripted')` 改为 `simulated = battery.simulated` |
| §5 接口约定 | 加一条：点位的 `timestamp` 与充电的 `finished_at` 统一取 `big_ros2_core.timestamps.utc_timestamp()`（UTC ISO）；事件与运行级时间仍用本地时间 |
| §6 文件清单（L614-621） | 加 `cmd_vel.py`、`odom_snapshot.py` |
| §6 检查项表（L642、L648） | “10 s 内可查到”改为“随总体检轮询，直到可查到或超过 `--timeout`” |
| §7.4 `_common.sh` 规则（L849） | 框架自己的可执行文件按安装路径 `lib/<pkg>/<exe>` 或 `python3 -m big_ros2_mapping.<tool>` 匹配；删 `big_patrol_preflight`；加 `map_saver_cli`；注明 `02_run_patrol.sh` 用 `BIG_PATROL_CLIENT_PATTERN` 判断第二个客户端 |
| §7.4 脚本树（L821） | `06_monitor.sh` 行注明 `pose`/`snapshot` 的位姿与速度来自 `python3 -m big_ros2_ros.odom_snapshot` |
| §11 测试清单（L1212-1219） | 各行补齐实际存在的测试文件（含每包的 `test_import.py`）；ros 行把 `test_preflight_cli.py` 改为 `test_preflight.py`；bringup 行列出 `test_script_contract.py`、`test_script_flows.py`、`test_selftest_script.py`、`test_source_contract.py`、`test_mapping_launch.py`、`test_patrol_launch.py` 及它们守住的断言 |
| §12 已知坑 | “cleanup 被 site 校验挡住”一行补“进程模式按安装路径匹配，裸名字会误伤编辑器与测试”；“macOS bash 3.2 中文变量”一行补上这次的两个实例；加一行“`package.xml` 与真实 import 不一致” |

- [x] **Step 2: `docs/migration.md` 追加 “Structure review fixes — 2026-12-20”**：本轮的有意行为变更
  （UTF-8 区域下两条报错路径、残留进程模式收紧、录包 `--topics`、`06_monitor.sh pose` 恢复速度、
  `standard_args` 过滤、`recharge.simulated` 取自 provider、点位 `timestamp` 统一 UTC、
  配置摘要的错误提示）与逐项验证证据（每条先红后绿、全量 `colcon test`、真实 selftest、无界面仿真）。
- [x] **Step 3: 核对文档里不再有 `big_patrol_preflight`、`test_preflight_cli.py`**：
  `grep -nE 'big_patrol_preflight|test_preflight_cli' docs/index.md` 无输出
- [x] **Step 4: Commit** `docs: 施工图订正与结构修复的验证记录`

---

### Task 19: 最终验证与独立评审

- [x] **Step 1: 全量构建与测试**（source ROS + 框架 + 扩展）：
  `colcon build --symlink-install` → 9 packages finished；`colcon test` →
  `colcon test-result --test-result-base build --verbose` 0 errors / 0 failures / 0 skipped。记下总项数。
- [x] **Step 2: 真实 `00_selftest.sh`**（`env -i`，不带 `--no-build`，完整跑构建与测试）→ 退出码 0、“自测通过”。
- [x] **Step 3: 无界面仿真冒烟**（同复核时的做法）：`mapping/01_start.sh --headless --no-rviz` 体检通过，
  运行期间执行 `mapping/06_monitor.sh --site=go2_factory_20x15 pose`，确认真实输出含“位姿”与“速度”；
  `patrol/01_start.sh --headless --no-rviz` 体检通过；两次都用进程组 SIGINT 收尾，退出码 0、零残留。
- [x] **Step 4: UTF-8 区域下的真实报错路径**：`LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8` 下执行
  `mapping/04_drive.sh --site=go2_factory_20x15 auto`（仿真没起）→ 看到 `[FAIL] 仿真/运行环境没在跑`，退出码 1。
- [x] **Step 5: 独立评审**：把本轮 diff 与本计划交给 code-reviewer 子代理做一次不预设结论的评审，
  逐条核实它的发现后再处理。
- [x] **Step 6: 勾选本计划全部复选框，更新记忆。**

---

## 本轮不动（需要另行决定）

- `PatrolEngine` 构造函数的 `site` 参数确实没被使用，但删它是公开签名变更，需用户明确同意。
- 适配包 `config/robots.yaml` 生产代码不读（只有一个测试在读）——可能是进行中的功能。
- 旧仓库约 150KB 的操作文档未迁入；新 `docs/troubleshooting.md` 只有 11 行。
- 适配包与 site 仓库的遗留问题（`setup.py` 的 `rglob`、`gait_anim` 的 Ctrl-C traceback、xacro 失败后
  照常起节点、`preflight` / `scan_health` 继承 `SIG_IGN` 时无法被 SIGINT 打断），两个仓库仍是 0 提交。
- 第二次出现的重复（两份 launch 的辅助函数、两份 selftest / cleanup、`site_cli get` 的预留键、
  写死的 `map_check` 半径与 `route_driver` 增益）按用户“第 2 次容忍重复”的规则维持。

## 自查（写完计划后）

- **覆盖**：复核报告里的“建议修的”4 条 → Task 5/6、Task 7、Task 4/15/16/17；“卫生类”各条 →
  Task 8、2、3、9、10、11、12、13、14；文档错处 → Task 18。`engine.py` 的 `site` 参数单列为“本轮不动”。
- **占位**：无“稍后补”“类似 Task N”。
- **命名一致**：`field_names`、`utc_timestamp`、`measurement_values`、`simulated`、`odom_snapshot`、
  `BIG_PATROL_CLIENT_PATTERN` 在各 Task 中拼写一致。

