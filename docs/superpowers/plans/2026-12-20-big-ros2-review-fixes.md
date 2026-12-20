# big-ros2 审查问题修复 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 修复 2026-12-20 对照 `docs/index.md` 全量审查时实测确认的 6 个问题，每项带回归测试、原子提交。

**Architecture:** 不改分层与依赖方向。安全相关的时间判定集中到 `big_ros2_core.sampler` 一条规则，`big_ros2_ros.topic_sampler` 与 `big_ros2_mapping.route_driver` 共用；launch 入口沿用“配置错误 → 一行原因 → 退出码 1”的 CLI 约定；overrides 只放宽字符串列表。

**Tech Stack:** Python 3.11、ROS 2 Jazzy（rclpy、launch）、pytest、colcon。

**执行方式：** 在 main 上直接修改并提交（按用户工作流，不新建分支）。仓库当前 0 个提交，所以先打一个基线提交，之后每个修复各一个提交，方便单独 revert。

**通用验证命令**（每个 Bash 调用都要重新 source）：

```bash
bash <<'BASH'
source /opt/homebrew/opt/ros2-jazzy/setup.bash 2>/dev/null
source ~/Desktop/big-ros2/install/setup.bash 2>/dev/null
source ~/Desktop/big-ros2-extensions/install/setup.bash 2>/dev/null
cd ~/Desktop/big-ros2
BASH
```

---

### Task 0: 基线提交

**Files:** 无改动。

- [x] **Step 1: 全量验证当前状态**（2026-12-20 实测）

Run（在通用前缀之后）: `colcon build --symlink-install && colcon test && colcon test-result --verbose`
Result: `Summary: 9 packages finished`、`Summary: 409 tests, 0 errors, 0 failures, 2 skipped`（跳过的是需要 site 的两个契约测试）

- [x] **Step 2: 确认提交内容并提交**

`git add -A -- . ':!<本计划文件>`（基线不含计划本身）；提交 188 个文件，只有 `.gitignore`、`docs/`、`sites/README.md`、`src/`（已扫描，无密钥）。提交 `81de6b2`。

---

### Task 1: route_driver 被 Ctrl-C 中断时先发停车指令

**根因（实测）：** `rclpy.init(args=[])` 用默认信号处理，SIGINT 先关 context；`finally` 里的 `publish_stop_repeatedly()` 抛 `RCLError`，`spin_once` 抛的是 `ExternalShutdownException`，`except KeyboardInterrupt` 进不去。

**Files:**
- Modify: `src/big_ros2_mapping/big_ros2_mapping/route_driver.py`（import 与 `main()`）
- Test: `src/big_ros2_mapping/test/test_route_driver.py`
- Docs: `docs/index.md` §7.3 末段、§12 表

- [x] **Step 1: 写失败测试**（追加到 `test_route_driver.py`；新增 import：`signal`、`subprocess`、`sys`、`time`、`nav_msgs.msg.Odometry`、`rclpy`、`SingleThreadedExecutor`）

```python
SIGINT_DRIVER_SCRIPT = """
import signal
import sys
from types import SimpleNamespace
from big_ros2_mapping import route_driver

profile = SimpleNamespace(
    use_sim_time=False,
    frames=SimpleNamespace(base='site_base'),
    topics=SimpleNamespace(odom='/site/odom', cmd_vel='/site/cmd_vel', cmd_vel_type='Twist'),
    motion=SimpleNamespace(max_linear_speed_mps=0.5, max_angular_speed_rps=1.9))
route_driver.load_site_and_profile = lambda ref: SimpleNamespace(profile=profile)
if sys.argv[2] == 'ignored':
    # 等价于从忽略 SIGINT 的父进程启动（非交互 shell 的后台任务就是这种）
    signal.signal(signal.SIGINT, signal.SIG_IGN)
sys.exit(route_driver.main(['--site', 'unused', '--route', sys.argv[1]]))
"""


@pytest.fixture(scope='module')
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def odometry():
    message = Odometry()
    message.header.frame_id = 'odom'
    message.child_frame_id = 'site_base'
    message.pose.pose.orientation.w = 1.0
    return message


@pytest.mark.parametrize('inherited_sigint', ['default', 'ignored'])
def test_main_publishes_stop_and_exits_cleanly_on_sigint(
        tmp_path, ros_context, inherited_sigint):
    route_path = write_route(tmp_path)
    driver = subprocess.Popen(
        [sys.executable, '-c', SIGINT_DRIVER_SCRIPT, str(route_path), inherited_sigint],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        start_new_session=True)
    helper = rclpy.create_node('test_route_driver_helper')
    odom_pub = helper.create_publisher(Odometry, '/site/odom', 10)
    commands = []
    helper.create_subscription(
        Twist, '/site/cmd_vel',
        lambda message: commands.append((message.linear.x, message.angular.z)), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(helper)

    def record_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            odom_pub.publish(odometry())
            executor.spin_once(timeout_sec=0.02)

    try:
        # 持续发里程计直到驱动开始下发速度（启动等待上限是路线里的 odom_timeout=15 s）
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and not any(commands):
            odom_pub.publish(odometry())
            executor.spin_once(timeout_sec=0.02)
        assert any(commands), '驱动没有下发过速度指令'
        record_for(0.3)
        moving = [index for index, command in enumerate(commands) if command != (0.0, 0.0)]
        assert moving
        driver.send_signal(signal.SIGINT)     # 等价于终端里的 Ctrl-C
        record_for(2.0)
        try:
            stdout, stderr = driver.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            driver.kill()
            driver.communicate()
            stdout, stderr = '', '收到 SIGINT 之后驱动还没有退出'
    finally:
        if driver.poll() is None:
            driver.kill()
            driver.communicate()
        executor.remove_node(helper)
        executor.shutdown()
        helper.destroy_node()

    assert commands[moving[-1] + 1:], '中断后没有收到任何停车指令'
    assert all(command == (0.0, 0.0) for command in commands[moving[-1] + 1:])
    assert driver.returncode == 1, stdout + stderr
    assert '用户中断，停车' in stderr         # rclpy 日志走 stderr
    assert 'RCLError' not in stderr and 'Traceback' not in stderr, stderr
    assert stdout == ''
```

- [x] **Step 2: 确认测试失败**（2026-12-20 实测）

Run: `cd src/big_ros2_mapping && python3 -m pytest test/test_route_driver.py -q -p no:cacheprovider -k sigint`
Result: `AssertionError: 中断后没有收到任何停车指令 / assert []`。`ignored` 场景在只关 rclpy 处理时也红（SIGINT 之后还在下发非零指令）。

- [x] **Step 3: 最小实现**

```python
import signal
from rclpy.signals import SignalHandlerOptions
```

`main()` 中：

```python
    # rclpy 的默认信号处理会先关掉 context，finally 里的停车指令就发不出去：
    # 关掉它，让 Ctrl-C 变成普通的 KeyboardInterrupt。
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    # 从忽略 SIGINT 的父进程启动时（非交互 shell 的后台任务、nohup），Python 不会自己装
    # 默认处理；走图工具必须能被 Ctrl-C 停住，所以显式恢复。
    signal.signal(signal.SIGINT, signal.default_int_handler)
```

显式恢复默认 SIGINT 是验证中发现的：只关 rclpy 处理时，继承 `SIG_IGN` 启动的进程会完全忽略 SIGINT（修复前至少还能被打断），属于回退。三种写法在两种启动方式下的实测见 `docs/index.md` §12 新增的那一行。

- [x] **Step 4: 确认通过**：`test_route_driver.py` 26 passed；真实命令行（后台启动、真实 site、假里程计 + `/clock`）退出码 1，日志有 `用户中断，停车`，最后一条行驶指令之后收到 5 条零速，日志里没有 traceback / `RCLError`

- [x] **Step 5: 同步方案文档并提交**

`docs/index.md` §12 在“rclpy 私有上下文”之后新增一行“rclpy 默认信号处理让退出前发不出停车指令”；§7.3 `route_driver` 那段末尾加“行驶中被 Ctrl-C 中断时先发停车指令再退出（退出码 1，表示路线没跑完）。”

Run: `colcon test && colcon test-result --verbose` → 0 failures；`git commit`

---

### Task 2a: 里程计有效期规则 + TopicSampler 快照过期

**根因（实测）：** `TopicSampler` 只存 `(linear, angular)`，没有时间戳；断流 12 秒后 `linear_speed()` 仍返回 0.3，引擎 `motion_stable` 拿旧数据判定停稳。

**Files:**
- Modify: `src/big_ros2_core/big_ros2_core/sampler.py`
- Test: `src/big_ros2_core/test/test_primitives.py`
- Modify: `src/big_ros2_ros/big_ros2_ros/topic_sampler.py`
- Test: `src/big_ros2_ros/test/test_topic_sampler.py`（helper `profile()` 加 `odom_min_rate_hz=10.0`：生产代码开始读这个字段）
- Docs: `docs/index.md` §5 `Sampler` 协议、§4.1、§11、§12

- [x] **Step 1: 写失败测试**

`test_primitives.py`：

```python
def test_odom_stale_after_s_is_at_least_one_second_or_three_periods():
    assert odom_stale_after_s(10.0) == 1.0
    assert odom_stale_after_s(100.0) == 1.0
    assert odom_stale_after_s(2.0) == 1.5
    assert odom_stale_after_s(0.5) == 6.0
```

`test_topic_sampler.py`：

```python
def test_odom_speed_snapshot_expires_without_new_messages(node):
    clock = FakeClock()
    sampler = TopicSampler(node, profile(), clock=clock)
    odom = Odometry()
    odom.twist.twist.linear.x = 0.3
    sampler._on_odom(odom)
    clock.value += 1.0                 # 恰好等于有效期（10 Hz → 1.0 s）仍然有效
    assert sampler.linear_speed() == 0.3 and sampler.angular_speed() == 0.0
    clock.value += 0.01
    assert sampler.linear_speed() is None and sampler.angular_speed() is None
    fresh = Odometry()
    fresh.twist.twist.linear.x = -0.2
    sampler._on_odom(fresh)
    assert sampler.linear_speed() == -0.2
```

- [x] **Step 2: 确认失败**（实测）：core `AttributeError: module 'big_ros2_core.sampler' has no attribute 'odom_stale_after_s'`；sampler 两个新测试 `assert 0.3 is None`

- [x] **Step 3: 最小实现**

`sampler.py`：

```python
# 里程计多久没有新数据就算断流：至少 ODOM_STALE_MIN_S 秒，且不少于 profile 声明最小频率的
# ODOM_STALE_PERIODS 个周期。TopicSampler 的速度快照和 route_driver 的停车判定共用这一条规则。
ODOM_STALE_MIN_S = 1.0
ODOM_STALE_PERIODS = 3.0


def odom_stale_after_s(odom_min_rate_hz: float) -> float:
    return max(ODOM_STALE_MIN_S, ODOM_STALE_PERIODS / float(odom_min_rate_hz))
```

`topic_sampler.py`：

```python
from big_ros2_core.sampler import PoseLookup, odom_stale_after_s
...
        self._battery_timeout_s = profile.sensors.battery_timeout_s
        self._speed_stale_after_s = odom_stale_after_s(profile.sensors.odom_min_rate_hz)
        self._speeds = None              # (linear, angular, 收到时刻)
...
    def _on_odom(self, message):
        twist = message.twist.twist
        with self._lock:
            self._speeds = (twist.linear.x, twist.angular.z, self._clock())

    def _fresh_speeds(self):
        with self._lock:
            if self._speeds is None:
                return None
            linear, angular, received_at = self._speeds
            if self._clock() - received_at > self._speed_stale_after_s:
                return None            # 里程计断流：旧速度不能当成“现在的速度”
            return linear, angular

    def linear_speed(self):
        speeds = self._fresh_speeds()
        return None if speeds is None else speeds[0]

    def angular_speed(self):
        speeds = self._fresh_speeds()
        return None if speeds is None else speeds[1]
```

- [x] **Step 4: 确认通过**：core 147 passed、ros 47 passed、patrol 44 passed；全量 `colcon test` 415 tests, 0 failures, 0 skipped

  另加端到端回归测试 `test_client_integration.py::test_odom_loss_makes_engine_skip_instead_of_trusting_stale_speeds`：真实 `PatrolClient` 在第一段导航结束后停掉假里程计，等到快照确实过期再做条件判定，断言该点以“没有里程计”跳过。临时撤回 `topic_sampler.py` 的改动时该测试失败（`assert 'succeeded' == 'completed_with_skips'`），恢复后通过。

- [x] **Step 5: 同步文档并提交**

§4.1 `sampler.py` 一行、§5 `Sampler` 协议两行加注释并新增一条 `linear_speed()/angular_speed()` 的有效期说明；§11 的 ros、patrol 两行、§12 新增“里程计断流后拿旧数据判定停稳 / 盲开”一行

---

### Task 2b: route_driver 行驶中里程计断流即停车

**根因（实测）：** `odom_timeout` 只在启动阶段生效；断流后位姿冻结，继续下发速度直到 `segment_timeout: 300 s`（实测断流后又下发 71 条）。

**Files:**
- Modify: `src/big_ros2_mapping/big_ros2_mapping/route_driver.py`
- Test: `src/big_ros2_mapping/test/test_route_driver.py`（helper `profile()` 加 `sensors`；Task 1 的脚本 profile 也加 `sensors`）
- Docs: `docs/index.md` §7.3、§12

- [x] **Step 1: 写失败测试**

```python
class FakeClock:
    def __init__(self, value=100.0):
        self.value = value

    def __call__(self):
        return self.value


def make_driver(tmp_path, clock):
    route = route_driver.load_route(write_route(tmp_path), profile())
    return route_driver.RouteDriver(route, profile(), clock=clock)


def test_odom_loss_stops_route_driver_and_fails_the_route(tmp_path, monkeypatch, capfd):
    clock = FakeClock()
    driver = make_driver(tmp_path, clock)
    published = []
    monkeypatch.setattr(
        driver, '_publish', lambda linear, angular: published.append((linear, angular)))
    try:
        driver._on_odom(odometry())
        clock.value += 0.9
        driver._tick()
        assert published[-1] == (0.0, -0.8)      # 第一段是原地转向
        clock.value += 0.2                        # 距最后一帧里程计 1.1 s，超过有效期
        driver._tick()
    finally:
        driver.destroy_node()
    assert published[-1] == (0.0, 0.0)
    assert driver.failed and driver.done
    assert driver.segment_index == 0
    assert '里程计中断' in ''.join(capfd.readouterr())


def test_fresh_odom_keeps_route_driver_running(tmp_path, monkeypatch):
    clock = FakeClock()
    driver = make_driver(tmp_path, clock)
    published = []
    monkeypatch.setattr(
        driver, '_publish', lambda linear, angular: published.append((linear, angular)))
    try:
        for _ in range(50):                       # 5 s，远超有效期，但每 0.1 s 都有新里程计
            clock.value += 0.1
            driver._on_odom(odometry())
            driver._tick()
    finally:
        driver.destroy_node()
    assert not driver.done and not driver.failed
    assert published and all(command == (0.0, -0.8) for command in published)
```

- [x] **Step 2: 确认失败**（实测）：两个新测试都是 `TypeError: RouteDriver.__init__() got an unexpected keyword argument 'clock'`

- [x] **Step 3: 最小实现**

```python
from big_ros2_core.sampler import odom_stale_after_s
...
    def __init__(self, route: dict, profile, clock=None) -> None:
        ...
        self.segments = route['segments']

        # 里程计到达时刻按节点时钟计：仿真时它和定时器是同一个时钟，暂停仿真不会被误判成断流
        self._now = clock or self._node_clock_s
        self._odom_stale_after_s = odom_stale_after_s(profile.sensors.odom_min_rate_hz)
        self._odom_received_at = None
...
    def _node_clock_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_odom(self, msg: Odometry) -> None:
        self.pose = msg.pose.pose
        self._odom_received_at = self._now()
```

`_tick()` 里 `if self.pose is None:` 块之后：

```python
        if self._now() - self._odom_received_at > self._odom_stale_after_s:
            # 里程计断流后位姿是冻结的，接着开就是盲开
            self._finish(
                True, f'里程计中断超过 {self._odom_stale_after_s:g} s，已停车')
            return
```

- [x] **Step 4: 确认通过**：`test_route_driver.py` 28 passed。真实命令行复验（审查时的同一场景：真实 site，假里程计下发 15 条指令后断流）：修复前断流后又下发 71 条 `z=-0.8`、永不停车；修复后有效期内再下发 10 条，断流后 +1.10 s 收到第一条零速，日志 `里程计中断超过 1 s，已停车`，退出码 1

- [x] **Step 5: 同步文档并提交**（§7.3、§11 mapping 行、§12 新增“`route_driver` 里程计断流后盲开”）：§7.3 加“行驶中里程计断流超过 `odom_stale_after_s(profile.sensors.odom_min_rate_hz)`（按节点时钟）立即停车并以 1 退出；`odom_timeout` 仍只管启动等待”；§12 加一行

---

### Task 3: 契约测试接受未建图的冷启动 site

**根因（实测）：** `test_site_contract.py` 无条件断言 `map_yaml.is_file()`，`test_launch_args.py` 要求 `patrol.launch.py --show-args` 成功 → 新 site 上 `00_selftest.sh` 第 2 步报“框架测试失败”。

**Files:**
- Modify: `src/big_ros2_bringup/test/test_site_contract.py`
- Modify: `src/big_ros2_bringup/test/test_launch_args.py`
- Docs: `docs/index.md` §10 验收第 7 项、§11

- [x] **Step 1: 写失败测试**（`test_site_contract.py` 顶部加 `import sys` 与 `import site_fixture`）

```python
def test_unmapped_site_without_task_passes_generic_contract(tmp_path, monkeypatch, capsys):
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=False, with_map=False, with_rviz=False)
    monkeypatch.setenv('BIG_ROS2_SITE', str(site_path))
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: site_fixture.adapter_spec())
    test_found_sites_satisfy_generic_contract(capsys)


def test_mapped_site_still_checks_points_against_map(tmp_path, monkeypatch, capsys):
    site_path = site_fixture.write_generic_site(
        tmp_path, with_task=True, with_map=True, with_rviz=False)
    monkeypatch.setenv('BIG_ROS2_SITE', str(site_path))
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda _: site_fixture.adapter_spec())
    # 夹具里的点位 (1.0, 1.0) 落在 1×1 的地图外：已建图的 site 必须照常判失败
    with pytest.raises(AssertionError, match='点位不可用'):
        test_found_sites_satisfy_generic_contract(capsys)
```

- [x] **Step 2: 确认失败**（实测）：第一个测试 `AssertionError: assert False`（停在 `assert site.map_yaml.is_file()`，与真实复现一致）；第二个直接通过（它只用来证明没有放宽）

- [x] **Step 3: 最小实现**

```python
def test_found_sites_satisfy_generic_contract(capsys):
    sites = find_sites()
    if not sites:
        pytest.skip('site 数据由 site 仓库提供')
    checked = 0
    for site_path in sites:
        try:
            site = load_site_and_profile(site_path)
        except Exception as exc:
            if adapter_missing(exc):
                pytest.skip('适配器未安装，跳过真实 site 契约检查')
            raise
        checked += 1
        assert site.map_yaml.parent == (site.site_dir / 'map').resolve()
        for asset in (site.dock_yaml, site.slam_params, site.world,
                      site.task_yaml, site.measurements, site.auto_route,
                      site.inner_route, site.runtime_env):
            if asset is not None:
                assert Path(asset).is_file(), asset
        # 加载分两级（方案 4.2）：没转正地图、没配 task 的冷启动 site 也必须通过契约检查，
        # 地图与点位相关的断言只在对应数据存在时执行
        if site.task is not None:
            for waypoint in site.waypoints:
                assert waypoint.name
            charging = site.task.charging_point
            if charging is not None:
                assert charging.x == pytest.approx(site.dock.x)
                assert charging.y == pytest.approx(site.dock.y)
                assert charging.yaw == pytest.approx(site.dock.yaw)
        if site.map_yaml.exists():
            assert site.map_yaml.is_file()
            if site.task is not None:
                code = map_check.main(
                    [str(site.map_yaml), '--site', str(site.site_path)])
                output = capsys.readouterr().out
                assert code == 0, output
                assert '所有点位在空闲格' in output
        for route in (site.auto_route, site.inner_route):
            if route is not None:
                parsed = load_route(route, site.profile)
                assert parsed['segments']
    assert checked >= 1
```

`test_launch_args.py`：mapping 与 adapter 两个 `--show-args` 之后加

```python
    if site.task is None or not site.map_yaml.is_file():
        # 冷启动 site（方案 4.2 的第一级）：导航层和巡检层本来就不该能启动
        return
```

（patrol、navigation 的检查挪到这个判断之后。）

- [x] **Step 4: 确认通过**：真实冷启动 site 上 bringup 两个契约测试 4 passed（修复前 2 failed）；现有站点 4 passed；对冷启动 site 跑真实 `mapping/00_selftest.sh`：退出码 0，框架 `419 tests, 0 errors, 0 failures, 0 skipped`、扩展 `265 tests, 0 failures`，打印“自测通过”（修复前停在第 2 步“框架测试失败”）

- [x] **Step 5: 同步文档并提交**：§11 的 `big_ros2_bringup/test` 行加“未转正地图/未配 task 的 site 只检查已有数据，不判失败”与 `test_launch_args.py` 的冷启动行为；§10 验收第 7 项加“`mapping/00_selftest.sh` 在新 site 上同样通过”

---

### Task 4: launch 配置错误只报一行原因并以 1 退出

**根因（实测）：** `mapping.launch.py` / `patrol.launch.py` 在生成描述时裸调加载器，`ros2 launch` 把异常包成 `InvalidLaunchFileError`（还附带 “may have a syntax error”）和 traceback。`navigation.launch.py` 在 `OpaqueFunction` 里加载，launch 自己会报 `[ERROR] [launch]: Caught exception in launch: …` 一行，**不需要改**。

**Files:**
- Modify: `src/big_ros2_bringup/launch/mapping.launch.py`、`patrol.launch.py`
- 不改: `big_ros2_core`（两处各 3 行，按“第 2 次重复先不抽象”的规则内联）
- Test: `test_mapping_launch.py`、`test_patrol_launch.py`、`test_launch_args.py`
- Docs: `docs/index.md` §7.1、§12

- [x] **Step 1: 把两个“明确拒绝”的测试改成期望 `SystemExit`，并加“没选 site”的测试**

```python
def test_missing_site_is_reported_as_one_line_without_traceback(
        tmp_path, monkeypatch, capsys):
    """直接 ros2 launch 时异常会被 launch 包成一段 traceback；配置问题只报一行原因。"""
    monkeypatch.delenv('BIG_ROS2_SITE', raising=False)
    monkeypatch.chdir(tmp_path)
    with pytest.raises(SystemExit) as excinfo:
        load_launch().generate_launch_description()
    assert excinfo.value.code == 1
    err = capsys.readouterr().err
    assert err.startswith(
        '错误: mapping.launch.py 无法启动：必须通过 --site 或 BIG_ROS2_SITE 选择 site')
    assert 'Traceback' not in err
```

capability / task / 地图的拒绝统一改为 `pytest.raises(SystemExit)` + `excinfo.value.code == 1` + stderr 含关键字；两个测试文件里不再用到的 `ConfigError` / `SiteConfigError` import 一并去掉。

- [x] **Step 2: 确认失败**（实测）：4 个测试红，抛的是 `ProfileConfigError` / `SiteConfigError`，`pytest.raises(SystemExit)` 没接住

- [x] **Step 3: 最小实现**（两个文件同形）

```python
import sys
from big_ros2_core.errors import ConfigError
...
def generate_launch_description():
    try:
        site = load_site_and_profile()
        site.profile.require('mapping')
        spec = resolve_adapter(site.profile.runtime.adapter)
    except ConfigError as exc:
        # 这里的异常会被 ros2 launch 包成一段 traceback；配置问题只报一行原因并以 1 退出。
        # 此时还没有任何进程被启动，直接退出不会留下孤儿进程。
        print(f'错误: mapping.launch.py 无法启动：{exc}', file=sys.stderr)
        raise SystemExit(1) from exc
```

`patrol.launch.py` 同形，try 块里是 `require('navigation')`、`require('patrol')`、`require_task()`、`require_map_file()`，报错前缀是 `错误: patrol.launch.py 无法启动：`。

`test_launch_args.py` 的冷启动分支把 `return` 换成真实命令行断言：

```python
    if site.task is None or not site.map_yaml.is_file():
        # 冷启动 site（方案 4.2 的第一级）：巡检层必须拒绝启动，
        # 并且只报一行原因，而不是让 ros2 launch 甩一段 traceback
        rejected = show_args('big_ros2_bringup', 'patrol.launch.py', site.site_path)
        assert rejected.returncode == 1, rejected.stdout + rejected.stderr
        assert 'Traceback' not in rejected.stderr
        assert ('site 未配置 task_config' in rejected.stderr
                or '正式地图不存在' in rejected.stderr)
        return
```

（`show_args` 是从 `run_show_args` 里拆出来的“只跑不判”，后者继续负责断言成功。）

- [x] **Step 4: 确认通过**：两个 launch 测试文件 14 passed；真实命令行——冷启动 site 上 `patrol.launch.py --show-args` 退出码 1、输出一行 `错误: patrol.launch.py 无法启动：site 未配置 task_config：先完成建图并测绘点位`；没选 site 时一行并列出可用 site；现有站点 `--show-args` 照常输出。临时撤回两个 launch 的改动时，`test_launch_args.py` 在冷启动 site 上失败（`assert 'Traceback' not in ...`），恢复后通过

- [x] **Step 5: 同步文档并提交**：§7.1 加一行原因加退出码 1 的说明、`navigation.launch.py` 由 launch 自己报一行；§11 bringup 行、§12 新增“直接 `ros2 launch` 遇到配置问题是一段 traceback”

**执行中纠正的两点：**（1）`navigation.launch.py` 不需要改：它的加载在 `OpaqueFunction` 里，launch 会报一行；实测 overrides 类型不合法时 `ros2 launch` 0.5 s 退出、没有残留进程。（2）单独实验里 `OpaqueFunction` 抛普通异常时，已启动的子进程（`sleep 30`）没有随 launch 退出；抛 `SystemExit` 反而 6 s 内全部退出。所以我最初“普通异常会收掉子进程、`SystemExit` 会留孤儿”的推断是反的，已在 §12 按实测写明。

---

### Task 5: nav2_overrides 允许增减字符串列表、新增键打印警告

**根因（实测）：** 所有列表都按“长度必须一致”校验，plugins / critics / behavior_plugins 增减元素被拒；拼错的键与不存在的参数被静默写进参数文件。

**Files:**
- Modify: `src/big_ros2_navigation/big_ros2_navigation/params.py`
- Test: `src/big_ros2_navigation/test/test_params.py`
- Docs: `docs/index.md` §7.2 第 2 步、§11、§12

- [x] **Step 1: 写失败测试**

```python
def test_merge_lets_string_lists_grow_or_shrink():
    base = {'plugins': ['voxel_layer', 'inflation_layer']}
    grown = merge_overrides(base, {'plugins': ['voxel_layer', 'inflation_layer', 'static_layer']})
    assert grown['plugins'] == ['voxel_layer', 'inflation_layer', 'static_layer']
    assert merge_overrides(base, {'plugins': ['voxel_layer']})['plugins'] == ['voxel_layer']
    assert merge_overrides({'names': []}, {'names': ['a']})['names'] == ['a']
    assert base['plugins'] == ['voxel_layer', 'inflation_layer']
    for replacement in (['voxel_layer', 2], 'voxel_layer'):
        with pytest.raises(ParamsError, match='plugins'):
            merge_overrides(base, {'plugins': replacement})


def test_merge_keeps_numeric_vectors_length_locked():
    base = {'max_velocity': [0.5, 0.0, 2.0]}
    assert merge_overrides(base, {'max_velocity': [0.3, 0.0, 1.0]}) == {
        'max_velocity': [0.3, 0.0, 1.0]}
    for replacement in ([0.3, 0.0], [0.3, 0.0, 1.0, 0.0], [0.3, True, 1.0]):
        with pytest.raises(ParamsError, match='max_velocity'):
            merge_overrides(base, {'max_velocity': replacement})


def test_merge_warns_about_keys_missing_from_template(capsys):
    base = {'node': {'ros__parameters': {'controller_frequency': 20.0}}}
    result = merge_overrides(base, {
        'node': {'ros__parameters': {
            'controller_frequency': 10.0, 'controller_freqency': 30.0}},
        'custom_node': {'ros__parameters': {'enabled': True}},
    })
    assert result['node']['ros__parameters']['controller_frequency'] == 10.0
    assert result['node']['ros__parameters']['controller_freqency'] == 30.0
    assert result['custom_node'] == {'ros__parameters': {'enabled': True}}
    err = capsys.readouterr().err
    assert 'node.ros__parameters.controller_freqency' in err and '警告' in err
    assert 'custom_node' in err
    assert 'controller_frequency' not in err.replace('controller_freqency', '')  # 模板已有的键不告警


def test_merge_does_not_warn_for_keys_present_in_template(capsys):
    merge_overrides({'node': {'ros__parameters': {'rate': 2.0}}},
                    {'node': {'ros__parameters': {'rate': 3}}})
    assert capsys.readouterr().err == ''
```

- [x] **Step 2: 确认失败**（实测）：3 个红——字符串列表增减被 `列表覆盖必须保持原长度` 拒绝、告警测试 stderr 为空；数值向量的守卫测试本来就通过

- [x] **Step 3: 最小实现**

```python
def _merge_value(original, replacement, label):
    if isinstance(original, dict):
        if not isinstance(replacement, dict):
            raise ParamsError(f'{label} 不能把映射覆盖为非映射')
        return merge_overrides(original, replacement, _root_label=label)
    if isinstance(replacement, dict):
        raise ParamsError(f'{label} 不能把非映射覆盖为映射')
    if isinstance(original, list):
        if not isinstance(replacement, list):
            raise ParamsError(f'{label} 列表覆盖必须是列表')
        if original and not all(isinstance(item, str) for item in original):
            # 数值向量（如 max_velocity 的 x/y/yaw 分量）：每个位置含义固定，长度不能变
            if len(original) != len(replacement):
                raise ParamsError(f'{label} 列表覆盖必须保持原长度')
            return [
                _compatible_scalar(old, new, f'{label}[{index}]')
                for index, (old, new) in enumerate(zip(original, replacement))
            ]
        # 插件名、critic 名一类的字符串列表：允许增减元素，整体替换
        if any(not isinstance(item, str) for item in replacement):
            raise ParamsError(f'{label} 列表元素必须是字符串')
        return list(replacement)
    return _compatible_scalar(original, replacement, label)
```

`merge_overrides` 的新键分支：

```python
        if key not in result:
            # 模板外的参数 Nav2 不报错也不生效，拼错的键只有这里能提醒
            print(f'警告: overrides 新增了模板里没有的键 {label}；请确认不是拼错'
                  '（模板外的参数 Nav2 不会报错）', file=sys.stderr)
            result[key] = copy.deepcopy(replacement)
```

- [x] **Step 4: 确认通过**：`test_params.py` 26 passed。用真实 profile 走 `build_params`：插件 2→3、critics 减 1、behavior_plugins 减 1 都接受；`width: 5.0` 与长度不对的 `max_velocity` 仍拒绝；拼错的键在 stderr 打印 `警告: overrides 新增了模板里没有的键 params.controller_server.ros__parameters.controller_freqency；…`

- [x] **Step 5: 同步文档并提交**：§7.2 第 2 步改写列表与新键规则；§11 的 `test_params.py` 行与 §12 “Nav2 参数类型” 行同步

---

### Task 6: 引擎内部异常保留 traceback

**根因（实测）：** `engine.run()` 捕获异常后只记 `类型: 消息`，stderr 与 `records.jsonl` 都没有 traceback。

**Files:**
- Modify: `src/big_ros2_patrol/big_ros2_patrol/engine.py`、`node.py`
- Test: `test_engine.py`、`test_client_integration.py`
- Docs: `docs/index.md` §8 事件表

- [x] **Step 1: 写失败测试**

`test_engine.py`：

```python
def test_internal_error_is_recorded_with_traceback(tmp_path):
    class BrokenNav(FakeNav):
        def go_to(self, *args, **kwargs):
            raise KeyError('waypoint_index')

    engine, reporter = build_engine(tmp_path, make_task([waypoint('pt_01')]), nav=BrokenNav())
    assert engine.run() == 'failed'
    failure = next(e for e in events(reporter) if e['event'] == 'run_failed')
    assert failure['reason'] == "KeyError: 'waypoint_index'"
    assert "raise KeyError('waypoint_index')" in failure['traceback']
```

`test_client_integration.py`：

```python
def test_internal_error_logs_traceback(world, tmp_path, monkeypatch, capfd):
    monkeypatch.setenv('BIG_ROS2_OUTPUT_ROOT', str(tmp_path / 'out'))
    site = load_site_and_profile(copy_site_with_task(
        tmp_path, [('pt_01', 8.5, 2.15, ('capture',))], low_battery=False))
    client = PatrolClient(site)

    def explode():
        raise RuntimeError('boom for traceback test')

    monkeypatch.setattr(client.engine, '_execute', explode)
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        status = client.run_mission()
    finally:
        client.request_stop()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()
    assert status == 'failed'
    failure = next(
        json.loads(line) for line in
        client.reporter.records_path.read_text(encoding='utf-8').splitlines()
        if json.loads(line)['event'] == 'run_failed')
    assert 'RuntimeError: boom for traceback test' in failure['traceback']
    captured = capfd.readouterr()
    assert 'RuntimeError: boom for traceback test' in captured.err + captured.out
```

- [x] **Step 2: 确认失败**（实测）：两个测试都是 `AssertionError: run_failed 没有记录 traceback`

- [x] **Step 3: 最小实现**

`engine.py`：

```python
import traceback
...
        except Exception as exc:  # 引擎边界：异常写进记录并保留 traceback，巡检以 failed 收尾
            self._emit('run_failed', reason=f'{type(exc).__name__}: {exc}',
                       traceback=traceback.format_exc())
            status = 'failed'
```

`node.py` `_sink_event`：

```python
        log = self.get_logger()
        if record.get('traceback'):
            log.error(record['traceback'])
```

- [x] **Step 4: 确认通过**：patrol 包 47 passed（真实 `PatrolClient` 的集成测试用 `capfd` 证实节点日志里有 traceback）

- [x] **Step 5: 同步文档并提交**：§8 事件表的 `run_failed` 行加“由未捕获异常引起时带 `traceback` 字段，客户端日志同时输出完整 traceback”；§11 patrol 行同步

---

### Task 7: 收口验证（2026-12-20，最后一个修复 `aef83cb` 之后）

- [x] `colcon build --symlink-install`：框架 9 个包 0 失败（`00_selftest.sh` 第 2 步，两处工作空间都构建）
- [x] `colcon test`：现有站点、冷启动 site 各 `427 tests, 0 errors, 0 failures, 0 skipped`（基线 409）；把环境里的扩展条目剔掉后，两个依赖真实适配器的契约测试显式 skip（`2 passed, 2 skipped`），bringup 其余 33 passed
- [x] 真实命令行：冷启动 site 上 `patrol.launch.py --show-args` 退出码 1，输出一行 `错误: patrol.launch.py 无法启动：site 未配置 task_config：先完成建图并测绘点位`
- [x] `mapping/00_selftest.sh`：冷启动 site 退出码 0、打印“自测通过”（修复前停在第 2 步“框架测试失败”）；现有站点退出码 0，框架 427 / 扩展 265 / site 34 passed；`patrol/00_selftest.sh --no-build` 在普通环境和 `env -i` 下都“自测通过”
- [x] 无界面仿真（走项目脚本）：`01_start.sh --headless --no-rviz` 体检通过；`04_drive.sh auto` 在真实里程计（约 27.7 Hz）上跑 25 秒到第 4/19 段，没有误报“里程计中断”；SIGINT 后 0.8 秒退出，`/cmd_vel` 收到 5 条零速，`/odom` 实际速度由 0.251 m/s 变为 0.0000 m/s；launch 退出后没有残留进程
- [x] 无界面 2 点巡检（临时 site 副本）：体检通过，`02_run_patrol.sh` 69 秒退出码 0，`succeeded`，2/2 点位成功，两张 640×480 PNG，`condition_failed / capture_failed / pose_failed / run_failed` 均为 0
- [x] 普通安装（不带 `--symlink-install`，装到 `/tmp/big-ros2-plain`，安装树无符号链接、`PYTHONPATH` 不含 `build/`）：框架 427 / 扩展 265 全过；现有站点与冷启动 site 的 install-only 自测都“自测通过”；冷启动 site 上 launch 一行报错、退出码 1
- [x] `docs/migration.md` 追加本次的行为变更、验证证据、对审查结论的更正，以及范围外的观察；提交
