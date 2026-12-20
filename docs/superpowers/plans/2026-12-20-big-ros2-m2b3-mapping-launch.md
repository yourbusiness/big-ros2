# Generic Mapping Launch Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Launch any configured site's adapter plus SLAM Toolbox and mapping preflight, including a cold site with neither task nor promoted map.

**Architecture:** `big_ros2_mapping` wraps upstream `online_async_launch.py`; `big_ros2_bringup` resolves the site/adapter and composes adapter, SLAM, preflight, and exit-code-gated RViz. All robot/site values come from core's `ResolvedSite`; adapter arguments are an ordered list so standard arguments win over conflicting `adapter_args`.

**Tech Stack:** ROS 2 Jazzy launch/launch_ros, SLAM Toolbox, Gazebo Harmonic, pytest, big_ros2_core.

---

### Task 1: Generic SLAM launch and installation

**Files:**
- Create: `src/big_ros2_mapping/launch/slam.launch.py`
- Modify: `src/big_ros2_mapping/setup.py`
- Modify: `src/big_ros2_mapping/package.xml`
- Test: `src/big_ros2_mapping/test/test_slam_launch.py`

- [x] **Step 1: Write failing launch tests**

Load `launch/slam.launch.py` with `importlib.util.spec_from_file_location`. Use `LaunchContext` and `normalize_to_list_of_substitutions` to assert exactly two declared arguments: `slam_params_file=''` and `use_sim_time='true'`. Assert the source contains `get_package_share_directory('slam_toolbox')` and `online_async_launch.py`, and does not contain `go2`, `factory_20x15`, or `ros2_demo`.

```python
def test_slam_launch_has_generic_required_parameters():
    module = load_launch()
    defaults = declared_defaults(module.generate_launch_description())
    assert defaults == {'slam_params_file': '', 'use_sim_time': 'true'}
    source = LAUNCH.read_text(encoding='utf-8')
    assert "get_package_share_directory('slam_toolbox')" in source
    assert 'online_async_launch.py' in source
    for forbidden in ('go2', 'factory_20x15', 'ros2_demo'):
        assert forbidden not in source
```

- [x] **Step 2: Run RED**

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
python3 -m pytest src/big_ros2_mapping/test/test_slam_launch.py -q
```

Expected: FAIL because the launch file is absent.

- [x] **Step 3: Implement the complete launch wrapper**

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    slam_dir = get_package_share_directory('slam_toolbox')
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')
    toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, 'launch', 'online_async_launch.py')),
        launch_arguments=[
            ('use_sim_time', use_sim_time),
            ('slam_params_file', slam_params_file),
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        toolbox,
    ])
```

Add `from glob import glob` and `('share/' + package_name + '/launch', glob('launch/*.py'))` to mapping `setup.py`. Add `launch` and `ament_index_python` dependencies to `package.xml`; retain the existing `slam_toolbox` dependency.

- [x] **Step 4: Build and verify GREEN plus installed arguments**

```bash
colcon build --symlink-install --packages-select big_ros2_mapping
source install/setup.zsh
python3 -m pytest src/big_ros2_mapping/test/test_slam_launch.py -q
ros2 launch big_ros2_mapping slam.launch.py --show-args
```

Expected: tests PASS and both declared arguments are listed without requiring `BIG_ROS2_SITE`.

### Task 2: Mapping composition, cold start, and RViz gate

**Files:**
- Create: `src/big_ros2_bringup/launch/mapping.launch.py`
- Test: `src/big_ros2_bringup/test/test_mapping_launch.py`

- [x] **Step 1: Write failing tests against the real site and installed adapter**

Set `BIG_ROS2_SITE` with `monkeypatch` to `/Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/site.yaml`. Test declared defaults: `headless=true`, `use_rviz=true`, `use_sim_time=true`, `check_timeout=90.0`.

Test the top-level helper directly, proving it is also called by `generate_launch_description()`:

```python
from dataclasses import replace
from types import SimpleNamespace
from launch import LaunchContext
from launch.actions import LogInfo
from launch_ros.actions import Node
from big_ros2_core.adapters import resolve_adapter
from big_ros2_core.site_config import load_site_and_profile


def test_standard_adapter_arguments_override_conflicts(monkeypatch):
    monkeypatch.setenv('BIG_ROS2_SITE', str(SITE))
    site = load_site_and_profile()
    site = replace(site, adapter_args={
        'headless': 'false', 'x_pose': '-99', 'world': '/wrong'})
    args = mapping.adapter_arguments(site, resolve_adapter('go2_sim'))
    context = LaunchContext()
    context.launch_configurations.update(headless='true', use_sim_time='true')
    values = [(perform(key, context), perform(value, context)) for key, value in args]
    assert values[-6:] == [
        ('use_sim_time', 'true'), ('x_pose', '9.40'), ('y_pose', '2.15'),
        ('yaw', '0.00'), ('world', str(site.world)), ('headless', 'true')]
    assert values[0] == ('headless', 'false')
    assert ('x_pose', '-99') in values and ('world', '/wrong') in values


def test_rviz_is_gated_by_preflight_exit_code():
    site = SimpleNamespace(rviz=SimpleNamespace(mapping=None))
    failed = SimpleNamespace(returncode=1)
    assert isinstance(mapping.rviz_after_preflight(failed, None, site)[0], LogInfo)
    missing = SimpleNamespace(returncode=0)
    assert isinstance(mapping.rviz_after_preflight(missing, None, site)[0], LogInfo)
```

Add a real cold-site test: copy `dock.yaml`, `slam_params.yaml`, and `world/world.sdf.xacro` into `tmp_path`, remove `task_config/measurements/auto_route/inner_route/rviz` from a loaded copy of `site.yaml`, point `BIG_ROS2_SITE` there, and assert `generate_launch_description()` succeeds even though `map/map.yaml` is absent. Add a capability test with a copied profile whose `capabilities.mapping` is false; assert `ProfileConfigError` during generation.

- [x] **Step 2: Run RED with all workspaces sourced**

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source install/setup.zsh
source ../big-ros2-extensions/install/setup.zsh
python3 -m pytest src/big_ros2_bringup/test/test_mapping_launch.py -q
```

Expected: FAIL because `mapping.launch.py` and its helpers are absent.

- [x] **Step 3: Implement ordered adapter arguments and RViz callback**

```python
def adapter_arguments(site, spec):
    args = list(site.adapter_args.items())
    args.extend([
        ('use_sim_time', LaunchConfiguration('use_sim_time')),
        ('x_pose', launch_value(site.dock.x)),
        ('y_pose', launch_value(site.dock.y)),
        ('yaw', launch_value(site.dock.yaw)),
    ])
    if spec.supports_world:
        args.append(('world', str(site.world)))
    if spec.supports_headless:
        args.append(('headless', LaunchConfiguration('headless')))
    return args


def rviz_after_preflight(event, context, site):
    if event.returncode != 0:
        return [LogInfo(msg='mapping preflight failed; RViz not started')]
    if site.rviz.mapping is None:
        return [LogInfo(msg='site has no mapping RViz file; RViz not started')]
    return [Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', str(site.rviz.mapping)],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_rviz'), "'.lower() == 'true'"])),
    )]
```

- [x] **Step 4: Complete `generate_launch_description()` with real wiring**

At generation time call `site = load_site_and_profile()` and `site.profile.require('mapping')`, then `spec = resolve_adapter(site.profile.runtime.adapter)`. Build the adapter include from `get_package_share_directory(spec.launch_package)/spec.launch_file` and `launch_arguments=adapter_arguments(site, spec)`.

Include `big_ros2_mapping/launch/slam.launch.py` with ordered `slam_params_file=str(site.slam_params)` and `use_sim_time=LaunchConfiguration('use_sim_time')`. Start `big_ros2_ros` executable `preflight` with `--site str(site.site_path) --check-set mapping --timeout LaunchConfiguration('check_timeout')`.

Register `OnProcessExit(target_action=preflight, on_exit=lambda event, context: rviz_after_preflight(event, context, site))`. Declare exactly the four defaults tested in Step 1. Do not add a second site argument, a task requirement, a map requirement, or any adapter/site identifier.

- [x] **Step 5: Run mapping tests GREEN and inspect the real launch**

```bash
python3 -m pytest src/big_ros2_bringup/test/test_mapping_launch.py -q
BIG_ROS2_SITE=go2_factory_20x15 ros2 launch big_ros2_bringup mapping.launch.py --show-args
```

Expected: all mapping tests PASS and the CLI lists the four generic arguments.

### Task 3: Headless simulation acceptance and regression

**Files:**
- Modify: `docs/migration.md`
- Modify: this plan's checkboxes

- [x] **Step 1: Build and run the complete framework regression**

```bash
colcon build --symlink-install --packages-up-to big_ros2_bringup
colcon test
colcon test-result --verbose
```

Expected: build succeeds and every framework test has 0 errors, failures, and skips.

- [x] **Step 2: Check for conflicting processes before launch**

```bash
pgrep -af 'ros2 launch big_ros2_bringup|gz sim' || true
```

If an existing matching session is present, do not kill it; report the conflict instead of starting another instance.

- [x] **Step 3: Launch the real site headlessly and wait for the actual preflight result**

Run a Python subprocess harness after sourcing ROS/framework/extension. Use `start_new_session=True`, redirect combined output to `/tmp/big_ros2_mapping_acceptance.log`, and poll for `mapping 体检通过` or `mapping 体检未通过` for at most 120 seconds. The launch command is exactly:

```bash
BIG_ROS2_SITE=go2_factory_20x15 ros2 launch big_ros2_bringup mapping.launch.py headless:=true use_rviz:=false check_timeout:=90
```

On success print the preflight report. On timeout/failure print the complete log and fail. In `finally`, send SIGINT only to the new process group with `os.killpg(process.pid, signal.SIGINT)`, wait up to 20 seconds, then SIGKILL that same group only if necessary. Do not use broad `pkill`.

- [x] **Step 4: Record actual evidence and limitations**

Append test counts, build result, preflight report, and cleanup result to `docs/migration.md`. Do not claim navigation, route-driving, map-saving, or patrol acceptance; those remain subsequent milestones. Make no branch or commit.
