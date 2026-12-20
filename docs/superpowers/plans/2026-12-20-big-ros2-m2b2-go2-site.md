# Go2 Factory Site Migration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Create a standalone `go2_factory_20x15` site repository containing the real 20×15 world, promoted map, routes, task data, and site-specific tests, all loadable through the new core schemas.

**Architecture:** Site files use site-relative paths; only the robot profile and runtime environment use `pkg://big_ros2_go2_adapter`. Site tests import core directly and never import the read-only legacy repository. Formal map data is included, while candidate/backup map outputs remain ignored.

**Tech Stack:** YAML, xacro/SDF, binary PGM, pytest, ROS 2 Jazzy, big_ros2_core, big_ros2_go2_adapter.

---

### Task 1: Standalone repository and failing schema tests

**Files:**
- Create: `/Users/marcuswang/Desktop/big-ros2-sites/.gitignore`
- Create: `/Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/tests/test_site_contract.py`

- [x] **Step 1: Initialize only the `main` branch and ignore generated files**

```bash
git init -b main /Users/marcuswang/Desktop/big-ros2-sites
```

Write `.gitignore` exactly:

```gitignore
__pycache__/
.pytest_cache/
*/map/candidates/
*/map/backup/
```

Do not commit.

- [x] **Step 2: Write the failing real-site contract test**

```python
from pathlib import Path

import yaml

from big_ros2_core.site_config import load_site_and_profile

SITE = Path(__file__).resolve().parents[1]


def test_complete_site_loads_with_installed_go2_adapter():
    site = load_site_and_profile(
        SITE / 'site.yaml', workspace_root='/Users/marcuswang/Desktop/big-ros2')
    assert site.site_name == 'go2_factory_20x15'
    assert site.profile.name == 'go2_sim'
    assert site.profile.runtime.adapter == 'go2_sim'
    assert site.map_yaml == SITE / 'map/map.yaml'
    assert site.map_name == 'map'
    assert site.require_map_file().is_file()
    assert site.world == SITE / 'world/world.sdf.xacro'
    assert site.auto_route == SITE / 'routes/auto.yaml'
    assert site.inner_route == SITE / 'routes/inner.yaml'
    assert site.runtime_pattern == 'gz sim'
    assert site.runtime_env.name == 'runtime.env'
    assert len(site.require_task().waypoints) == 12


def test_cold_start_variant_needs_neither_task_nor_promoted_map(tmp_path):
    cold = tmp_path / 'cold_site'
    (cold / 'world').mkdir(parents=True)
    for name in ('dock.yaml', 'slam_params.yaml'):
        (cold / name).write_bytes((SITE / name).read_bytes())
    (cold / 'world/world.sdf.xacro').write_bytes(
        (SITE / 'world/world.sdf.xacro').read_bytes())
    raw = yaml.safe_load((SITE / 'site.yaml').read_text(encoding='utf-8'))
    del raw['task_config']
    del raw['measurements']
    del raw['auto_route']
    del raw['inner_route']
    del raw['rviz']
    (cold / 'site.yaml').write_text(
        yaml.safe_dump(raw, sort_keys=False), encoding='utf-8')
    site = load_site_and_profile(
        cold / 'site.yaml', workspace_root='/Users/marcuswang/Desktop/big-ros2')
    assert site.task is None
    assert not site.map_yaml.exists()
```

- [x] **Step 3: Run RED with both installed workspaces sourced**

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source /Users/marcuswang/Desktop/big-ros2/install/setup.zsh
source /Users/marcuswang/Desktop/big-ros2-extensions/install/setup.zsh
python3 -m pytest /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/tests/test_site_contract.py -q
```

Expected: FAIL because `site.yaml` does not exist.

### Task 2: World, map, routes, RViz, dock, and SLAM migration

**Files:**
- Create: `go2_factory_20x15/{site.yaml,dock.yaml,slam_params.yaml}`
- Create: `go2_factory_20x15/world/*.xacro`
- Create: `go2_factory_20x15/map/{map.yaml,map.pgm}`
- Create: `go2_factory_20x15/routes/{auto.yaml,inner.yaml}`
- Create: `go2_factory_20x15/rviz/{mapping.rviz,patrol.rviz}`
- Create: migrated `tests/test_world_20x15.py` and `tests/test_world_dock.py`

- [x] **Step 1: Write `site.yaml` with the new strict schema**

```yaml
name: go2_factory_20x15
mode: sim
robot_profile: pkg://big_ros2_go2_adapter/config/go2_sim.yaml
map_yaml: map/map.yaml
dock_yaml: dock.yaml
task_config: task.yaml
measurements: measurements.yaml
world: world/world.sdf.xacro
slam_params: slam_params.yaml
auto_route: routes/auto.yaml
inner_route: routes/inner.yaml
rviz:
  mapping: rviz/mapping.rviz
  patrol: rviz/patrol.rviz
teleop:
  linear_speed: 0.25
  angular_speed: 0.8
  key_timeout: 0.6
  publish_rate: 10.0
adapter_args: {}
runtime_env: pkg://big_ros2_go2_adapter/config/runtime.env
runtime_pattern: gz sim
```

Do not add `nav2_overrides`: inspection found no site-specific legacy Nav2 values beyond generic profile/dock rewrites.

- [x] **Step 2: Copy the verified assets without modifying the old repository**

```bash
cd /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15
mkdir -p world map routes rviz
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/worlds/*.xacro world/
mv world/factory_20x15.sdf.xacro world/world.sdf.xacro
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/maps/factory_20x15.pgm map/map.pgm
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/config/dock.yaml dock.yaml
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/config/slam_params.yaml slam_params.yaml
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/config/route_factory_20x15.yaml routes/auto.yaml
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/config/route_factory_20x15_inner.yaml routes/inner.yaml
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/rviz/mapping.rviz rviz/mapping.rviz
cp /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_patrol/rviz/patrol.rviz rviz/patrol.rviz
```

Write `map/map.yaml` exactly:

```yaml
image: map.pgm
mode: trinary
resolution: 0.050
origin: [-28.066, -10.430, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

- [x] **Step 3: Migrate world tests before running them**

Copy `test_world_20x15.py` and `test_world_dock.py`. Apply these exact substitutions in `test_world_20x15.py`:

```python
from big_ros2_core.dock_pose import load_dock_pose
SITE = Path(__file__).resolve().parents[1]
WORLD = SITE / 'world' / 'world.sdf.xacro'
ROUTES = [SITE / 'routes' / 'auto.yaml', SITE / 'routes' / 'inner.yaml']
DOCK = load_dock_pose(SITE / 'dock.yaml')
SPAWN_POSE = (DOCK.x, DOCK.y, DOCK.yaw)
```

Replace the old `PKG_DIR` world glob with `SITE / 'world'`; retain every physical, symmetry, connectivity, lidar, route-clearance, and timeout assertion. `test_world_dock.py` continues importing fixtures/helpers from `test_world_20x15` without legacy imports.

- [x] **Step 4: Run the world tests**

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source /Users/marcuswang/Desktop/big-ros2/install/setup.zsh
python3 -m pytest /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/tests/test_world_20x15.py /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/tests/test_world_dock.py -q
```

Expected: world tests PASS; the separately observed schema RED remains until `task.yaml` and `measurements.yaml` exist.

### Task 3: Strict task and measurement conversion

**Files:**
- Create: `go2_factory_20x15/task.yaml`
- Create: `go2_factory_20x15/measurements.yaml`
- Create: migrated `tests/test_factory_points.py`

- [x] **Step 1: Convert the old configuration using a one-shot, deterministic migration command**

Run from outside both repositories:

```bash
python3 - <<'PY'
from pathlib import Path
import yaml
old = yaml.safe_load(Path('/Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_patrol/config/go2_factory_20x15.yaml').read_text())
out = Path('/Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15')
capture = {
    'settle_timeout_s': old['capture']['settle_timeout_s'],
    'image_timeout_s': old['capture']['image_timeout_s'],
    'stable_linear_speed_mps': old['capture']['stable_linear_speed_mps'],
    'stable_angular_speed_rps': old['capture']['stable_angular_speed_rps'],
    'conditions': ['motion_stable', 'image_fresh', 'illumination_range'],
    'illumination_min': old['capture']['illumination_min_lux'],
    'illumination_max': old['capture']['illumination_max_lux'],
    'exposure_gain_min': old['capture']['exposure_gain_min'],
    'exposure_gain_max': old['capture']['exposure_gain_max'],
    'exposure_gain_step': old['capture']['exposure_gain_step'],
}
def pose(item):
    return {'x': item['x'], 'y': item['y'], 'yaw': item['yaw']}
task = {
    'name': 'go2_factory_20x15_patrol',
    'frame_id': old['frame_id'],
    'waypoints': [{
        'name': item['name'], 'device': item['device'], 'pose': pose(item),
        'actions': ['check_conditions', 'capture'],
    } for item in old['waypoints']],
    'charging_point': {
        'name': old['charging_point']['name'], 'pose': pose(old['charging_point']),
    },
    'policy': {
        'retry': old['retry'], 'capture': capture, 'charging': old['charging'],
        'low_battery': old['low_battery'],
    },
}
ranges = {
    'temperature_c': {'min': 30.0, 'max': 55.0, 'digits': 2},
    'vibration_mm_s': {'min': 1.0, 'max': 5.0, 'digits': 3},
    'pressure_mpa': {'min': 0.45, 'max': 0.65, 'digits': 3},
}
measurements = {
    item['name']: {'illumination_lux': item['simulated_light_lux'], 'ranges': ranges}
    for item in old['waypoints']
}
for name, value in (('task.yaml', task), ('measurements.yaml', measurements)):
    (out / name).write_text(yaml.safe_dump(value, sort_keys=False, allow_unicode=True), encoding='utf-8')
PY
```

The three ranges are the actual legacy `SIMULATED_MEASUREMENT_RANGES`; illumination values are the old per-waypoint `simulated_light_lux`. Do not use fabricated example measurements.

- [x] **Step 2: Migrate point tests to core and the standalone site**

Use `SITE = Path(__file__).resolve().parents[1]`, `load_task_config(SITE / 'task.yaml')`, `load_dock_pose(SITE / 'dock.yaml')`, and `MAP_YAML = SITE / 'map/map.yaml'`. Replace old flat policy access with `config.policy.low_battery` and dock dictionary access with `dock.x/y/yaw`. Preserve all 12-point/six-device, loop-order, randomized-pattern, charging-pose, and low-battery assertions.

Copy the old `read_pgm` parser into this test file and define `FREE_MIN = 250` and `OCCUPIED_MAX = 50`; this avoids importing old `tools/map_check.py`. Replace `map_check.read_pgm` with `read_pgm`, `map_check.OCCUPIED_MAX` with `OCCUPIED_MAX`, and `map_check.FREE_MIN` with `FREE_MIN`. The promoted map is now part of the site, so remove `needs_map` and always run the map-clearance test.

- [x] **Step 3: Run all site tests GREEN**

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source /Users/marcuswang/Desktop/big-ros2/install/setup.zsh
source /Users/marcuswang/Desktop/big-ros2-extensions/install/setup.zsh
python3 -m pytest /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/tests -q
```

Expected: all tests PASS with zero skips, including real xacro/SDF and PGM map checks.

### Task 4: CLI verification and ledger

**Files:**
- Modify: `/Users/marcuswang/Desktop/big-ros2/docs/migration.md`
- Modify: this plan's checkboxes

- [x] **Step 1: Validate both mapping and patrol levels through the actual CLI**

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
source /Users/marcuswang/Desktop/big-ros2/install/setup.zsh
source /Users/marcuswang/Desktop/big-ros2-extensions/install/setup.zsh
python3 -m big_ros2_core.site_cli validate --site /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/site.yaml --workspace-root /Users/marcuswang/Desktop/big-ros2 --need mapping
python3 -m big_ros2_core.site_cli validate --site /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/site.yaml --workspace-root /Users/marcuswang/Desktop/big-ros2 --need patrol
```

Expected: both commands exit 0.

Add the intentionally ignored id-discovery symlink and verify it plus bootstrap:

```bash
ln -s ../../big-ros2-sites/go2_factory_20x15 /Users/marcuswang/Desktop/big-ros2/sites/go2_factory_20x15
python3 -m big_ros2_core.site_cli validate --site go2_factory_20x15 --workspace-root /Users/marcuswang/Desktop/big-ros2 --need patrol
python3 -m big_ros2_core.site_cli bootstrap --site go2_factory_20x15 --workspace-root /Users/marcuswang/Desktop/big-ros2 --format shell
```

Expected: validation exits 0 and bootstrap prints the absolute external site path, adapter runtime.env, and `gz sim` pattern.

- [x] **Step 2: Verify provenance, binary identity, and repository isolation**

```bash
shasum -a 256 /Users/marcuswang/Desktop/ros2-demo/src/ros2_demo_go2_mapping/maps/factory_20x15.pgm /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15/map/map.pgm
rg -n 'ros2_demo|ros2-demo' /Users/marcuswang/Desktop/big-ros2-sites/go2_factory_20x15 || true
git -C /Users/marcuswang/Desktop/ros2-demo status --short
```

Expected: PGM hashes match, site production files/tests have no legacy import or path dependency, and the old repository has no migration-made changes. Comments describing the old migration source may be removed rather than retained.

- [x] **Step 3: Append actual commands/results to `migration.md`, mark this plan complete, and make no commit**

Record test counts and both validation exit results. Do not claim runtime mapping/Nav2/patrol acceptance; those belong to subsequent launch, driver, and engine milestones.
