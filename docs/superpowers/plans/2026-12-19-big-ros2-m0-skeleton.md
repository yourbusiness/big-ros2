# big-ros2 M0 Framework Skeleton Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Create a clean, buildable nine-package ROS 2 Python workspace with generic package contracts and no robot/site-specific implementation.

**Architecture:** Use the standard `ros2 pkg create --build-type ament_python` layout under one colcon workspace. Keep all nine packages importable and testable before adding configuration or runtime behavior; later milestones extend these packages without changing their names or build type.

**Tech Stack:** ROS 2 Jazzy, colcon, ament_python/setuptools, Python 3.11, pytest, bash 3.2/zsh.

---

## File map

Each package `src/<pkg>/` contains `package.xml`, `setup.py`, `setup.cfg`, `resource/<pkg>`, `<pkg>/__init__.py`, and `test/`. `big_ros2_navigation` additionally declares empty-glob install mappings for `config/*.yaml` and `launch/*.py`; real files arrive in M2a. `big_ros2_bringup` additionally declares script subdirectory mappings used in M2c.

Root files:

- Create: `.gitignore` — exclude colcon, Python, runtime output, and site links/data.
- Create: `sites/README.md` — explain external site discovery without adding a site.
- Create: `docs/migration.md` — start an evidence-based migration ledger.
- Create: `docs/troubleshooting.md` — start with only verified environment prerequisites.
- Create: `src/big_ros2_bringup/test/test_package_contract.py` — verify the nine-package source contract.
- Create: `src/<pkg>/test/test_import.py` — one import smoke test per package.

No production Python behavior beyond package initializers is in M0. `big_ros2_safety` is intentionally an importable empty capability package.

## Task 1: Initialize the clean framework workspace

**Files:**
- Create: `.gitignore`
- Create: `sites/README.md`
- Create: `docs/migration.md`
- Create: `docs/troubleshooting.md`

- [x] **Step 1: Confirm the target contains no existing source or Git metadata**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
test ! -e .git && test ! -e src && test -f docs/index.md
```

Expected: exit 0. If any check fails, stop and inspect rather than overwriting existing content.

- [x] **Step 2: Initialize main and create only the documented directories**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
git init -b main
mkdir -p src sites bags patrol_results
```

Expected: Git reports an initialized repository on `main`; no branch is created beyond the initial `main`.

- [x] **Step 3: Write root ignore rules**

Write `.gitignore` exactly:

```gitignore
build/
install/
log/
bags/
patrol_results/
__pycache__/
*.pyc
.pytest_cache/
.DS_Store
sites/*
!sites/README.md
```

- [x] **Step 4: Write the site directory contract**

Write `sites/README.md`:

```markdown
# External sites

Site data lives in an independent site repository, by default `../big-ros2-sites/<site_id>`.
To select a site by id, add a symlink here or set `BIG_ROS2_SITES_DIR`.
To select a site at an arbitrary location, set `BIG_ROS2_SITE` to its absolute `site.yaml` path.
Concrete site files and symlinks in this directory are intentionally ignored by Git.
```

- [x] **Step 5: Initialize the migration ledger**

Write `docs/migration.md`:

```markdown
# Migration ledger

Source workspace: `~/Desktop/ros2-demo` (read-only during migration).

## Completed

- M0 design and package scope confirmed on 2026-12-19.

## Intentional scope decisions

- M0–M3 cover the Jazzy/Gazebo simulation closed loop.
- The real-hardware adapter and safety implementation remain in M4.
- Tutorial, TurtleBot3, legacy 60×30, and unused legacy state-machine code are not migrated.

## Verification evidence

Commands and observed results are appended only after they run successfully.
```

- [x] **Step 6: Initialize troubleshooting with verified prerequisites only**

Write `docs/troubleshooting.md`:

```markdown
# Troubleshooting

## Build prerequisites

The verified development host uses Homebrew ROS 2 Jazzy at `/opt/homebrew/opt/ros2-jazzy` and Python 3.11.
Source the ROS setup before package creation or the first build.
When a shell has `set -u` enabled, temporarily disable it while sourcing ROS setup files.

## No sites are installed

This framework does not ship a concrete site. Supply `BIG_ROS2_SITE` or configure `BIG_ROS2_SITES_DIR`.
```

- [x] **Step 7: Verify the workspace root files**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
git status --short
test -f .gitignore && test -f sites/README.md
test -f docs/migration.md && test -f docs/troubleshooting.md
```

Expected: status lists only the new documentation/root files; all four `test` commands exit 0. Do not commit unless the user explicitly requests a commit.

## Task 2: Create the first package and a failing nine-package contract test

**Files:**
- Create: `src/big_ros2_bringup/` via `ros2 pkg create`
- Create: `src/big_ros2_bringup/test/test_package_contract.py`
- Modify: `src/big_ros2_bringup/package.xml`

- [x] **Step 1: Create only big_ros2_bringup**

Run from zsh:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2/src
ros2 pkg create --build-type ament_python --license Apache-2.0 big_ros2_bringup
rm -f big_ros2_bringup/test/test_copyright.py big_ros2_bringup/test/test_flake8.py big_ros2_bringup/test/test_pep257.py
```

Expected: `src/big_ros2_bringup/big_ros2_bringup/__init__.py` exists and `<name>big_ros2_bringup</name>` appears in its manifest.

- [x] **Step 2: Remove generated lint dependencies from the manifest**

In `src/big_ros2_bringup/package.xml`, delete exactly these three lines if present:

```xml
<test_depend>ament_copyright</test_depend>
<test_depend>ament_flake8</test_depend>
<test_depend>ament_pep257</test_depend>
```

Do not remove `<test_depend>python3-pytest</test_depend>`.

- [x] **Step 3: Write the package contract test**

Write `src/big_ros2_bringup/test/test_package_contract.py`:

```python
from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_NAMES = (
    'big_ros2_core',
    'big_ros2_ros',
    'big_ros2_payload',
    'big_ros2_mapping',
    'big_ros2_navigation',
    'big_ros2_patrol',
    'big_ros2_safety',
    'big_ros2_bringup',
    'big_ros2_tools',
)


def test_nine_packages_have_matching_manifest_and_initializer():
    workspace = Path(__file__).resolve().parents[3]
    for name in PACKAGE_NAMES:
        package_dir = workspace / 'src' / name
        manifest = package_dir / 'package.xml'
        initializer = package_dir / name / '__init__.py'
        assert manifest.is_file(), f'missing manifest: {manifest}'
        assert initializer.is_file(), f'missing initializer: {initializer}'
        assert ET.parse(manifest).getroot().findtext('name') == name


def test_generated_style_lint_dependencies_are_not_present():
    workspace = Path(__file__).resolve().parents[3]
    forbidden = {'ament_copyright', 'ament_flake8', 'ament_pep257'}
    for name in PACKAGE_NAMES:
        root = ET.parse(workspace / 'src' / name / 'package.xml').getroot()
        dependencies = {node.text for node in root.findall('test_depend')}
        assert dependencies.isdisjoint(forbidden), name
```

- [x] **Step 4: Run the contract test and confirm the expected failure**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 -m pytest src/big_ros2_bringup/test/test_package_contract.py -q -p no:cacheprovider
```

Expected: FAIL because the other eight manifests do not exist. This confirms the test can detect an incomplete skeleton.

## Task 3: Generate the remaining eight standard packages

**Files:**
- Create: `src/big_ros2_core/`
- Create: `src/big_ros2_ros/`
- Create: `src/big_ros2_payload/`
- Create: `src/big_ros2_mapping/`
- Create: `src/big_ros2_navigation/`
- Create: `src/big_ros2_patrol/`
- Create: `src/big_ros2_safety/`
- Create: `src/big_ros2_tools/`

- [x] **Step 1: Generate each package from the src directory using a pure package name**

Run:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2/src
for package in big_ros2_core big_ros2_ros big_ros2_payload big_ros2_mapping big_ros2_navigation big_ros2_patrol big_ros2_safety big_ros2_tools; do
  ros2 pkg create --build-type ament_python --license Apache-2.0 "$package" || exit 1
  rm -f "$package/test/test_copyright.py" "$package/test/test_flake8.py" "$package/test/test_pep257.py"
done
```

Expected: eight new sibling directories directly under `src/`; no `src/src` nesting.

- [x] **Step 2: Remove generated lint dependencies without changing other manifest content**

Run this standard-library script from the workspace root:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 - <<'PY'
from pathlib import Path

for manifest in Path('src').glob('*/package.xml'):
    text = manifest.read_text(encoding='utf-8')
    for dependency in ('ament_copyright', 'ament_flake8', 'ament_pep257'):
        text = text.replace(f'  <test_depend>{dependency}</test_depend>\n', '')
    manifest.write_text(text, encoding='utf-8')
PY
```

Expected: all nine manifests retain pytest and no longer declare the three generated style lint dependencies.

- [x] **Step 3: Run the package contract test**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 -m pytest src/big_ros2_bringup/test/test_package_contract.py -q -p no:cacheprovider
```

Expected: `2 passed`.

## Task 4: Declare real package dependencies

**Files:**
- Modify: `src/<pkg>/package.xml` for all nine packages

- [x] **Step 1: Add only the M0-visible build/runtime dependency declarations**

For each manifest, insert the listed dependencies immediately before `<test_depend>python3-pytest</test_depend>`, replacing any duplicate generated entry rather than duplicating it:

```text
big_ros2_core:        python3-yaml, ament_index_python
big_ros2_ros:         rclpy, nav2_msgs, nav_msgs, sensor_msgs, std_msgs,
                      geometry_msgs, lifecycle_msgs, rosgraph_msgs, action_msgs,
                      tf2_ros, big_ros2_core
big_ros2_payload:     big_ros2_core
big_ros2_mapping:     big_ros2_core, big_ros2_ros, rclpy, geometry_msgs,
                      nav_msgs, slam_toolbox
big_ros2_navigation:  big_ros2_core, launch, launch_ros, ament_index_python,
                      python3-yaml, nav2_bringup
big_ros2_patrol:      big_ros2_core, big_ros2_ros, big_ros2_payload, rclpy,
                      tf2_ros, nav_msgs, sensor_msgs, std_msgs, geometry_msgs,
                      nav2_msgs, action_msgs
big_ros2_safety:      no additional dependency
big_ros2_bringup:     big_ros2_core, big_ros2_ros, big_ros2_payload,
                      big_ros2_mapping, big_ros2_navigation, big_ros2_patrol,
                      big_ros2_safety, big_ros2_tools, rviz2, launch, launch_ros,
                      ament_index_python
big_ros2_tools:       rclpy, big_ros2_core, geometry_msgs, sensor_msgs
```

Use this deterministic standard-library migration to insert the exact declarations:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 - <<'PY'
from pathlib import Path

dependencies = {
    'big_ros2_core': ['python3-yaml', 'ament_index_python'],
    'big_ros2_ros': ['rclpy', 'nav2_msgs', 'nav_msgs', 'sensor_msgs', 'std_msgs', 'geometry_msgs', 'lifecycle_msgs', 'rosgraph_msgs', 'action_msgs', 'tf2_ros', 'big_ros2_core'],
    'big_ros2_payload': ['big_ros2_core'],
    'big_ros2_mapping': ['big_ros2_core', 'big_ros2_ros', 'rclpy', 'geometry_msgs', 'nav_msgs', 'slam_toolbox'],
    'big_ros2_navigation': ['big_ros2_core', 'launch', 'launch_ros', 'ament_index_python', 'python3-yaml', 'nav2_bringup'],
    'big_ros2_patrol': ['big_ros2_core', 'big_ros2_ros', 'big_ros2_payload', 'rclpy', 'tf2_ros', 'nav_msgs', 'sensor_msgs', 'std_msgs', 'geometry_msgs', 'nav2_msgs', 'action_msgs'],
    'big_ros2_safety': [],
    'big_ros2_bringup': ['big_ros2_core', 'big_ros2_ros', 'big_ros2_payload', 'big_ros2_mapping', 'big_ros2_navigation', 'big_ros2_patrol', 'big_ros2_safety', 'big_ros2_tools', 'rviz2', 'launch', 'launch_ros', 'ament_index_python'],
    'big_ros2_tools': ['rclpy', 'big_ros2_core', 'geometry_msgs', 'sensor_msgs'],
}
for package, names in dependencies.items():
    path = Path('src') / package / 'package.xml'
    text = path.read_text(encoding='utf-8')
    for name in names:
        line = f'  <depend>{name}</depend>\n'
        if line not in text:
            text = text.replace('  <test_depend>python3-pytest</test_depend>\n', line + '  <test_depend>python3-pytest</test_depend>\n')
    path.write_text(text, encoding='utf-8')
PY
```

Expected: each requested dependency occurs once as `<depend>...`; no package depends on itself.

- [x] **Step 2: Verify manifests remain parseable**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 -m pytest src/big_ros2_bringup/test/test_package_contract.py -q -p no:cacheprovider
```

Expected: `2 passed`.

## Task 5: Add installation mappings and import smoke tests

**Files:**
- Modify: `src/big_ros2_navigation/setup.py`
- Modify: `src/big_ros2_bringup/setup.py`
- Create: `src/<pkg>/test/test_import.py` for all nine packages

- [x] **Step 1: Add navigation config/launch data mappings**

In `src/big_ros2_navigation/setup.py`, add `from glob import glob` and add these entries to the `data_files` list after the package resource entry and before the package share entry:

```python
('share/' + package_name + '/config', glob('config/*.yaml')),
('share/' + package_name + '/launch', glob('launch/*.py')),
```

Create the directories without fake configuration content:

```bash
mkdir -p /Users/marcuswang/Desktop/big-ros2/src/big_ros2_navigation/config
mkdir -p /Users/marcuswang/Desktop/big-ros2/src/big_ros2_navigation/launch
```

Expected: empty globs are valid in M0; real template and launch files are tested when introduced in M2a.

- [x] **Step 2: Add bringup launch/script data mappings**

In `src/big_ros2_bringup/setup.py`, add `from glob import glob` and these entries before the package share entry:

```python
('share/' + package_name + '/launch', glob('launch/*.py')),
('share/' + package_name + '/scripts', glob('scripts/*.sh')),
('share/' + package_name + '/scripts/mapping', glob('scripts/mapping/*.sh')),
('share/' + package_name + '/scripts/patrol', glob('scripts/patrol/*.sh')),
```

Create the matching empty directories:

```bash
mkdir -p /Users/marcuswang/Desktop/big-ros2/src/big_ros2_bringup/launch
mkdir -p /Users/marcuswang/Desktop/big-ros2/src/big_ros2_bringup/scripts/mapping
mkdir -p /Users/marcuswang/Desktop/big-ros2/src/big_ros2_bringup/scripts/patrol
```

Expected: setup remains valid with empty globs; no executable or launch placeholder is introduced.

- [x] **Step 3: Add one import test per package**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 - <<'PY'
from pathlib import Path

for package_dir in Path('src').iterdir():
    if not package_dir.is_dir():
        continue
    name = package_dir.name
    test = package_dir / 'test' / 'test_import.py'
    test.write_text(
        'import importlib\n\n\n'
        'def test_package_importable():\n'
        f"    assert importlib.import_module('{name}').__name__ == '{name}'\n",
        encoding='utf-8',
    )
PY
```

Expected: exactly nine `test_import.py` files, each importing only its own package initializer.

- [x] **Step 4: Verify setup syntax before building**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
python3 -m py_compile src/big_ros2_navigation/setup.py src/big_ros2_bringup/setup.py
```

Expected: exit 0 and no output.

## Task 6: Build and test all nine packages

**Files:**
- Modify generated colcon artifacts only: `build/`, `install/`, `log/` (all Git-ignored)

- [x] **Step 1: Build with the documented development layout**

Run:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2
colcon build --symlink-install
```

Expected: `Summary: 9 packages finished`; no failed package.

- [x] **Step 2: Verify ROS package discovery**

Run:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2
source install/setup.zsh
ros2 pkg list | rg '^big_ros2_' | sort
```

Expected output contains exactly:

```text
big_ros2_bringup
big_ros2_core
big_ros2_mapping
big_ros2_navigation
big_ros2_patrol
big_ros2_payload
big_ros2_ros
big_ros2_safety
big_ros2_tools
```

- [x] **Step 3: Run the complete M0 test suite**

Run:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2
source install/setup.zsh
colcon test
colcon test-result --verbose
```

Expected: nine package test jobs succeed, zero failed tests, and each package runs its import test. Bringup additionally runs the two package-contract tests.

- [x] **Step 4: Check abstraction and Git cleanliness rules**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
! rg -n 'go2|go2_factory_20x15|rosdog' src --glob '!**/test/**'
git status --short
```

Expected: the abstraction search prints nothing and exits 1, so `!` turns it into success. Git status contains no `build/`, `install/`, `log/`, `bags/`, or `patrol_results/` entries.

- [x] **Step 5: Append observed M0 evidence to the migration ledger**

Append to `docs/migration.md` only after the preceding commands pass:

```markdown
### M0 skeleton — 2026-12-19

- Nine `ament_python` packages created with matching manifests and import tests.
- `colcon build --symlink-install`: 9 packages finished, 0 failed.
- `colcon test` and `colcon test-result --verbose`: all executed tests passed.
- No concrete adapter/site identifiers occur in framework production sources.
```

If any command fails, do not append this block; record the failing command and output instead, then fix the build before continuing.

- [x] **Step 6: Review M0 without committing**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
git diff --check
git status --short
```

Expected: `git diff --check` exits 0. Leave changes uncommitted unless the user explicitly asks for a commit. M0 is complete only when every verification above has observed passing output.
