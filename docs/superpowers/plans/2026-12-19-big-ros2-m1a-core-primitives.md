# big-ros2 M1a Core Primitives Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Add tested, ROS-independent validation, pose, dock, sampler-protocol, and provider-registry primitives to `big_ros2_core`.

**Architecture:** A small internal validation module centralizes YAML and scalar checks shared by the later profile/task/site loaders. Public modules expose only the data types and functions required by the approved design; no loader has a default robot or site path.

**Tech Stack:** Python 3.11 standard library, PyYAML, pytest.

---

### Task 1: Specify primitive behavior with failing tests

**Files:**
- Create: `src/big_ros2_core/test/test_pose_utils.py`
- Create: `src/big_ros2_core/test/test_dock_pose.py`
- Create: `src/big_ros2_core/test/test_primitives.py`

- [x] **Step 1: Write pose math tests**

```python
import math

from big_ros2_core.pose_utils import quaternion_to_yaw, yaw_to_quaternion


def test_yaw_to_quaternion_uses_planar_rotation():
    assert yaw_to_quaternion(0.0) == (0.0, 0.0, 0.0, 1.0)
    x, y, z, w = yaw_to_quaternion(math.pi / 2)
    assert x == 0.0 and y == 0.0
    assert math.isclose(z, math.sqrt(0.5))
    assert math.isclose(w, math.sqrt(0.5))


def test_quaternion_to_yaw_round_trip():
    for yaw in (-math.pi, -1.2, 0.0, 1.2, math.pi):
        quaternion = yaw_to_quaternion(yaw)
        assert math.isclose(quaternion_to_yaw(quaternion), yaw, abs_tol=1e-9)
```

- [x] **Step 2: Write dock and provider-registry tests**

`test_dock_pose.py`:

```python
import pytest

from big_ros2_core.dock_pose import DockPose, DockPoseError, launch_value, load_dock_pose


def test_load_dock_pose_requires_an_explicit_path_and_returns_floats(tmp_path):
    path = tmp_path / 'dock.yaml'
    path.write_text('x: 1\ny: 2.5\nyaw: -0.5\n', encoding='utf-8')
    assert load_dock_pose(path) == DockPose(x=1.0, y=2.5, yaw=-0.5)


@pytest.mark.parametrize(('text', 'reason'), [
    ('x: 1\n', '缺少键'),
    ('x: true\ny: 0\nyaw: 0\n', '有限数字'),
    ('x: .inf\ny: 0\nyaw: 0\n', '有限数字'),
    ('x: 1\ny: 0\nyaw: 0\nz: 0\n', '未知字段'),
    ('- 1\n', '映射'),
])
def test_bad_dock_file_is_rejected(tmp_path, text, reason):
    path = tmp_path / 'dock.yaml'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(DockPoseError, match=reason):
        load_dock_pose(path)


def test_missing_dock_file_is_an_explicit_error(tmp_path):
    with pytest.raises(DockPoseError, match='读取失败'):
        load_dock_pose(tmp_path / 'missing.yaml')


def test_launch_value_has_stable_decimal_format():
    assert launch_value(9.4) == '9.40'
    assert launch_value(-1.5707963) == '-1.57'
```

`test_primitives.py`:

```python
import pytest

from big_ros2_core.providers import provider_ids, require_provider
from big_ros2_core.sampler import PoseLookup


def test_provider_registry_is_closed_and_kind_specific():
    assert provider_ids('capture') == ('camera_topic', 'none')
    assert provider_ids('measurements') == ('table', 'synthetic', 'none')
    assert provider_ids('battery') == ('scripted', 'battery_topic', 'none')
    assert provider_ids('charging') == ('timed', 'manual', 'docking')
    require_provider('capture', 'none')
    with pytest.raises(ValueError, match='未知 provider'):
        require_provider('capture', 'scripted')
    with pytest.raises(ValueError, match='未知 provider kind'):
        require_provider('unknown', 'none')


def test_pose_lookup_has_a_nullable_pose_and_error():
    assert PoseLookup(pose=None, error='timeout').error == 'timeout'
```

- [x] **Step 3: Run tests and verify imports fail because primitives do not exist**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
PYTHONPATH=src/big_ros2_core python3 -m pytest src/big_ros2_core/test/test_pose_utils.py src/big_ros2_core/test/test_dock_pose.py src/big_ros2_core/test/test_primitives.py -q -p no:cacheprovider
```

Expected: collection FAIL with `ModuleNotFoundError` for the new core modules.

### Task 2: Implement minimal core primitives

**Files:**
- Create: `src/big_ros2_core/big_ros2_core/errors.py`
- Create: `src/big_ros2_core/big_ros2_core/_validation.py`
- Create: `src/big_ros2_core/big_ros2_core/pose_utils.py`
- Create: `src/big_ros2_core/big_ros2_core/dock_pose.py`
- Create: `src/big_ros2_core/big_ros2_core/providers.py`
- Create: `src/big_ros2_core/big_ros2_core/sampler.py`

- [x] **Step 1: Implement shared errors and validation**

`errors.py`:

```python
class ConfigError(ValueError):
    """Base class for actionable framework configuration errors."""
```

`_validation.py`:

```python
import math
from pathlib import Path

import yaml


def read_yaml(path, label):
    path = Path(path).expanduser()
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'{label}读取失败: {path}: {exc}') from exc
    if not isinstance(data, dict):
        raise ValueError(f'{label}顶层必须是映射: {path}')
    return data


def require_mapping(value, label, allowed):
    if not isinstance(value, dict):
        raise ValueError(f'{label} 必须是映射')
    unknown = sorted(str(key) for key in set(value) - set(allowed))
    if unknown:
        raise ValueError(f'{label} 包含未知字段: {", ".join(unknown)}')
    return value


def require_keys(data, label, required):
    missing = [key for key in required if key not in data]
    if missing:
        raise ValueError(f'{label} 缺少键（必填字段）: {", ".join(missing)}')


def require_string(value, label, nonempty=True):
    if not isinstance(value, str):
        raise ValueError(f'{label} 必须是字符串')
    value = value.strip()
    if nonempty and not value:
        raise ValueError(f'{label} 必须是非空字符串')
    return value


def require_bool(value, label):
    if not isinstance(value, bool):
        raise ValueError(f'{label} 必须是 true 或 false')
    return value


def require_number(value, label, minimum=None, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label} 必须是有限数字')
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f'{label} 必须是有限数字')
    if positive and number <= 0:
        raise ValueError(f'{label} 必须大于 0')
    if minimum is not None and number < minimum:
        raise ValueError(f'{label} 不能小于 {minimum:g}')
    return number


def require_int(value, label, minimum=0):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f'{label} 必须是大于等于 {minimum} 的整数')
    return value
```

- [x] **Step 2: Implement pose math and provider registry**

`pose_utils.py`:

```python
import math


def yaw_to_quaternion(yaw):
    half = float(yaw) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(quaternion):
    x, y, z, w = quaternion
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
```

`providers.py`:

```python
_PROVIDER_IDS = {
    'capture': ('camera_topic', 'none'),
    'measurements': ('table', 'synthetic', 'none'),
    'battery': ('scripted', 'battery_topic', 'none'),
    'charging': ('timed', 'manual', 'docking'),
}


def provider_ids(kind):
    try:
        return _PROVIDER_IDS[kind]
    except KeyError as exc:
        raise ValueError(f'未知 provider kind: {kind}') from exc


def require_provider(kind, provider_id):
    if provider_id not in provider_ids(kind):
        raise ValueError(
            f'未知 provider: {kind}={provider_id!r}; 可选: {provider_ids(kind)}')
    return provider_id
```

- [x] **Step 3: Implement dock parsing and sampler protocols**

`dock_pose.py`:

```python
from dataclasses import dataclass

from ._validation import read_yaml, require_keys, require_mapping, require_number


class DockPoseError(ValueError):
    pass


@dataclass(frozen=True)
class DockPose:
    x: float
    y: float
    yaw: float


def load_dock_pose(path):
    try:
        data = read_yaml(path, 'dock.yaml ')
        require_mapping(data, 'dock.yaml', ('x', 'y', 'yaw'))
        require_keys(data, 'dock.yaml', ('x', 'y', 'yaw'))
        return DockPose(**{
            key: require_number(data[key], f'dock.yaml.{key}')
            for key in ('x', 'y', 'yaw')
        })
    except ValueError as exc:
        raise DockPoseError(str(exc)) from exc


def launch_value(value):
    return f'{float(value):.2f}'
```

`sampler.py`:

```python
from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class PoseLookup:
    pose: dict | None
    error: str | None = None


class Sampler(Protocol):
    def linear_speed(self) -> float | None: ...
    def angular_speed(self) -> float | None: ...
    def image_fresh(self, timeout_s: float) -> bool: ...
    def image_age(self) -> float | None: ...
    def latest_image(self): ...
    def battery_percent(self) -> float | None: ...
    def lookup_pose(self, map_frame: str, base_frame: str,
                    timeout_s: float = 3.0) -> PoseLookup: ...
```

- [x] **Step 4: Run primitive tests**

Run the Task 1 pytest command again. Expected: all primitive tests pass.

### Task 3: Run package and workspace regression checks

- [x] **Step 1: Run all core tests from source**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
PYTHONPATH=src/big_ros2_core python3 -m pytest src/big_ros2_core/test -q -p no:cacheprovider
```

Expected: all core tests pass with no ROS runtime sourced.

- [x] **Step 2: Rebuild and test core through colcon**

Run:

```bash
set +u
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd /Users/marcuswang/Desktop/big-ros2
colcon build --symlink-install --packages-select big_ros2_core
source install/setup.zsh
colcon test --packages-select big_ros2_core
colcon test-result --verbose
```

Expected: core builds and all its tests pass; no errors or failures.

- [x] **Step 3: Verify dependency boundaries**

Run:

```bash
cd /Users/marcuswang/Desktop/big-ros2
! rg -n 'rclpy|geometry_msgs|sensor_msgs|go2|rosdog' src/big_ros2_core/big_ros2_core
```

Expected: no matches. Do not commit unless explicitly requested.
