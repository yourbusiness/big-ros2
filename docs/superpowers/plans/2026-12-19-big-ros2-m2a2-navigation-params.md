# big_ros2_navigation Parameter Generation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Generate typed, site-specific Jazzy Nav2 YAML from a real upstream-derived template, validated overrides, profile values, and dock pose.

**Architecture:** `params.py` remains ROS-free. It loads the distro template, recursively merges optional overrides with strict type checks, applies leaf and full-path rewrites, and writes a temporary YAML whose lifetime is owned by the later navigation launch.

**Tech Stack:** Python 3.11, PyYAML, pathlib/tempfile, pytest, installed Nav2 1.3.14 reference template.

---

### Task 1: Real Jazzy template and strict override merging

**Files:**
- Create: `src/big_ros2_navigation/config/nav2_params_jazzy.yaml`
- Create: `src/big_ros2_navigation/big_ros2_navigation/params.py`
- Create: `src/big_ros2_navigation/test/test_params.py`

- [x] **Step 1: Write failing template tests** asserting the source fallback loads without ROS, required nodes/keys exist, initial pose keys and all five Jazzy `enable_stamped_cmd_vel` keys exist, and the template contains no concrete robot/site names.

- [x] **Step 2: Write failing merge tests** for recursive dictionary merge, new native YAML keys, float accepting int but not bool, bool/int/string incompatibility, list length and element type checks, scalar-to-dictionary rejection, and input immutability.

```python
def test_merge_preserves_native_types_and_rejects_bool_as_int():
    base = {'node': {'ros__parameters': {'rate': 2.0, 'count': 2}}}
    result = merge_overrides(base, {'node': {'ros__parameters': {'rate': 3}}})
    assert result['node']['ros__parameters']['rate'] == 3.0
    with pytest.raises(ParamsError, match='count'):
        merge_overrides(base, {'node': {'ros__parameters': {'count': True}}})
```

- [x] **Step 3: Run RED** using source roots for core and navigation; expect missing module/template failures.

- [x] **Step 4: Implement** `ParamsError`, `template_path`, `load_template`, and `merge_overrides`. Generate the Jazzy template from the installed Nav2 1.3.14 `nav2_params.yaml`, adding only generic AMCL initial-pose defaults and the five verified stamped velocity switches; do not create a Humble template.

- [x] **Step 5: Run GREEN** for template and merge tests.

### Task 2: Profile and dock rewrite table

**Files:**
- Modify: `src/big_ros2_navigation/big_ros2_navigation/params.py`
- Modify: `src/big_ros2_navigation/test/test_params.py`

- [x] **Step 1: Write failing rewrite tests** with core dataclass values distinct from every template default. Assert all common leaf rewrites, full-path frames/topics, initial pose, smoother x/yaw limits preserving y, five Jazzy stamped flags for both `Twist` and `TwistStamped`, and missing-key/list-length errors.

- [x] **Step 2: Run RED**; expect missing `build_param_rewrites`/`apply_rewrites`.

- [x] **Step 3: Implement** string leaf keys and tuple full-path keys in `build_param_rewrites(profile,dock,params)`. Validate every required key before returning. `apply_rewrites` recursively replaces every matching leaf key (including literal `initial_pose.x`) and sets each exact full path.

- [x] **Step 4: Run GREEN** for all navigation tests.

### Task 3: Complete YAML generation

**Files:**
- Modify: `src/big_ros2_navigation/big_ros2_navigation/params.py`
- Modify: `src/big_ros2_navigation/test/test_params.py`

- [x] **Step 1: Write failing integration tests** for `build_params` with dictionary overrides and `build_params_file` with an override path. Reload output with `yaml.safe_load`; assert numeric/bool/list types, override precedence before profile rewrites, and no silently ignored failure.

- [x] **Step 2: Run RED**; expect missing public functions.

- [x] **Step 3: Implement** `build_params(profile,dock,overrides=None)` and `build_params_file(profile,dock,overrides_path=None)`. Use `yaml.safe_load`, `yaml.safe_dump(sort_keys=False)`, and `NamedTemporaryFile(delete=False)`; return the `Path` and leave deletion to the launch shutdown handler.

- [x] **Step 4: Run GREEN** for navigation, then core+payload+navigation source regression using importlib test collection.

### Task 4: Build and evidence

**Files:**
- Modify: `docs/migration.md`

- [x] **Step 1: Build and test** `colcon build --symlink-install --packages-up-to big_ros2_navigation`, then test core, payload, and navigation and show `colcon test-result --verbose`; require zero errors/failures/skips.

- [x] **Step 2: Verify file size and dependency boundaries**, ensuring every Python production file is below 500 lines and `params.py` imports neither `rclpy` nor ROS message packages.

- [x] **Step 3: Record actual totals and template provenance** in the migration ledger. Do not commit or create a branch.
