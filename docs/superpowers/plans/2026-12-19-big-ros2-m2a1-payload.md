# big_ros2_payload Providers Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Implement every M2a payload provider behind `build_payload(profile, site, task, sampler)` without ROS imports.

**Architecture:** Pure Python modules consume the immutable core configuration and `Sampler` protocol. Camera/TF/PNG failures become `CaptureResult(ok=False)`; measurement data is read from the already validated site path; charging writes the caller-owned target and emits structured events.

**Tech Stack:** Python 3.11, dataclasses, Protocol, pathlib, hashlib/random, standard-library PNG, pytest.

---

### Task 1: Conditions and image I/O

**Files:**
- Create: `src/big_ros2_payload/big_ros2_payload/conditions.py`
- Create: `src/big_ros2_payload/big_ros2_payload/image_io.py`
- Create: `src/big_ros2_payload/test/test_conditions.py`
- Create: `src/big_ros2_payload/test/test_image_io.py`

- [x] **Step 1: Write failing condition tests** covering default healthy conditions, every enabled condition in fixed order, disabled conditions not requiring data, `illumination_lux=None`, gain stepping/bounds/zero lux, and boundary speeds. Tests import `CapturePolicy` from core and `ConditionSample`, `ConditionResult`, `evaluate_conditions`, `next_exposure_gain` from payload.

```python
def test_disabled_conditions_do_not_require_samples():
    policy = CapturePolicy(conditions=('motion_stable',))
    result = evaluate_conditions(ConditionSample(0.0, 0.0, False, None), policy)
    assert result.ok and result.effective_lux is None


def test_missing_illumination_fails_only_when_enabled():
    sample = ConditionSample(0.0, 0.0, True, None)
    assert evaluate_conditions(sample, CapturePolicy()).reason == '缺少光照测量'
```

- [x] **Step 2: Write failing image tests** for rgb8/bgr8/rgba8/bgra8/mono8, row padding, gain clipping, invalid encoding/gain/size/data, PNG CRC/IHDR/scanlines, and atomic temporary-file cleanup. Use a duck-typed image, never ROS messages.

- [x] **Step 3: Run RED** with `PYTHONPATH=src/big_ros2_core:src/big_ros2_payload python3 -m pytest src/big_ros2_payload/test/test_conditions.py src/big_ros2_payload/test/test_image_io.py -q -p no:cacheprovider`; expect module-not-found failures.

- [x] **Step 4: Implement minimal modules**. `conditions.py` defines the two dataclasses and gain/result functions, using `CapturePolicy` field names `illumination_min/max`. Only configured conditions are checked. `image_io.py` implements `ImageDataError`, `encode_png`, `image_to_rgb`, and `save_image_png` with `Path.replace` cleanup.

- [x] **Step 5: Run GREEN** using the Step 3 command; expect all tests to pass.

### Task 2: Measurement providers

**Files:**
- Create: `src/big_ros2_payload/big_ros2_payload/measurements.py`
- Create: `src/big_ros2_payload/test/test_measurements.py`

- [x] **Step 1: Write failing tests** with a fixture dictionary independent of real sites. Assert table lookup returns raw fields and report fields omit `illumination_lux`; synthetic uses seed `f'{run_id}:{waypoint.name}'`, generates `round(uniform(min,max),digits)`, adds `simulated: True`, and omits `ranges`/`illumination_lux`; missing waypoints return `{}`; none returns empty results.

```python
def test_synthetic_is_deterministic_and_filters_internal_fields():
    provider = SyntheticMeasurements(DATA)
    first = provider.report_fields(WP, 'run-7')
    assert first == provider.report_fields(WP, 'run-7')
    assert first['simulated'] is True
    assert 'ranges' not in first and 'illumination_lux' not in first
```

- [x] **Step 2: Run RED** with the two source roots on `PYTHONPATH`; expect `ModuleNotFoundError`.

- [x] **Step 3: Implement** `MeasurementProvider` Protocol, `TableMeasurements`, `SyntheticMeasurements`, and `NoMeasurements`. Return copies so callers cannot mutate site configuration.

- [x] **Step 4: Run GREEN** for `test_measurements.py` and rerun Task 1 tests.

### Task 3: Capture providers

**Files:**
- Create: `src/big_ros2_payload/big_ros2_payload/capture.py`
- Create: `src/big_ros2_payload/test/test_capture.py`

- [x] **Step 1: Write failing tests** using `FakeSampler`, real core `RobotProfile`/task fixtures or focused `SimpleNamespace` values. Cover successful relative photo path/PNG/actual pose/timestamp, no/stale image, TF failure, unsupported encoding, exceptions becoming `CaptureResult`, none provider's `supports_capture=False`, and condition sampling with missing illumination via `.get()`.

```python
def test_stale_image_is_never_saved(tmp_path):
    sampler = FakeSampler(image=image(), age=6.0)
    result = camera_provider().capture(WP, 1.0, sampler, {}, tmp_path)
    assert not result.ok and result.error == '拍照时没有新鲜相机图像'
    assert not (tmp_path / 'images' / 'p1.png').exists()
```

- [x] **Step 2: Run RED**; expect missing `capture` module.

- [x] **Step 3: Implement** `CaptureResult` in `conditions.py`, `CaptureProvider` Protocol, `CameraCapture`, and `NoCapture`. Both use sampler speeds, `image_fresh(image_timeout_s)`, optional illumination, and gain. Camera capture accepts only age `<= image_timeout_s`, queries `lookup_pose(map,base)`, writes `<run_dir>/images/<waypoint.name>.png`, and returns UTC ISO timestamp. All expected runtime failures return an error result.

- [x] **Step 4: Run GREEN** for capture plus all existing payload tests.

### Task 4: Battery and charging providers

**Files:**
- Create: `src/big_ros2_payload/big_ros2_payload/battery.py`
- Create: `src/big_ros2_payload/big_ros2_payload/charging.py`
- Create: `src/big_ros2_payload/test/test_battery.py`
- Create: `src/big_ros2_payload/test/test_charging.py`

- [x] **Step 1: Write failing battery tests** for scripted trigger/non-trigger/no-low-battery, topic sampler valid/None (including a fake sampler expiring by configured timeout), and none provider.

- [x] **Step 2: Write failing charging tests** for timed five-step target/events/reason/finished timestamp, interruption, and manual returning `manual` without touching target or emitting events. Use event callbacks and interruption polling; do not assert tight wall-clock windows.

- [x] **Step 3: Run RED** for both test files; expect missing modules.

- [x] **Step 4: Implement** battery Protocol/classes and charging Protocol/classes. `TimedCharging.charge(charging_point,duration_s,target,initial_percent,emit,interrupted,reason='')` waits in five interruptible slices, emits `charging_started/progress/complete`, and returns `charged|interrupted`. `ManualCharging` has `simulated=False` and only returns `manual`.

- [x] **Step 5: Run GREEN** for battery/charging plus all payload tests.

### Task 5: Factory, dependency boundary, and colcon verification

**Files:**
- Create: `src/big_ros2_payload/big_ros2_payload/providers.py`
- Create: `src/big_ros2_payload/test/test_providers.py`
- Modify: `docs/migration.md`

- [x] **Step 1: Write failing factory tests** for all valid provider combinations, loading measurements from `site.measurements`, rejecting docking with `PayloadConfigError`, and rejecting incomplete construction inputs explicitly rather than inventing data.

```python
def test_factory_returns_four_selected_providers(site, profile, task, sampler):
    bundle = build_payload(profile, site, task, sampler)
    assert isinstance(bundle.capture, CameraCapture)
    assert isinstance(bundle.measurements, SyntheticMeasurements)
    assert isinstance(bundle.battery, ScriptedBattery)
    assert isinstance(bundle.charging, TimedCharging)
```

- [x] **Step 2: Run RED**; expect missing `providers` module.

- [x] **Step 3: Implement** frozen `PayloadBundle(capture,measurements,battery,charging)` and `build_payload`. The factory selects only validated IDs, calls `load_measurements` only for table/synthetic, and raises `PayloadConfigError` for docking/unexpected IDs. Add a source-boundary test scanning payload production files for `rclpy`, `sensor_msgs`, `geometry_msgs`, and concrete robot/site names.

- [x] **Step 4: Run full source regression** with `PYTHONPATH=src/big_ros2_core:src/big_ros2_payload:src/big_ros2_core/test:src/big_ros2_payload/test python3 -m pytest src/big_ros2_core/test src/big_ros2_payload/test -q -p no:cacheprovider --import-mode=importlib`; expect zero failures. The explicit test paths and importlib mode avoid duplicate non-package `test_import.py` module names while retaining cross-file test helpers.

- [x] **Step 5: Build and test** with `source /opt/homebrew/opt/ros2-jazzy/setup.zsh && colcon build --symlink-install --packages-up-to big_ros2_payload && colcon test --packages-select big_ros2_core big_ros2_payload && colcon test-result --verbose`; expect zero errors/failures/skips.

- [x] **Step 6: Record actual commands/results** in `docs/migration.md`, including test totals and any migration corrections. No commit is created because the user has not requested one.
