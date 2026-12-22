# Migration ledger

Source workspace: `~/Desktop/ros2-demo` (read-only during migration).

## Completed

- [x] M0 design and package scope confirmed on 2026-12-19.
- [x] M1 core config, paths, adapters, site loading, and site CLI.
- [x] M2a payload providers, Nav2 params, TopicSampler, preflight, Nav2 client.
- [x] M2b Go2 simulation adapter, standalone Go2 site, mapping/navigation/patrol launches, map tools, route driver.
- [x] M2c patrol engine/node/reporting/monitor/config summary, teleop, generic shell scripts.
- [x] M3 alternate task action variants and second-site zero-code-change checks.
- [ ] M4 real hardware, safety mux, Humble (out of current approved scope).
- [x] M5 wrap-up: migration ledger updated and checklist closed; old repository README intentionally not modified because `~/Desktop/ros2-demo` is kept read-only and untouched per approved migration constraint.
- [x] 2026-12-20 review fixes: the six issues found by the full review against `docs/index.md`, each fixed test-first with its own commit.

## Intentional scope decisions

- M0–M3 cover the Jazzy/Gazebo simulation closed loop.
- The real-hardware adapter and safety implementation remain in M4.
- Tutorial, TurtleBot3, legacy 60×30, and unused legacy state-machine code are not migrated.

## Verification evidence

Commands and observed results are appended only after they run successfully.

### M0 skeleton — 2026-12-19

- Nine `ament_python` packages created with matching manifests and import tests.
- `colcon build --symlink-install`: 9 packages finished, 0 failed.
- `colcon test` and `colcon test-result --verbose`: 11 tests, 0 errors, 0 failures, 0 skipped.
- No concrete adapter/site identifiers occur in framework production sources.

### M1 implementation notes — 2026-12-19

- `pkg://` fallback distinguishes extension install roots from ament/colcon package prefixes. Extension roots support both `<install>/<pkg>/share/<pkg>` (isolated) and `<install>/share/<pkg>` (merged); prefix entries use `<prefix>/share/<pkg>`. The original document described only the latter for every source.
- Core source regression after primitive, profile, task, path, adapter, and site loading: 137 tests passed.
- M1 final source regression after site CLI: 142 tests passed; colcon reported 0 errors, 0 failures, 0 skipped.
- `site_cli` verifies bootstrap without profile/adapter loading, pre-ROS `pkg://` runtime resolution, scalar/path get, mapping/patrol validation levels, and exit code 2 without PyYAML.

### M2a1 payload providers — 2026-12-19

- Added pure-Python condition evaluation, standard-library RGB PNG output, table/synthetic/none measurements, camera/none capture, scripted/topic/none battery, timed/manual charging, and the four-provider `build_payload` factory. No ROS or patrol-engine imports occur in payload production modules.
- Camera capture rejects missing/stale frames, returns TF/encoding/I/O failures as `CaptureResult`, and writes only `images/<waypoint_id>.png`; synthetic measurements use the `run_id:waypoint_id` seed and exclude internal illumination/range configuration from reports.
- Full source regression: `197 passed in 0.80s` (142 existing core + 55 payload tests). Cross-package collection uses `--import-mode=importlib` and both test directories on `PYTHONPATH` because the packages intentionally contain same-named non-package test modules and shared test helpers.
- `colcon build --symlink-install --packages-up-to big_ros2_payload`: core and payload finished successfully.
- `colcon test --packages-select big_ros2_core big_ros2_payload && colcon test-result --verbose`: workspace aggregate `206 tests, 0 errors, 0 failures, 0 skipped`.
- Two RED-to-GREEN iterations exposed invalid test fixtures (ambiguous missing-image sentinel and table data containing synthetic-only ranges); fixtures were corrected without weakening assertions or changing valid production behavior.

### M2a2 Nav2 parameter generation — 2026-12-19

- Added `big_ros2_navigation/config/nav2_params_jazzy.yaml`, generated from the installed Nav2 1.3.14 upstream template at `/opt/homebrew/opt/ros2-jazzy/share/nav2_bringup/params/nav2_params.yaml`. Generic additions are AMCL initial-pose defaults and the five verified Jazzy `enable_stamped_cmd_vel` switches. No Humble template or support claim was added.
- `params.py` implements source/install template lookup, strict recursive override merging, native scalar/list type validation, leaf and exact-path profile/dock rewrites, smoother limit generation, and temporary typed YAML output. It is 219 lines and imports no `rclpy` or ROS message modules.
- Core+payload+navigation source regression: `214 passed in 1.05s`; focused navigation tests: `16 passed in 0.29s`.
- Initial colcon run exposed one incorrect path assertion: the test expected source lookup even when install/share was available. The test now explicitly exercises `source_root` fallback; default install-first behavior remains unchanged.
- Final `colcon test --packages-select big_ros2_navigation && colcon test-result --verbose`: workspace aggregate `222 tests, 0 errors, 0 failures, 0 skipped`.

### M2a3 TopicSampler and pose conversion — 2026-12-19

- Added `waypoint_to_pose_stamped` and ROS-backed `TopicSampler`: odometry/image snapshots, image freshness/age, finite 0–1 battery conversion to 0–100, configured battery expiration, and optional non-empty camera/battery subscriptions.
- TF lookup uses a lock-protected pending request plus `threading.Event`; tests prove the worker does not call the Buffer, the executor timer performs the lookup on its own thread, and TF errors/timeouts return `PoseLookup(pose=None,error=...)`.
- Jazzy source tests: `8 passed in 1.27s`. Commands preserve the ROS-provided `$PYTHONPATH` and prepend source roots; replacing it outright hides installed message modules.
- `colcon build --symlink-install --packages-up-to big_ros2_ros` finished core and ROS packages. `colcon test --packages-select big_ros2_ros && colcon test-result --verbose`: workspace aggregate `230 tests, 0 errors, 0 failures, 0 skipped`.

### M2a4 generic preflight — 2026-12-19

- Added pure `preflight_rules.py` for clock/scan/odom/joints/map/camera/TF/lifecycle/action/cmd_vel/battery checks. `scan_expected_points=0` and `joints_expected_count=0` mean unlimited, map origin must be finite, camera frames must be fresh, and patrol requires an actual matching cmd_vel publisher while mapping permits its absence.
- Added `Preflight` node and `preflight` console entry: mapping/patrol capability gates, patrol-only task/map requirements, optional subscriptions, latched map QoS, asynchronous lifecycle requery, context-bound executor polling, 15-second progress, and 0/1 outcomes. Production files are 339/207 lines; full fake-stack and real simulation acceptance remain later work.
- `TopicSampler` and preflight now share `normalized_battery` validity logic. ROS package source regression: `31 passed in 0.67s`.
- `colcon build --symlink-install --packages-select big_ros2_ros` succeeded. `colcon test --packages-select big_ros2_ros && colcon test-result --verbose`: workspace aggregate `252 tests, 0 errors, 0 failures, 0 skipped`.

### M2a5 Nav2 client and M2a closure — 2026-12-19

- Added `Nav2NavigateToPose` with typed waypoint goals, server readiness, bounded retries, navigation/server timeouts, stop cancellation, late-answer cancellation, error-code reasons, and warning logs for cancellation failures. Focused behavior tests: `9 passed in 0.20s`; ROS package source regression: `40 passed in 1.09s`.
- Final M2a `colcon test` ran all nine framework packages: `261 tests, 0 errors, 0 failures, 0 skipped`; `colcon build --symlink-install --packages-select big_ros2_ros` also succeeded before that run.

### M2b1 Go2 simulation adapter — 2026-12-19

- Created the independent `big-ros2-extensions` workspace and the `big_ros2_go2_adapter` package on `main`, without commits. Registered and resolved the pure `go2_sim` entry point; no concrete site or dock data is read by the adapter launch.
- Migrated the Go2 URDF/xacro, meshes, license and source provenance, gait animation, stand-pose conversion, robot manifest, and bridge configuration from the read-only `ros2-demo`. Package URIs now resolve to `big_ros2_go2_adapter/description/...`; the historical old-package URI remains only in `SOURCE.md` as provenance.
- Added a generic `sim.launch.py`: empty world default, headless/use_sim_time true, zero spawn defaults, adapter-share-parent Gazebo resource path, shared stand-pose robot description, bridge, spawn, server/GUI, and gait wiring. Added the strict `go2_sim.yaml` profile with Twist cmd_vel, camera/synthetic/scripted/timed providers, 360 scan points, 12 joints, the full Jazzy lifecycle list, and mapping/navigation/patrol capabilities.
- Added `runtime.env` with bash/zsh self-path detection, source-layout up-3 and isolated-install up-5 extension-root derivation, ROS → framework → extension setup ordering, explicit missing/failed setup errors, communication overrides, and caller nounset preservation.
- Tests were migrated before production assets and observed RED for missing modules. After migration, real `xacro`, `check_urdf`, and `gz sdf` checks ran. One migrated test path still pointed at `urdf/` and was corrected to `description/`; runtime test fixtures were corrected to enable nounset before source and provide the fake setup log path. No production assertions were weakened.
- Direct extension source regression: `255 passed in 7.11s`; runtime-only regression: `10 passed in 0.26s`. Extension `colcon build --symlink-install` succeeded, followed by `colcon test` and `colcon test-result --verbose`: `265 tests, 0 errors, 0 failures, 0 skipped`, including installed entry-point discovery.
- `ros2 launch big_ros2_go2_adapter sim.launch.py --show-args` succeeded and listed world/headless/use_sim_time/x_pose/y_pose/z_pose/yaw. The installed Homebrew launch plugins emitted three pre-existing `No module named 'nodl'` warnings. A clean bash source of the installed `runtime.env` resolved `RobotAdapterSpec(id='go2_sim', ...)`; Homebrew also reported three missing optional package `local_setup.bash` files without failing setup or discovery.

### M2b2 standalone Go2 factory site — 2026-12-20

- Created `big-ros2-sites` on `main` without commits and migrated `go2_factory_20x15`: five world xacro files, the promoted PGM/map YAML, dock, SLAM parameters, outer/inner routes, and mapping/patrol RViz configurations. Added the ignored `big-ros2/sites/go2_factory_20x15` symlink for id lookup; the absolute external `site.yaml` path also works directly.
- Rewrote `site.yaml` to the strict new schema with site-relative assets and `pkg://big_ros2_go2_adapter` profile/runtime references. No `nav2_overrides.yaml` was created because the legacy Nav2 inspection found no additional site-specific values beyond generic profile/dock rewrites.
- Converted 12 waypoints to nested `pose`/explicit actions and policies to `policy.*`; moved each legacy `simulated_light_lux` to `measurements.yaml:illumination_lux`. Migrated the actual legacy temperature/vibration/pressure ranges with their original digits, not example values. Charging point matches dock `(9.40, 2.15, 0.0)`.
- Site tests are standalone and import only new core APIs. They include all legacy world geometry, symmetry, connectivity, lidar visibility, route, dock, point-order, low-battery, and formal-map clearance assertions; the promoted map is present so no map test skips. A cold-start fixture also proves that a copied site without task or map still loads at the first level.
- Initial schema tests failed RED because the site did not exist. After migration, world tests reported `26 passed`; the complete site suite reported `34 passed in 2.08s`, with zero skips. One plan command initially omitted the framework setup needed for core imports; the command was corrected and the same assertions then ran successfully.
- `site_cli validate --need mapping` and `--need patrol` both printed `校验通过: go2_factory_20x15` for the absolute external site. Id-based patrol validation and bootstrap also succeeded; bootstrap resolved the installed adapter `runtime.env` and `runtime_pattern='gz sim'`.
- Old and migrated PGM SHA-256 values both equal `6ef0cde854f345220f941ec2953e23ec948e0e65a27e5314b734f21e9bb4b811`. No `ros2_demo`/`ros2-demo` dependency remains in the new site. The old repository was not modified; its status still shows the unrelated untracked `docs/shell/`, which was left untouched.
- Real headless simulation, Nav2, route driving, and patrol execution are not claimed by this configuration/asset milestone.

### M2b3 generic mapping launch and headless acceptance — 2026-12-20

- Added the generic `big_ros2_mapping/launch/slam.launch.py` wrapper around upstream SLAM Toolbox `online_async_launch.py` with only `slam_params_file` and `use_sim_time` declared; `big_ros2_mapping` now installs `launch/*.py` and depends on `launch` and `ament_index_python`.
- Added `big_ros2_bringup/launch/mapping.launch.py`: resolves the site and adapter, builds an ordered adapter argument list so standard dock/site/headless values override conflicting `adapter_args`, includes the adapter and generic SLAM launch, runs `big_ros2_ros preflight --check-set mapping`, and starts RViz only after exit code 0 when the site has a mapping RViz file. It requires the `mapping` capability but neither a task nor a promoted map, covering cold sites. No concrete adapter or site identifier is present in the launch file.
- The first real headless launch failed before simulation with `FileNotFoundError` for `share/big_ros2_go2_adapter/sim.launch.py`. Root cause: the installed adapter include path omitted the `launch/` segment. A regression test forcing real launch-source expansion reproduced the exact path, then the single path fix made the mapping tests `7 passed in 0.46s`.
- Framework build `colcon build --symlink-install --packages-up-to big_ros2_bringup` finished all 9 packages. Full framework regression with ROS, framework, and extension workspaces sourced (`colcon test` and `colcon test-result --verbose`) reported `269 tests, 0 errors, 0 failures, 0 skipped`. Without the extension workspace sourced, the `go2_sim` entry point is unavailable and the mapping launch tests fail with `找不到 adapter 'go2_sim'`; this is an environment requirement of the real-site tests, not a weakened assertion.
- Real headless mapping acceptance used the installed Go2 `runtime.env`, `BIG_ROS2_SITE=go2_factory_20x15`, and `ros2 launch big_ros2_bringup mapping.launch.py headless:=true use_rviz:=false check_timeout:=90` in a new process group, polling `/tmp/big_ros2_mapping_acceptance.log` for up to 120 s. Result: `mapping 体检通过（用时 3.4 s）：8 项全部正常` — clock 333.8 Hz, lidar/base_scan 360/360 valid at 10.0 Hz, odometry 27.8 Hz, 12 joints at 27.8 Hz, TF map→base_scan, map 407×303 at 0.05 m/cell, SLAM active, and no `/cmd_vel` publisher (allowed during mapping). Preflight passed all 8 checks.
- Cleanup sent SIGINT only to the new process group; the launch exited with code 0, `gz_server` reported `process has finished cleanly`, and a process check found no leftover simulation/slam/preflight processes. No map saving, navigation, route driving, patrol execution, branch, or commit is claimed or created by this milestone.

### M2b remaining generic launches and mapping tools — 2026-12-20

- Added `big_ros2_navigation/launch/navigation.launch.py`: requires explicit `site`, loads the resolved site, requires a promoted map, builds a typed Nav2 params file with overrides/dock rewrite, passes map/params/use_composition to `nav2_bringup/bringup_launch.py` with `slam:=False` and `use_localization:=True`, and removes the temporary params file on shutdown.
- Added `big_ros2_bringup/launch/patrol.launch.py`: requires `navigation` and `patrol` capabilities plus task and map, includes the site adapter and generic navigation launch, runs patrol preflight, and gates patrol RViz on preflight exit code.
- Added `big_ros2_mapping/map_promote.py` (explicit `--name`, path-component validation for name/candidate stamps), `map_check.py` (`map_yaml` positional + required `--site`; checks all task waypoints and charging point, or prints `未配置点位，跳过点位检查` for cold sites), and `route_driver.py` (required `--site`/`--route`, strict route parsing and profile speed limits, Twist/TwistStamped header and stamp, profile odom/cmd_vel topics and `use_sim_time`).
- Focused new tests for these components passed (`31 passed`); full framework regression after these and M2c additions: `363 tests, 0 errors, 0 failures, 0 skipped` (extension workspace sourced). `grep -rn -E 'go2_sim|go2_factory_20x15|factory_20x15' src/ --exclude-dir=test --exclude-dir=__pycache__` has no matches.

### M2c patrol engine, nodes, scripts, and teleop — 2026-12-20

- Added `big_ros2_patrol` pure engine (`engine.py`) implementing the spec state machine with injected task/profile/site/nav/sampler/providers/reporter/clock/interrupted: default capture flow, `[]` / `[check_conditions]` / `[capture]` action variants, exposure adjustment, `pose_failed` retries, `capture_failed` retries, `battery_unsupported`, midrun low battery progress/recharge/resume, manual charging failure, final return charging, `charge_failed`, `recharge_failed`, `failed`, and `interrupted`.
- Added `reporting.py` (new events/formatting, `photo=null` line handling, `recharge.simulated`/`manual` and charging `simulated` wording, summary `site`/`task` fields), `node.py` (`big_patrol_client` Node wiring `TopicSampler`, `Nav2NavigateToPose`, `build_payload`, `PatrolEngine`, ROS output_dir parameter and default output root, background worker + executor-thread safety, Ctrl-C exit codes), `monitor.py` (`big_patrol_monitor`, site profile frames, new success events), and `config_summary.py` (`big_patrol_config_summary`, site/task/measurements summary via `--site`). Registered all three console scripts.
- Added `big_ros2_tools` `arrow_keys.py` + `teleop_arrow.py` with `teleop_arrow` console script; topics/frames/cmd_vel type/clock from site profile and speeds/timeouts/rate from `site.teleop`; Twist/TwistStamped support.
- Added generic `big_ros2_bringup/scripts/_common.sh` (source-only, direct execution silent exit 0, workspace root detection for source/install layouts, two-stage pre-env `site_cli` bootstrap with site-packages/build/src candidates, runtime_env sourcing with nounset preservation, validation, site_cli get, process matching/cleanup) plus 8 mapping scripts and 6 patrol scripts under `scripts/mapping/` and `scripts/patrol/`; entry scripts scan `--help` before sourcing, extract `--site=`, declare `big_common_need` (`none` for cleanup), and support the specified options. Entry scripts are executable; `_common.sh` is not.
- Verification: focused patrol engine/reporting/monitor/config_summary tests `25 passed`; tools tests `33 passed`; script contract tests `5 passed` (executable bits, clean-env `--help`, silent direct `_common.sh`, cleanup without site, clean-shell bootstrap resolving `go2_factory_20x15`/`big_ros2_go2_adapter`). `big_patrol_config_summary --site go2_factory_20x15` printed the resolved site/task summary. Missing-site `big_patrol_client` smoke exited 1 with `巡检没有启动：找不到 site ...` and created no results.
- Deliberately not run in this compressed pass: long real headless patrol acceptance (Gazebo + 12-point Nav2 mission), full fake-ROS client integration matrix, and M3 alternate task/site switch matrix. Core engine paths and fast contract tests are green; real closed-loop patrol validation and M3 zero-code-change fixtures remain pending.

### M2c fake-ROS integration, M3 switch tests, and shortened real patrol — 2026-12-20

- Added `big_ros2_patrol/test/fake_robot.py` and `test_client_integration.py`: real `PatrolClient` driven over an in-process fake `NavigateToPose` action server and fake odometry/camera/TF, using real `TopicSampler`, `CameraCapture`, `SyntheticMeasurements` and the real engine. Full success path with midrun low-battery progress/recharge/resume passed in `1.06s`: summary `succeeded`, `recharge.status=charged`, `recharge.simulated=True`, 2 PNGs written, `photo_saved` count 2.
- Added M3 zero-code-change checks in the same integration module: alternate task with `actions: []` / `[check_conditions]` / `[capture]` emits `point_visited` / `conditions_passed` / `photo_saved` once each and succeeds; a copied site with local profile `battery=none` + `measurements=none` and no `low_battery` runs successfully without any production code change. Focused integration tests: `3 passed`.
- Shortened real headless patrol acceptance (to avoid the long 12-point run): temporary copied site with only 2 free points near the dock, short charging duration, real Go2 Gazebo + SLAM params replaced by Nav2 launch (`patrol.launch.py` headless, no RViz). Real `patrol 体检通过` was observed, then `big_patrol_client --site <tmp site>` ran in a separate process and exited 0 in about 51 s: both real Nav2 goals succeeded (13.4 s and 14.0 s), both PNG photos saved, simulated low-battery triggered after `pt_01`, return/recharge/resume worked, final status `succeeded` with `{'total': 2, 'succeeded': 2, 'skipped': 0}`, `recharge.status=charged`, `charging.status=charged`. Launch process group received SIGINT and exited 0; no leftover simulation/Nav2/client processes found.
- Final full framework regression after adding integration tests: `366 tests, 0 errors, 0 failures, 0 skipped` (extension workspace sourced).
- Still not executed: full 12-point real patrol acceptance, full M3 battery/charging/pose-failure fake matrix, `00_selftest.sh` complete build+test run, plain install / install-only and new-site cold-start acceptance flows, and M5 wrap-up.

### Final acceptance pass — 2026-12-20

- `install/.../scripts/mapping/00_selftest.sh --site=go2_factory_20x15` full run exited 0: framework build 9 packages, framework tests `366 tests, 0 errors, 0 failures, 0 skipped` at that moment, extension build/tests `265 tests, 0 errors, 0 failures, 0 skipped`, launch/show-args checks, installed executable scripts, site tests `34 passed`, printed `自测通过`.
- `patrol/00_selftest.sh --site=go2_factory_20x15 --no-build` in a minimal environment (`env -i PATH HOME`) exited 0: clean-shell bootstrap to runtime.env, launch/show-args, script executable checks, site tests `34 passed`, `自测通过`.
- Ordinary non-symlink installs built into `/tmp/big-ros2-plain/big-ros2` and `/tmp/big-ros2-plain/big-ros2-extensions` with `colcon build --base-paths ... --build-base ... --install-base ...`; both succeeded. With only those plain installs sourced, share-path `00_selftest.sh --help` and `02_pre_drive_check.sh --help` passed; `00_selftest.sh` with `BIG_ROS2_SITE=<abs site.yaml>` and `BIG_ROS2_SITES_DIR=<sources>` printed `install-only：未找到源码树，跳过构建与测试` and `自测通过`; plain-install `big_patrol_config_summary --site <abs>` printed the resolved site/task summary.
- New-site cold-start acceptance used `/tmp/big_ros2_cold_site` containing only `site.yaml`, `dock.yaml`, `slam_params.yaml`, and `world/` (no task, no map). `mapping/01_start.sh --site=... --headless --no-rviz` reached `mapping 体检通过`; `mapping/05_save_map.sh --site=...` saved a candidate and printed `未配置点位，跳过点位检查`; `--promote` printed `校验通过: cold_site (mapping)` and created `map/map.yaml`; `patrol/02_run_patrol.sh --site=... --skip-precheck` exited 1 with `错误: site 未配置 task_config：先完成建图并测绘点位` and no traceback. Launch process group exited 0 on SIGINT; no leftover simulation processes.
- Added one more engine branch test for manual final charging (`charging_manual_required`, no simulated charging events). Final full regression: `367 tests, 0 errors, 0 failures, 0 skipped`.
- Not repeated in this final pass to avoid duplicate/long verification: the full 12-point real Gazebo patrol run (a shortened 2-point real patrol was verified separately) and exhaustive M3 battery/charging fake permutations beyond the existing engine/payload/provider tests.

### M3 matrix and independent contract tests — 2026-12-20

- Extended `big_ros2_patrol/test/test_engine.py` to 17 tests: trigger waypoint skipped still triggers low-battery recharge and resume; interruption during mid-run charging marks `recharge.status=interrupted`, `recharge.charging.status=interrupted`, keeps `progress.phase=recharging`; unrecoverable low light skips with `condition_failed` ×2 and exposure gain adjustment `1.0 → 4.0`; mid-run recharge return failure stops with `recharge_failed` and `progress.phase=recharging`; `capture=none` with `[check_conditions]` and conditions excluding `image_fresh` succeeds with `conditions_passed` and no `photo_saved`.
- Added independent generic contract tests: `big_ros2_bringup/test/test_site_contract.py` (asset/path/route/charging-point consistency and `map_check` point validation for any configured site; explicit skip when no site data) and `big_ros2_bringup/test/test_launch_args.py` (`mapping.launch.py`, `patrol.launch.py`, `navigation.launch.py`, adapter launch `--show-args` with a real site; explicit skip when site/ROS/adapter unavailable).
- Full framework regression: `374 tests, 0 errors, 0 failures, 0 skipped`.
- Old repository README not modified due the approved read-only migration constraint; no production source references to legacy docs paths or `ros2_demo` remain.

### Strict remaining acceptance closure — 2026-12-20

- Full 12-point real headless patrol passed: real `patrol.launch.py` (headless, no RViz) reached `patrol 体检通过`; `big_patrol_client` ran the real site task to completion in ~3 min 38 s (run dir `/tmp/big_ros2_full_patrol_out/20261220_101631_456097`), exit code 0. Result: `status=succeeded`, counts `{'total': 12, 'succeeded': 12, 'skipped': 0}`, 12 `photo_saved` events, 12 PNG files in `images/`, dark point `machine_nc_left` adjusted exposure `1.0 → 1.5` with effective lux `120.0` and adjustment `['模拟光照不足：80.0 lux']`, simulated low battery triggered after `machine_nc_left` (`recharge.status=charged`, `simulated=True`), one `recharge_succeeded` and one `resume_started`, final charging `charged` (`35% → 100%`, simulated). Launch process group exited 0 on SIGINT; no leftover Gazebo/Nav2/SLAM/patrol processes.
- M3 YAML-only switch selftest: copied site with alternate task (`actions: []` and `[check_conditions]`, two points, run with `00_selftest.sh --no-build --site=...`) exited 0 and printed `自测通过`; no framework source changes.
- Final full framework regression: `374 tests, 0 errors, 0 failures, 0 skipped`.
- M5 ledger updated. Old repository README intentionally left untouched to honor the approved read-only constraint; no production source contains legacy docs path references or `ros2_demo` names. M4 remains out of the current approved scope.

### Review fixes — 2026-12-20

A full review against `docs/index.md` (framework, adapter, site) found six issues. Each was fixed test-first and committed separately on top of the baseline snapshot `81de6b2`; plan and per-task evidence: `docs/superpowers/plans/2026-12-20-big-ros2-review-fixes.md`. `ruff` and `mypy` are not installed on this host, so changed Python files were checked with `py_compile` plus the test suites.

Intentional behavior changes (assertions updated accordingly):

- `route_driver` no longer relies on rclpy's default signal handling. On SIGINT it publishes zero velocity and exits 1. It also restores Python's default SIGINT handler explicitly: a process started with SIGINT ignored (background job of a non-interactive shell, `nohup`) would otherwise ignore SIGINT completely.
- `TopicSampler.linear_speed()` / `angular_speed()` return `None` once the last odometry message is older than `big_ros2_core.sampler.odom_stale_after_s(profile.sensors.odom_min_rate_hz)` (at least 1 s, or three minimum-rate periods); `motion_stable` then fails with “没有里程计”.
- `route_driver` stops and exits 1 when odometry stops arriving while driving (measured on the node clock); `odom_timeout` remains the startup wait only.
- `test_site_contract.py` and `test_launch_args.py` no longer fail for a site without a promoted map or without a task; map and point checks run only when that data exists.
- `mapping.launch.py` and `patrol.launch.py` print one line to stderr and raise `SystemExit(1)` on `ConfigError` instead of letting it escape, which `ros2 launch` wrapped in a traceback. `navigation.launch.py` is unchanged.
- `nav2_overrides.yaml`: string lists (plugins, critics, behavior plugins) may grow or shrink; numeric vectors keep their length; keys missing from the template are still added but print a warning to stderr.
- The `run_failed` record carries a `traceback` field for uncaught engine exceptions, and the client logs it.

Verification evidence (run after the last fix, `aef83cb`):

- `colcon test` with the existing site: `427 tests, 0 errors, 0 failures, 0 skipped` (409 at baseline); the same with `BIG_ROS2_SITE` pointing at an unmapped site without a task. With the adapter genuinely unreachable the two real-adapter contract tests skip explicitly (`2 passed, 2 skipped`).
- Every new test was watched failing before its fix. Two were re-checked by temporarily stashing the production change: the `TopicSampler` expiry (the patrol integration test then reported `succeeded` instead of `completed_with_skips`) and the launch exit code (the real `ros2 launch` output then contained a traceback).
- Real `00_selftest.sh`: existing site — exit 0, framework `427 tests, 0 failures, 0 skipped`, extension `265 tests, 0 failures`, site tests `34 passed`; unmapped site without a task — exit 0 and “自测通过” (before the fix it stopped at step 2 with “框架测试失败”). `patrol/00_selftest.sh --no-build` passed in a normal shell and in an `env -i` shell.
- Real command line: `route_driver` interrupted by SIGINT while commanding `z=-0.8` published five zero commands and exited 1 without a traceback (before: no stop command, `RCLError`). Odometry loss after 15 commands was followed by a stop command 1.10 s later (before: 71 more non-zero commands until the 300 s segment timeout).
- Headless Gazebo through the project scripts: `01_start.sh --headless --no-rviz` passed preflight; `04_drive.sh auto` ran 25 s up to segment 4/19 on real odometry (~27.7 Hz) without a false “里程计中断”; SIGINT gave exit 1 in 0.8 s, five zero `/cmd_vel` messages, `/odom` speed 0.251 m/s before and 0.0000 m/s after; launch exit 0, no leftover processes.
- Headless two-point patrol on a temporary site copy: `patrol 体检通过`, `02_run_patrol.sh` exit 0 in 69 s, `succeeded` with 2 of 2 points, two 640×480 PNGs, simulated low-battery recharge and resume; zero `condition_failed`, `capture_failed`, `pose_failed`, `run_failed`.
- Plain installs rebuilt into `/tmp/big-ros2-plain` (no symlinks to `src/`, no `build/` on `PYTHONPATH`): framework `427 tests, 0 failures, 0 skipped`, extension `265 tests, 0 failures`; install-only `00_selftest.sh` printed “install-only … 跳过构建与测试” and “自测通过” for the existing site (mapping and patrol) and for the unmapped site; the plain-installed `patrol.launch.py` rejects the unmapped site with the one-line message and exit code 1.

Corrections to the review notes:

- `navigation.launch.py` loads inside an `OpaqueFunction`, and `ros2 launch` already reports that as one line. Measured with an invalid `nav2_overrides.yaml`: exit 1 after 0.5 s, no leftover processes.
- In an isolated `OpaqueFunction` experiment a plain exception left an already started child (`sleep 30`) behind, while `SystemExit(1)` did not; the first reading of that experiment was the other way round. Navigation parameter generation runs ahead of adapter process start either way.

Side effects and observations outside the six fixes (not changed):

- Running pytest directly in the adapter source tree wrote `launch/__pycache__/sim.launch.cpython-311.pyc`. The adapter `setup.py` collects `launch/` with `rglob('*')`, so the next `colcon build --symlink-install` failed with `File exists`. The stray cache was removed; `colcon test` itself sets `PYTHONDONTWRITEBYTECODE`. The framework packages use `glob('launch/*.py')` and are not affected.
- Adapter `gait_anim.py` can print a `KeyboardInterrupt` traceback from `destroy_node()` in its `finally` block when the launch is interrupted (seen once in the patrol run's shutdown, not in the mapping runs).
- `preflight.py` and `scan_health.py` use `SignalHandlerOptions.NO` without restoring the default SIGINT handler; started with SIGINT ignored they cannot be interrupted by SIGINT. Both are time-bounded and command no motion.
- After `00_selftest.sh` builds the framework with `runtime.env` sourced, the framework `install/setup.bash` chain also pulls in the extension install, so the adapter is found even when only the framework is sourced.

### Structure review fixes — 2026-12-20

A second full review against `docs/index.md` (plan:
`docs/superpowers/plans/2026-12-20-big-ros2-structure-fixes.md`) confirmed the
framework structure matches the blueprint and produced a list of code / doc /
test discrepancies. The user approved three groups of fixes, each fixed
test-first in its own commit on `main`: dependency declarations, deprecated
usage, dead values and hygiene; `build_command` extraction and
`standard_args` wiring; restoring test assertions lost in the migration and
correcting the blueprint. All commits of this round are on top of `5767bad`
(see `git log 5767bad..`).

Two real defects were found while writing the plan and fixed in the same round:

- System bash 3.2 under a UTF-8 locale merges the first byte of a full-width
  punctuation character after a variable name into that name. `_common.sh`
  had two error messages written as `$path（…` / `$pattern）`, so under
  `set -u` those error paths died with `unbound variable` instead of printing
  the message (C locale unaffected). Fixed with `${path}` / `${pattern}`.
- Framework executables in the leftover-process pattern were bare names
  (`teleop_arrow`, `big_ros2_ros/preflight`, `big_ros2_mapping/(…)`,
  `big_patrol_client`), so `06_*`/`cleanup --kill` treated an editor, `git
  diff`, `rg` or `pytest` working on the source tree as a leftover process
  and stopped it (SIGINT → SIGTERM). Framework executables are now matched
  by install path (`lib/<pkg>/<exe>`) or `python3 -m big_ros2_mapping.<tool>`;
  `02_run_patrol.sh` uses `BIG_PATROL_CLIENT_PATTERN`; the never-existing
  `big_patrol_preflight` was removed and `map_saver_cli` added.

Intentional behavior changes (assertions/tests updated accordingly):

- The two `_common.sh` error paths print their intended message, not
  `unbound variable`, under a UTF-8 locale.
- Leftover-process matching is path/module-based for framework executables
  (no longer matches e.g. `vim …/teleop_arrow.py`). Third-party names
  (`gz sim`, `rviz2`, `ros2 launch`, …) remain bare substrings (pre-existing).
- `mapping/03_record_bag.sh` uses `ros2 bag record … --topics …` (positional
  topics are flagged deprecated by Jazzy).
- `06_monitor.sh` (`pose` / `snapshot` / `live`) prints pose **and speed**
  again; the implementation moved to `big_ros2_ros.odom_snapshot`
  (`python3 -m big_ros2_ros.odom_snapshot <topic>`).
- Bringup passes only the standard adapter arguments declared in
  `RobotAdapterSpec.standard_args`; `z_pose` is never passed. Unknown names
  in `standard_args` are rejected at load time (`AdapterLoadError`) instead
  of being silently skipped.
- `recharge.simulated` / `battery_low.simulated` come from the battery
  provider's `simulated` attribute (`ScriptedBattery=True`, others `False`);
  the engine no longer hardcodes the provider id `'scripted'`.
- Point `timestamp` for `[]` and `[check_conditions]` points is UTC ISO
  (same as captured points), from `big_ros2_core.timestamps.utc_timestamp()`;
  event / run-level timestamps remain local time.
- `big_patrol_config_summary` raises the standard `require_task()` error
  ("site 未配置 `task_config`：先完成建图并测绘点位").
- `measurements.yaml` is parsed and validated once, at site load;
  `ResolvedSite.measurement_values` carries the parsed data and `build_payload`
  no longer reads the file. Deleting the file after loading no longer affects
  the loaded site (a missing file still fails at load). The client integration
  test that triggered payload failure by deleting the file now uses
  `replace(site, measurement_values=None)`; its assertions are unchanged.
- `test_engine.py` stays under 500 lines: report-source tests live in
  `test_engine_report_sources.py`.

Verification evidence (after the last commit, `35866fb`):

- `colcon test` with the framework and extension workspaces sourced:
  `486 tests, 0 errors, 0 failures, 0 skipped` (427 at baseline). With only
  ROS sourced: 0 errors, 0 failures, 2 skipped (the two real-adapter contract
  tests skip explicitly — as designed).
- `env -i` clean shell, real `mapping/00_selftest.sh --site=go2_factory_20x15`
  (full build + tests): framework `483/0/0/0` at that time, extension
  `265/0/0/0`, site tests `34 passed`, "自测通过", exit 0.
- Real headless smoke (clean env, project scripts): `mapping/01_start.sh`
  preflight passed 8/8; while it ran, `06_monitor.sh pose` printed
  `位姿 x=9.40 m  y=2.15 m  朝向 0° … 速度  前进 0.00 m/s` and
  `03_record_bag.sh` (with `--topics`) recorded and verified `/scan /odom /tf`
  with no deprecation warning. `patrol/01_start.sh` preflight passed 11/11
  (Nav2 12 lifecycle nodes active). Both launches exited 0 on process-group
  SIGINT, zero leftover processes.
- `LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8` `04_drive.sh auto` with no simulation
  running: `[FAIL] 仿真/运行环境没在跑（需要匹配 gz sim）`, exit 1, no
  `unbound variable`.
- Per commit, the new test was seen failing before the fix; additionally the
  new test files were run against a `git archive 5767bad` copy (the flow tests
  fail exactly on the `--topics` and odom_snapshot cases there; the adapter
  validation and timestamp tests fail on the old code as expected; the
  static contract assertions that lock in pre-existing behavior pass).
- Independent review (code-reviewer subagent, read-only): no Critical. Two
  Important items — the missing ledger (this section) and `standard_args`
  typos being silently skipped — the latter fixed in `595f20a`; minors
  addressed in `0e53726`, `25e6796`; the `-0°` heading in `35866fb`.

Observations outside this round (not changed):

- `preflight.py` uses `SignalHandlerOptions.NO` and can be interrupted inside
  its `finally` cleanup (`node.destroy_node()`) if a SIGINT arrives in the
  short window after it prints the result (seen once when the smoke driver
  sent SIGINT immediately; 1 of 3 immediate runs vs 0 of 2 after a 2 s delay;
  the pre-change smoke did not hit the window). The launch still exits 0 and
  no process is left; not introduced by this round, not fixed here.
- Third-party leftover patterns (`gz sim`, `rviz2`, `ros2 launch`, `ros2 bag`)
  are still bare substrings; a search command containing one of them can
  match. Pre-existing; candidate for a follow-up.
- Adapter package (`big_ros2_go2_adapter`) and site repo observations from the
  previous round are unchanged at that time (both repos had 0 commits; both
  now have init/README commits dated 2026-12-20).

## execute.md alignment and script/runtime hardening — 2026-12-22 (follow-up)

Triggered by a full cross-check of `docs/execute.md` against `docs/index.md` and
the actual code, followed by explicit user confirmation to apply the proposed
fixes. Historical ledger entries above are unchanged.

Code / config / script changes (in three repos, not committed by the agent):

- Framework (`big-ros2`):
  - `src/big_ros2_bringup/scripts/_common.sh`:
    - `BIG_LEFTOVER_PATTERN` and `BIG_DRIVER_PATTERN` tightened. `big_ros2_mapping`
      module tools now require `python[0-9.]* -m big_ros2_mapping\.(route_driver|map_check|map_promote)`;
      adapter background Python modules are matched by the generic pattern
      `python[0-9.]* -m [A-Za-z0-9_]*adapter\.[A-Za-z0-9_]+` (covers e.g. `gait_anim`
      without naming any specific robot in framework scripts).
    - Third-party components anchored to subcommands / paths / flag shapes:
      `ros2 launch ` (trailing space), `ros2 bag record`, `gz sim -`,
      `lib/ros_gz_(sim|bridge)/`, `lib/slam_toolbox/`, `lib/rviz2/rviz2` or
      `rviz2 -d`, `lib/robot_state_publisher/`; Nav2 `pkg/exe` path segments unchanged.
    - `big_common_require_sim` now reuses `big_common_matching_processes`, so it
      excludes its own PID and ancestor PIDs (same `仿真/运行环境没在跑` failure
      text, return code 1).
    - `big_common_matching_processes` appends `|| true` inside the `ps` command
      substitution so a failing `ps` cannot silently abort a `set -e` shell before
      error messages are printed.
    - Process termination deliberately unchanged (per-PID SIGINT 8 s -> SIGTERM
      5 s -> optional SIGKILL, no negative-PGID `kill` that could hit an
      interactive shell's process group).
  - `src/big_ros2_bringup/scripts/mapping/05_save_map.sh`:
    - `map_saver_cli` failure removes partial `.yaml`/`.pgm` before `rmdir`.
    - `map_check` failure moves the candidate directory to
      `map/rejected/<stamp>/` so bare `--promote` cannot select a bad map, then
      exits 1 (with a fallback WARN if the move itself fails). Help text updated
      to state file subcommands still require site config validation.
    - `map_promote.py` itself unchanged: candidate dirs remain in `candidates/`
      after promote (copy semantics); `--promote` only scans `candidates/`.
  - `src/big_ros2_bringup/test/test_script_contract.py`: extended existing
    positive/negative cases inside existing test functions (adapter Python module
    positives; `rg`/`grep` negative cases for `gz sim`, `ros2 launch`, `ros2 bag`,
    `big_ros2_mapping.<tool>`, `ros_gz`, `parameter_bridge`, `slam_toolbox`,
    `rviz2`, `robot_state_publisher`). No new test functions added.
  - `src/big_ros2_patrol/big_ros2_patrol/reporting.py` + `test_reporting.py`:
    `recharge_failed` with `reason='manual charging required'` now prints
    `已回到充电点 ...，等待人工换电/充电（不自动充电）` instead of `没有回到充电点`.
    Assertion added inside an existing test (no new test function).
  - `docs/execute.md` and `docs/index.md` aligned to code and to the above changes
    (including a fully rewritten 16.2 command sequence with per-terminal `S`,
    both `colcon test` runs, explicit cleanup before switching mapping -> patrol,
    no `<timestamp>`/`<run_id>` paste hazards, `map/rejected/` rules, `gz sim -`,
    0–100 battery values, exact gain formula, preflight subscription/lifecycle
    cache details, `map_check` window/charging-point rules, `test_factory_points.py`
    hard constraints in 14.1).
- Extension (`big-ros2-extensions`):
  - `src/big_ros2_go2_adapter/setup.py` filters `__pycache__` path parts and `.pyc`
    files from `data_files` (fixes `File exists` on `colcon build --symlink-install`
    after running bare pytest in the source tree).
- Site (`big-ros2-sites/go2_factory_20x15`):
  - `site.yaml`: `runtime_pattern: gz sim -` (matches `gz sim -r -s ...` and
    `gz sim -g ...`, not bare text `gz sim`).
  - `tests/test_site_contract.py`: assertion updated to `'gz sim -'`.
- Explicitly NOT changed (scope control): `site_cli` two-level loading for file
  subcommands. When `task.yaml` is broken, `05_save_map.sh` file subcommands still
  fail site validation by design; the direct `map_promote.py` recovery command is
  documented in `execute.md` §13 instead.

Verification environment honesty:

- This round was executed on Windows 10 Git Bash (bash 5.3), with **no ROS 2,
  colcon, Gazebo, Nav2 or pgrep installed**. macOS `colcon build`/`colcon test`
  and simulation loops were **not** rerun here. The 486 (framework), 265
  (extension) and 34 (site) counts are the historical macOS counts; they are
  expected to remain unchanged because no `def test_*` functions were added or
  removed, but that must be confirmed on the macOS host.

Checks actually run and passed on this Windows machine:

- `bash -n` over all bringup and tools `.sh` scripts: 0 failures.
- pytest using a temporary 64-bit Python 3.14 deps dir (pytest + PyYAML outside
  the repos) and a temporary `PYTHONPATH` plugin mapping test `'/bin/bash'` calls
  to Git Bash `bash`: `test_script_contract.py` (whole file),
  `test_reporting.py`, `test_map_promote.py`, `test_map_check.py`,
  `test_conditions.py` -> **50 passed**.
  - With `test_script_flows.py` included in the same harness, the
    `05_save_map` `--list`/`--promote <ts>`/`--rollback <ts>` flow tests passed.
    Tests that failed did so for Windows-only harness reasons: missing real
    `pgrep` (`symlink_to(None)` in `with_real_pgrep`), MSYS `pwd` (`/tmp/...`)
    vs Python `tmp_path` (`C:\...`) string mismatch in selftest `colcon.log`
    assertions, and GBK bytes from native Windows Python decoded as UTF-8 by
    pytest assertions (decoded text contained the exact expected strings
    `找不到候选地图 ...` and `找不到 site 'no_such_site_zz'`, exit code 1).
- End-to-end Git Bash sandbox driving real `05_save_map.sh` with fake
  `python3`/`ros2`/`pgrep`/`sleep` and real `map_promote.py`:
  1. `map_check` fail -> candidate moved to `map/rejected/<ts>/`, `candidates/`
     empty, subsequent bare `--promote` exit 1 and official map unchanged;
  2. `map_check` pass -> candidate kept in `candidates/`, bare `--promote`
     promoted it and created `backup/<ts>/`;
  3. `map_saver_cli` partial-write failure -> partial `.yaml` removed and the
     new candidate dir removed (`candidates/` listing identical before/after);
  4. `require_sim` with `gz sim -` excluded its own shell PID (exit 1 with the
     expected Chinese error) and accepted an external `gz sim -r -s` line;
  5. leftover matcher matched an external `..._adapter.gait_anim` line and
     excluded its own PID.
- Adapter `setup.py` run in a temp copy with planted `__pycache__`/`*.pyc` and a
  mocked `setuptools.setup`: 19 unique `data_files` entries, zero `.pyc` or
  `__pycache__`, all `config`/`launch`/`description` payloads still present.
- `site.yaml` parsed via PyYAML: `runtime_pattern` is exactly `'gz sim -'`.
  `test_site_contract.py`'s full `load_site_and_profile` test needs installed
  adapter metadata/ament index and was left for macOS `colcon test`.
- `src/` of framework contains `'go2'` only in the 3 negative-assertion lines in
  `test/`; no production script/module contains it. Temporary user-site `.pth`
  and `yaml` used for sandbox runs were removed, and `__pycache__` directories
  produced by sandbox runs were cleaned from all three repos (0 remaining).

To re-verify on macOS (with Homebrew ROS 2 Jazzy) before closing this round:

```bash
source /opt/homebrew/opt/ros2-jazzy/setup.zsh
cd ~/Desktop/big-ros2 && colcon build --symlink-install && source install/setup.zsh
cd ~/Desktop/big-ros2-extensions && colcon build --symlink-install && source install/setup.zsh
(cd ~/Desktop/big-ros2 && colcon test && colcon test-result --verbose)   # expect 486, 0 skipped
(cd ~/Desktop/big-ros2-extensions && colcon test && colcon test-result --verbose)  # expect 265, 0 skipped
# Also: run bare pytest in adapter source tree, then colcon build --symlink-install -> must not hit File exists
# Also: run full mapping save + Ctrl-C + 07_cleanup.sh and patrol runs under real bash 3.2 / pgrep / ps.
```
