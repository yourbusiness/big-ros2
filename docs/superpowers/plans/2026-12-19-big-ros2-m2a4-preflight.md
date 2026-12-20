# Generic Preflight Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Provide mapping/patrol health checks derived entirely from loaded site/profile/task configuration.

**Architecture:** Pure rules return `CheckResult`; a single-threaded ROS node gathers snapshots and asynchronously polls lifecycle services. `run_check` spins until immediate success or timeout, with periodic progress and explicit nonzero failure exits.

**Tech Stack:** Python 3.11, ROS 2 Jazzy rclpy, lifecycle/action/message APIs, tf2_ros, pytest.

---

### Task 1: Pure health-check rules

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/preflight_rules.py`
- Create: `src/big_ros2_ros/test/test_preflight_rules.py`

- [x] **Step 1: Write failing tests** for rate calculation, clock/scan/odom/joints thresholds, expected count zero meaning unlimited, scan valid ratios/frames, map dimensions/resolution/finite origin, camera encoding/rate/freshness, TF target wording, lifecycle states, SLAM/AMCL/action readiness, mapping versus patrol cmd_vel publisher policy, and finite/in-range/fresh battery data.
- [x] **Step 2: Run RED**; expect missing module.
- [x] **Step 3: Implement** frozen `CheckResult`, `normalized_battery`, and rule functions with profile-required configuration and no concrete robot/site defaults.
- [x] **Step 4: Run GREEN** and reuse `normalized_battery` in `TopicSampler` so runtime and preflight share validity rules.

### Task 2: ROS collector and check-set evaluation

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/preflight.py`
- Create: `src/big_ros2_ros/test/test_preflight.py`

- [x] **Step 1: Write failing tests** for optional subscription creation, mapping versus patrol result names, map→scan versus map→base TF, lifecycle client sets, async response updates/requery behavior, and explicit battery/camera omission when unused.
- [x] **Step 2: Run RED** under sourced Jazzy; expect missing module.
- [x] **Step 3: Implement** `Preflight` with sensor subscriptions, latched `/map`, TF listener, lifecycle `GetState` clients, Nav2 `ActionClient`, nonblocking lifecycle polling, and ordered `evaluate()` results. Empty optional topics never reach `create_subscription`.
- [x] **Step 4: Run GREEN**.

### Task 3: CLI, polling, and exit codes

**Files:**
- Modify: `src/big_ros2_ros/big_ros2_ros/preflight.py`
- Modify: `src/big_ros2_ros/setup.py`
- Modify: `src/big_ros2_ros/test/test_preflight.py`

- [x] **Step 1: Write failing tests** for ROS-argument stripping, positive timeout, report wording, configuration errors returning 1, and capability/task/map gates being invoked for the selected check set.
- [x] **Step 2: Run RED** for missing CLI behavior.
- [x] **Step 3: Implement** `parse_args`, `report`, `run_check`, and `main`; register console script `preflight`. Load site with core APIs, require mapping or navigation+patrol capabilities, and require task/map only for patrol. Spin a context-bound executor until success/timeout and always clean up node/executor/context.
- [x] **Step 4: Run GREEN** for the full ROS package.

### Task 4: Verification and evidence

**Files:**
- Modify: `docs/migration.md`

- [x] **Step 1: Build and test** `big_ros2_ros`; require zero colcon errors/failures/skips.
- [x] **Step 2: Check production files remain below 500 lines** and record actual totals in the migration ledger. Full fake-stack and real simulation checks remain part of later integration milestones; do not claim them here.
