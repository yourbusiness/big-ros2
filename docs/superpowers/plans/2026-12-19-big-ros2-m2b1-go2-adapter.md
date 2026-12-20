# Go2 Simulation Adapter Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Create the independent `big-ros2-extensions` workspace and migrate the working Go2 model, Gazebo launch, profile, runtime environment, and adapter registration.

**Architecture:** One `big_ros2_go2_adapter` package owns robot-specific assets and simulation behavior. Framework code discovers only the `go2_sim` entry point and receives world/spawn/headless values through standard launch arguments.

**Tech Stack:** ament_python, ROS 2 Jazzy, Gazebo Harmonic, xacro/URDF/SDF, pytest, bash/zsh runtime environment.

---

### Task 1: Independent package and adapter contract

**Files:**
- Create: `/Users/marcuswang/Desktop/big-ros2-extensions/src/big_ros2_go2_adapter/`
- Create: `adapter.py` and `test/test_adapter.py` inside that package

- [x] **Step 1: Initialize workspace on `main` and create one ament_python package**; ignore build/install/log/cache artifacts and remove generated lint tests. Do not commit.
- [x] **Step 2: Write failing adapter tests** requiring `describe()` to return `RobotAdapterSpec(id='go2_sim',mode='sim',launch_package='big_ros2_go2_adapter',launch_file='sim.launch.py',supports_world=True,supports_headless=True)` with standard args and no ROS side effects.
- [x] **Step 3: Run RED**, implement `describe`, register `big_ros2.robot_adapters`, and run GREEN.

### Task 2: Model, meshes, gait, and stand-pose migration

**Files:**
- Create: package `description/`, `config/robots.yaml`, `config/go2_bridge.yaml`
- Create: package Python `gait.py`, `gait_anim.py`, `stand_pose.py`
- Create: migrated model/gait/stand-pose tests

- [x] **Step 1: Copy tests first and update paths/imports** to the new package. Run RED before production modules/assets exist.
- [x] **Step 2: Migrate implementation and assets**, replacing package references with `package://big_ros2_go2_adapter/description/...`; preserve mesh LICENSE/SOURCE provenance and all verified physical/controller values.
- [x] **Step 3: Run GREEN**, including real `xacro`, `check_urdf`, and `gz sdf` model tests. Do not migrate old world/site/SLAM assertions into the adapter package.

### Task 3: Generic simulation launch and robot profile

**Files:**
- Create: `launch/sim.launch.py`, `config/go2_sim.yaml`, `config/runtime.env`
- Create: `test/test_launch_contract.py`, `test/test_runtime_env.py`

- [x] **Step 1: Write failing launch/profile tests**. Launch defaults are world empty (bringup must supply it), headless true, use_sim_time true, x/y/z/yaw zero. Assert resource path uses the adapter share parent and stand_pose/gait are actually connected.
- [x] **Step 2: Write failing profile tests** loading the real file through core; assert Twist, provider selections, 360 scan points, 12 joints, lifecycle nodes, and sim capabilities.
- [x] **Step 3: Run RED**, then implement launch/profile. No dock or concrete site path is read by the adapter launch.
- [x] **Step 4: Run GREEN**, then build and run `ros2 launch big_ros2_go2_adapter sim.launch.py --show-args` as a separate CLI verification.

### Task 4: Runtime environment and workspace verification

**Files:**
- Modify: adapter `config/runtime.env`, runtime tests
- Modify: `/Users/marcuswang/Desktop/big-ros2/docs/migration.md`

- [x] **Step 1: Write failing runtime tests** for bash/zsh, source/install path derivation, nounset preservation, framework-then-extension setup order, and explicit error for missing install trees.
- [x] **Step 2: Implement runtime.env** using `BIG_ROS2_WS_ROOT`, optional `BIG_ROS2_EXT_WS`, existing domain/RMW/partition values, and shell-compatible self-path detection.
- [x] **Step 3: Build and test the extension workspace** overlaid on the framework; require zero errors/failures/skips and successful adapter discovery through installed entry points.
- [x] **Step 4: Record actual results and provenance** in migration.md. Site data and real headless runtime acceptance are subsequent tasks.
