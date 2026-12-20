# TopicSampler and Pose Conversion Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Implement the ROS-backed `Sampler` protocol with safe optional subscriptions and executor-thread-only TF access.

**Architecture:** `TopicSampler` attaches subscriptions, a TF listener, and a timer to the patrol node. Callbacks publish lock-protected snapshots. A background lookup posts one request and waits on an event; only the timer callback touches `tf2_ros.Buffer`.

**Tech Stack:** ROS 2 Jazzy, rclpy, sensor/nav messages, tf2_ros, threading, pytest.

---

### Task 1: Waypoint to PoseStamped

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/pose_utils.py`
- Create: `src/big_ros2_ros/test/test_pose_utils.py`

- [x] **Step 1: Write failing tests** using a core `Waypoint`; assert frame, x/y/z, quaternion values and yaw round trip.
- [x] **Step 2: Run RED** after sourcing Jazzy; expect missing module.
- [x] **Step 3: Implement** `waypoint_to_pose_stamped` using `big_ros2_core.pose_utils.yaw_to_quaternion`.
- [x] **Step 4: Run GREEN**.

### Task 2: Snapshot sampling and optional subscriptions

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/topic_sampler.py`
- Create: `src/big_ros2_ros/test/test_topic_sampler.py`

- [x] **Step 1: Write failing tests** using a real rclpy Node and direct message callbacks. Cover odom speed snapshots, image age/freshness/latest frame, valid battery conversion 0–1 to 0–100, NaN/out-of-range/timeout returning None, camera subscription only for camera capture, and no empty battery subscription.

- [x] **Step 2: Run RED**; expect missing module.

- [x] **Step 3: Implement** `TopicSampler(node,profile,clock=time.monotonic)`. Use sensor QoS for camera, odom depth 10, battery sensor QoS, and retain the TF listener. Never create subscriptions for empty optional topic names.

- [x] **Step 4: Run GREEN**.

### Task 3: Executor-thread TF bridge

**Files:**
- Modify: `src/big_ros2_ros/big_ros2_ros/topic_sampler.py`
- Modify: `src/big_ros2_ros/test/test_topic_sampler.py`

- [x] **Step 1: Write failing tests** with a fake Buffer recording thread IDs. Start `lookup_pose` on a worker, prove no Buffer call occurs until `_process_pose_request` runs on the main thread, and verify pose/orientation output, TF exception conversion, and timeout `PoseLookup(pose=None,error=...)`.

- [x] **Step 2: Run RED**; expect missing lookup methods.

- [x] **Step 3: Implement** a single pending request with lock + `threading.Event`; the node timer performs `lookup_transform(map,base,Time())`. Timeout clears only the matching pending request. Background code never accesses the Buffer.

- [x] **Step 4: Run GREEN** for all ROS package source tests.

### Task 4: Build and evidence

**Files:**
- Modify: `docs/migration.md`

- [x] **Step 1: Build and test** `big_ros2_ros` with its dependencies, then require zero colcon errors/failures/skips.
- [x] **Step 2: Record actual results and thread-contract evidence** in the migration ledger. No branch or commit.
