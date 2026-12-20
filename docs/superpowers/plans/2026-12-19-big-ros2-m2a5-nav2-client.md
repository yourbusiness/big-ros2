# Nav2 NavigateToPose Client Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Provide a blocking worker-thread navigation driver with bounded retries, cancellation, and structured events.

**Architecture:** `Nav2NavigateToPose` owns one ActionClient and active goal handle. ROS callbacks spin on another thread; `go_to` polls futures without spinning. Late accepted goals are canceled so an interrupted patrol never leaves unattended motion.

**Tech Stack:** ROS 2 Jazzy action API, nav2_msgs/action, action_msgs GoalStatus, pytest fake futures/clients.

---

### Task 1: Navigation behavior tests

**Files:**
- Create: `src/big_ros2_ros/big_ros2_ros/nav2_client.py`
- Create: `src/big_ros2_ros/test/test_nav2_client.py`

- [x] **Step 1: Write failing tests** for server readiness, successful waypoint conversion/events, rejected goals, ABORTED retry then success, terminal status/error code reasons, send/result exceptions, navigation timeout cancellation, stop cancellation, and late-answer cancellation.

```python
def test_aborted_first_attempt_is_retried(monkeypatch):
    client = FakeActionClient([(True, GoalStatus.STATUS_ABORTED),
                               (True, GoalStatus.STATUS_SUCCEEDED)])
    driver = make_driver(monkeypatch, client)
    ok, reason = driver.go_to(WP, 'map', 1, 10.0, 1.0, events, lambda: False)
    assert ok and reason is None and len(client.goals) == 2
```

- [x] **Step 2: Run RED** under sourced Jazzy; expect missing module.

### Task 2: Minimal implementation

**Files:**
- Modify: `src/big_ros2_ros/big_ros2_ros/nav2_client.py`

- [x] **Step 1: Implement** `wait_until`, `Nav2NavigateToPose.server_ready/go_to/cancel`, goal creation through `waypoint_to_pose_stamped`, bounded retry loop, status/error-code reporting, and warning logs for cancellation failures.
- [x] **Step 2: Run GREEN** for navigation tests and the full ROS source suite.
- [x] **Step 3: Build/test with colcon**, require zero errors/failures/skips, and check file size below 500 lines.

### Task 3: Evidence

**Files:**
- Modify: `docs/migration.md`

- [x] **Step 1: Record actual test totals and cancellation behavior**. No commit or branch.
