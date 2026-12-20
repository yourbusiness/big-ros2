from types import SimpleNamespace

from action_msgs.msg import GoalStatus
import pytest

from big_ros2_core.task_config import Waypoint
from big_ros2_ros import nav2_client
from big_ros2_ros.nav2_client import Nav2NavigateToPose


WP = Waypoint('p1', '', 1.0, 2.0, 0.5, ())


class FakeFuture:
    def __init__(self):
        self._done = False
        self._result = None
        self._exception = None
        self._callbacks = []

    def done(self):
        return self._done

    def result(self):
        if self._exception is not None:
            raise self._exception
        return self._result

    def add_done_callback(self, callback):
        if self._done:
            callback(self)
        else:
            self._callbacks.append(callback)

    def set_result(self, result):
        self._result = result
        self._done = True
        for callback in self._callbacks:
            callback(self)
        self._callbacks.clear()

    def set_exception(self, exception):
        self._exception = exception
        self._done = True


class FakeGoalHandle:
    def __init__(self, accepted=True, status=GoalStatus.STATUS_SUCCEEDED, error_code=0):
        self.accepted = accepted
        self.status = status
        self.error_code = error_code
        self.cancel_calls = 0
        self.result_future = FakeFuture()
        if status != 'pending':
            self.result_future.set_result(SimpleNamespace(
                status=status, result=SimpleNamespace(error_code=error_code)))

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return FakeFuture()


class FakeActionClient:
    def __init__(self, responses=(), ready=True):
        self.responses = list(responses)
        self.ready = ready
        self.goals = []
        self.goal_futures = []
        self.handles = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        self.goals.append(goal)
        response = self.responses.pop(0)
        future = FakeFuture()
        self.goal_futures.append(future)
        if isinstance(response, Exception):
            future.set_exception(response)
        elif response == 'pending':
            pass
        else:
            handle = response if isinstance(response, FakeGoalHandle) else FakeGoalHandle(**response)
            self.handles.append(handle)
            future.set_result(handle)
        return future


class Logger:
    def __init__(self):
        self.warnings = []

    def warning(self, message):
        self.warnings.append(message)


class Node:
    def __init__(self):
        self.logger = Logger()

    def get_logger(self):
        return self.logger


def make_driver(monkeypatch, client):
    monkeypatch.setattr(nav2_client, 'ActionClient', lambda node, action, name: client)
    return Nav2NavigateToPose(Node())


def go(driver, events=None, stop=lambda: False, retries=0, nav_timeout=1.0, server_timeout=0.02):
    return driver.go_to(
        WP, 'map', retries, nav_timeout, server_timeout,
        events or (lambda *args, **fields: None), stop)


def test_server_ready_and_successful_goal_conversion_and_events(monkeypatch):
    client = FakeActionClient([{'accepted': True}])
    driver = make_driver(monkeypatch, client)
    assert driver.server_ready() is True
    events = []
    ok, reason = driver.go_to(
        WP, 'map', 0, 1.0, 1.0,
        lambda event, point, attempt, **fields: events.append((event, point, attempt, fields)),
        lambda: False)
    assert ok and reason is None
    goal = client.goals[0]
    assert goal.pose.header.frame_id == 'map'
    assert goal.pose.pose.position.x == 1.0 and goal.pose.pose.position.y == 2.0
    assert [event[:3] for event in events] == [
        ('navigation_started', 'p1', 1), ('navigation_succeeded', 'p1', 1)]


def test_rejected_goal_is_not_retried_when_no_retries_remain(monkeypatch):
    client = FakeActionClient([{'accepted': False}])
    driver = make_driver(monkeypatch, client)
    events = []
    ok, reason = go(driver, lambda *args, **fields: events.append(args[0]))
    assert not ok and '拒绝' in reason
    assert events == ['navigation_started', 'navigation_failed']


def test_aborted_first_attempt_is_retried_then_succeeds(monkeypatch):
    client = FakeActionClient([
        {'accepted': True, 'status': GoalStatus.STATUS_ABORTED},
        {'accepted': True, 'status': GoalStatus.STATUS_SUCCEEDED},
    ])
    driver = make_driver(monkeypatch, client)
    ok, reason = go(driver, retries=1)
    assert ok and reason is None and len(client.goals) == 2


def test_terminal_status_and_error_code_are_reported(monkeypatch):
    client = FakeActionClient([{
        'accepted': True, 'status': GoalStatus.STATUS_CANCELED, 'error_code': 207}])
    driver = make_driver(monkeypatch, client)
    ok, reason = go(driver)
    assert not ok and '被取消' in reason and '207' in reason


def test_send_and_result_exceptions_become_failure_reasons(monkeypatch):
    driver = make_driver(monkeypatch, FakeActionClient([RuntimeError('send failed')]))
    ok, reason = go(driver)
    assert not ok and 'send failed' in reason

    handle = FakeGoalHandle(status='pending')
    handle.result_future.set_exception(RuntimeError('result failed'))
    driver = make_driver(monkeypatch, FakeActionClient([handle]))
    ok, reason = go(driver)
    assert not ok and 'result failed' in reason


def test_navigation_timeout_cancels_active_goal(monkeypatch):
    handle = FakeGoalHandle(status='pending')
    driver = make_driver(monkeypatch, FakeActionClient([handle]))
    ok, reason = go(driver, nav_timeout=0.01)
    assert not ok and '超时' in reason and '取消' in reason
    assert handle.cancel_calls == 1


def test_stop_request_cancels_active_goal(monkeypatch):
    handle = FakeGoalHandle(status='pending')
    driver = make_driver(monkeypatch, FakeActionClient([handle]))
    ok, reason = go(driver, stop=lambda: True)
    assert not ok and '中断' in reason and handle.cancel_calls == 1


def test_unanswered_goal_registers_late_cancellation(monkeypatch):
    client = FakeActionClient(['pending'])
    driver = make_driver(monkeypatch, client)
    ok, reason = go(driver, server_timeout=0.001)
    assert not ok and '接受目标超时' in reason
    handle = FakeGoalHandle()
    client.goal_futures[0].set_result(handle)
    assert handle.cancel_calls == 1


def test_cancel_logs_failures_instead_of_raising(monkeypatch):
    monkeypatch.setattr(nav2_client, 'LATE_RESPONSE_GRACE_S', 0.0)
    class BrokenHandle(FakeGoalHandle):
        def cancel_goal_async(self):
            raise RuntimeError('cancel failed')

    handle = BrokenHandle()
    client = FakeActionClient(['pending'])
    driver = make_driver(monkeypatch, client)
    go(driver, stop=lambda: True, server_timeout=0.001)
    # No active goal exists yet; explicit cancellation is a safe no-op.
    driver.cancel()
    driver._active_goal = handle
    driver.cancel()
    assert 'cancel failed' in driver._node.get_logger().warnings[0]
