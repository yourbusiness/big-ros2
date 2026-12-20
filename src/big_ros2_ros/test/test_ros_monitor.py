"""Generic ROS monitor helpers: TF pose snapshots and event subscriptions."""
import math
from types import SimpleNamespace

import pytest
from std_msgs.msg import String
from tf2_ros import TransformException

from big_ros2_core.pose_utils import yaw_to_quaternion
from big_ros2_ros import monitor


class FakeBuffer:
    def __init__(self, transform=None, error=None):
        self.transform = transform
        self.error = error
        self.calls = []

    def lookup_transform(self, map_frame, base_frame, time_arg):
        self.calls.append((map_frame, base_frame, time_arg))
        if self.error is not None:
            raise self.error
        return self.transform


def make_reader(monkeypatch, buffer):
    created = []
    monkeypatch.setattr(monitor, 'Buffer', lambda: buffer)
    monkeypatch.setattr(
        monitor, 'TransformListener',
        lambda buf, node: created.append((buf, node)) or object())
    return monitor.PoseReader(object()), created


def test_pose_reader_returns_translation_and_yaw(monkeypatch):
    qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)
    transform = SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=1.5, y=-2.25),
        rotation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw)))
    buffer = FakeBuffer(transform=transform)
    reader, created = make_reader(monkeypatch, buffer)
    pose, error = reader.lookup('site_map', 'site_base')
    assert error is None
    assert pose.x == 1.5 and pose.y == -2.25
    assert pose.yaw == pytest.approx(math.pi / 2.0)
    assert buffer.calls[0][:2] == ('site_map', 'site_base')
    assert len(created) == 1 and created[0][0] is buffer


def test_pose_reader_returns_error_without_raising(monkeypatch):
    buffer = FakeBuffer(error=TransformException('not connected'))
    reader, _ = make_reader(monkeypatch, buffer)
    pose, error = reader.lookup('site_map', 'site_base')
    assert pose is None and 'not connected' in error


def test_subscribe_event_strings_uses_string_topic():
    calls = []

    class FakeNode:
        def create_subscription(self, message_type, topic, callback, depth):
            calls.append((message_type, topic, callback, depth))
            return object()

    callback = object()
    node = FakeNode()
    subscription = monitor.subscribe_event_strings(
        node, '/events', callback, depth=5)
    assert subscription is not None
    assert calls == [(String, '/events', callback, 5)]
