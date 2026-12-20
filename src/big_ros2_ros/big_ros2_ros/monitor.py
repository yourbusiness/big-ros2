"""Generic ROS monitoring helpers: TF pose snapshots and event subscriptions."""
from dataclasses import dataclass

from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from big_ros2_core.pose_utils import quaternion_to_yaw


@dataclass(frozen=True)
class PoseSnapshot:
    x: float
    y: float
    yaw: float


class PoseReader:
    """Owns the tf2 buffer/listener and reads poses on the executor thread."""

    def __init__(self, node):
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def lookup(self, map_frame, base_frame):
        try:
            transform = self._buffer.lookup_transform(
                map_frame, base_frame, Time())
        except TransformException as exc:
            return None, str(exc)
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = quaternion_to_yaw(
            (rotation.x, rotation.y, rotation.z, rotation.w))
        return PoseSnapshot(
            x=translation.x, y=translation.y, yaw=yaw), None


def subscribe_event_strings(node, topic, callback, depth=10):
    return node.create_subscription(String, topic, callback, depth)
