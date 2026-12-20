import pytest

from geometry_msgs.msg import PoseStamped
from big_ros2_core.pose_utils import quaternion_to_yaw
from big_ros2_core.task_config import Waypoint
from big_ros2_ros.pose_utils import waypoint_to_pose_stamped


def test_waypoint_to_pose_stamped_populates_frame_position_and_quaternion():
    waypoint = Waypoint('p1', '', 1.25, -2.5, 1.2, ())
    pose = waypoint_to_pose_stamped(waypoint, 'site_map')
    assert isinstance(pose, PoseStamped)
    assert pose.header.frame_id == 'site_map'
    assert pose.pose.position.x == 1.25
    assert pose.pose.position.y == -2.5
    assert pose.pose.position.z == 0.0
    assert pose.pose.orientation.x == 0.0
    assert pose.pose.orientation.y == 0.0
    orientation = pose.pose.orientation
    assert quaternion_to_yaw((orientation.x, orientation.y, orientation.z, orientation.w)) == pytest.approx(1.2)
