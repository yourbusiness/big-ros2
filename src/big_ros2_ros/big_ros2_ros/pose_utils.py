"""Convert core waypoints to ROS PoseStamped goals."""
from geometry_msgs.msg import PoseStamped

from big_ros2_core.pose_utils import yaw_to_quaternion


def waypoint_to_pose_stamped(waypoint, frame_id):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = waypoint.x
    pose.pose.position.y = waypoint.y
    pose.pose.position.z = 0.0
    qx, qy, qz, qw = yaw_to_quaternion(waypoint.yaw)
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose
