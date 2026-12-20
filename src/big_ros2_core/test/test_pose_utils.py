import math

from big_ros2_core.pose_utils import quaternion_to_yaw, yaw_to_quaternion


def test_yaw_to_quaternion_uses_planar_rotation():
    assert yaw_to_quaternion(0.0) == (0.0, 0.0, 0.0, 1.0)
    x, y, z, w = yaw_to_quaternion(math.pi / 2)
    assert x == 0.0 and y == 0.0
    assert math.isclose(z, math.sqrt(0.5))
    assert math.isclose(w, math.sqrt(0.5))


def test_quaternion_to_yaw_round_trip():
    for yaw in (-math.pi, -1.2, 0.0, 1.2, math.pi):
        quaternion = yaw_to_quaternion(yaw)
        assert math.isclose(quaternion_to_yaw(quaternion), yaw, abs_tol=1e-9)
