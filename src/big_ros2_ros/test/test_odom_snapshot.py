"""一帧里程计的位姿与速度快照。"""
import math
import subprocess
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry

from big_ros2_core.pose_utils import yaw_to_quaternion
from big_ros2_ros import odom_snapshot


def odometry(x, y, yaw, linear, angular):
    message = Odometry()
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    qx, qy, qz, qw = yaw_to_quaternion(yaw)
    message.pose.pose.orientation.x = qx
    message.pose.pose.orientation.y = qy
    message.pose.pose.orientation.z = qz
    message.pose.pose.orientation.w = qw
    message.twist.twist.linear.x = linear
    message.twist.twist.angular.z = angular
    return message


def test_format_odom_prints_pose_and_speed():
    line = odom_snapshot.format_odom(
        odometry(1.234, -2.0, math.pi / 2, 0.251, -0.8))
    assert line == ('位姿 x=1.23 m  y=-2.00 m  朝向 90°     '
                    '速度  前进 0.25 m/s  转向 -0.80 rad/s')


def test_format_odom_does_not_print_a_negative_zero_heading():
    """机器人停在 yaw=0 时，四元数算出来的 yaw 常是 -1e-17 这样的数，不能显示成“朝向 -0°”。"""
    line = odom_snapshot.format_odom(odometry(9.40, 2.15, -1e-12, 0.0, 0.0))
    assert '朝向 0°' in line and '-0°' not in line


def test_main_reports_a_missing_stream_without_failing(capsys):
    assert odom_snapshot.main(['/odom_never_published_zz', '--timeout', '0.3']) == 0
    assert '[WARN] 没收到 /odom_never_published_zz' in capsys.readouterr().out


def test_module_prints_one_snapshot_from_a_live_stream():
    topic = '/odom_snapshot_test'
    rclpy.init()
    node = rclpy.create_node('odom_snapshot_test_publisher')
    publisher = node.create_publisher(Odometry, topic, 10)
    stop = threading.Event()

    def publish():
        while not stop.is_set():
            publisher.publish(odometry(3.0, 4.0, 0.0, 0.5, 1.9))
            time.sleep(0.05)

    worker = threading.Thread(target=publish, daemon=True)
    worker.start()
    try:
        proc = subprocess.run(
            [sys.executable, '-m', 'big_ros2_ros.odom_snapshot', topic],
            capture_output=True, encoding='utf-8', errors='replace', timeout=60)
    finally:
        stop.set()
        worker.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == ('位姿 x=3.00 m  y=4.00 m  朝向 0°     '
                                   '速度  前进 0.50 m/s  转向 1.90 rad/s')
