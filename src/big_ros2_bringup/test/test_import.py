import importlib


def test_package_importable():
    assert importlib.import_module('big_ros2_bringup').__name__ == 'big_ros2_bringup'
