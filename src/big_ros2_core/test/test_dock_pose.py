import pytest

from big_ros2_core.dock_pose import DockPose, DockPoseError, launch_value, load_dock_pose


def test_load_dock_pose_requires_an_explicit_path_and_returns_floats(tmp_path):
    path = tmp_path / 'dock.yaml'
    path.write_text('x: 1\ny: 2.5\nyaw: -0.5\n', encoding='utf-8')
    assert load_dock_pose(path) == DockPose(x=1.0, y=2.5, yaw=-0.5)


@pytest.mark.parametrize(('text', 'reason'), [
    ('x: 1\n', '缺少键'),
    ('x: true\ny: 0\nyaw: 0\n', '有限数字'),
    ('x: .inf\ny: 0\nyaw: 0\n', '有限数字'),
    ('x: 1\ny: 0\nyaw: 0\nz: 0\n', '未知字段'),
    ('- 1\n', '映射'),
])
def test_bad_dock_file_is_rejected(tmp_path, text, reason):
    path = tmp_path / 'dock.yaml'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(DockPoseError, match=reason):
        load_dock_pose(path)


def test_missing_dock_file_is_an_explicit_error(tmp_path):
    with pytest.raises(DockPoseError, match='读取失败'):
        load_dock_pose(tmp_path / 'missing.yaml')


def test_launch_value_keeps_full_precision_with_at_least_two_decimals():
    assert launch_value(9.4) == '9.40'
    assert launch_value(0.0) == '0.00'
    assert launch_value(-2.0) == '-2.00'
    assert launch_value(0.3) == '0.30'
    assert launch_value(-1.5707963) == '-1.5707963'
    assert launch_value(1e-05) == '0.000010000'
