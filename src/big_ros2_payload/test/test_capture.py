from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

from big_ros2_core.sampler import PoseLookup
from big_ros2_core.task_config import CapturePolicy, Waypoint
from big_ros2_payload.capture import CameraCapture, NoCapture
from big_ros2_payload.conditions import CaptureResult


WP = Waypoint('p1', 'camera', 1.0, 2.0, 0.0, ('capture',))
PROFILE = SimpleNamespace(frames=SimpleNamespace(map='map', base='base_link'))
TASK = SimpleNamespace(policy=SimpleNamespace(capture=CapturePolicy(image_timeout_s=5.0)))
POSE = {
    'frame_id': 'map', 'x': 1.0, 'y': 2.0,
    'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
}


class Image:
    width = 1
    height = 1
    step = 3
    encoding = 'rgb8'
    data = bytes([10, 20, 30])


UNSET = object()


class FakeSampler:
    def __init__(self, image=UNSET, age=None, pose=POSE, error=None):
        self.image = Image() if image is UNSET else image
        self.age = age
        self.pose = pose
        self.error = error
        self.fresh_timeouts = []
        self.pose_queries = []

    def linear_speed(self):
        return 0.01

    def angular_speed(self):
        return -0.02

    def image_fresh(self, timeout_s):
        self.fresh_timeouts.append(timeout_s)
        return self.age is not None and self.age <= timeout_s

    def image_age(self):
        return self.age

    def latest_image(self):
        return self.image

    def battery_percent(self):
        return None

    def lookup_pose(self, map_frame, base_frame, timeout_s=3.0):
        self.pose_queries.append((map_frame, base_frame, timeout_s))
        return PoseLookup(self.pose, self.error)


def camera_provider():
    return CameraCapture(PROFILE, TASK)


def test_successful_capture_saves_png_and_returns_metadata(tmp_path):
    sampler = FakeSampler(age=1.0)
    result = camera_provider().capture(WP, 2.0, sampler, {'value': 3}, tmp_path)
    assert result.ok and result.error is None
    assert result.photo == 'images/p1.png'
    assert (tmp_path / result.photo).read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
    assert result.actual_pose == POSE
    assert datetime.fromisoformat(result.timestamp).tzinfo is not None
    assert sampler.pose_queries == [('map', 'base_link', 3.0)]


def test_stale_or_missing_image_is_never_saved(tmp_path):
    for sampler in (FakeSampler(age=6.0), FakeSampler(age=None), FakeSampler(image=None, age=1.0)):
        result = camera_provider().capture(WP, 1.0, sampler, {}, tmp_path)
        assert isinstance(result, CaptureResult)
        assert not result.ok and result.error == '拍照时没有新鲜相机图像'
        assert not (tmp_path / 'images' / 'p1.png').exists()
        assert sampler.pose_queries == []


def test_tf_failure_returns_error_without_saving(tmp_path):
    sampler = FakeSampler(age=1.0, pose=None, error='TF unavailable')
    result = camera_provider().capture(WP, 1.0, sampler, {}, tmp_path)
    assert not result.ok and 'TF unavailable' in result.error
    assert result.photo is None and result.actual_pose is None
    assert not (tmp_path / 'images' / 'p1.png').exists()


def test_unsupported_encoding_returns_capture_error(tmp_path):
    image = Image()
    image.encoding = 'yuv422'
    result = camera_provider().capture(WP, 1.0, FakeSampler(image=image, age=0.0), {}, tmp_path)
    assert not result.ok and '不支持' in result.error
    assert result.photo is None


def test_unexpected_sampling_and_io_errors_are_returned(tmp_path, monkeypatch):
    class BrokenSampler(FakeSampler):
        def image_age(self):
            raise RuntimeError('sampler failed')

    result = camera_provider().capture(WP, 1.0, BrokenSampler(age=0.0), {}, tmp_path)
    assert not result.ok and 'sampler failed' in result.error

    def fail_save(*_args, **_kwargs):
        raise OSError('disk full')

    monkeypatch.setattr('big_ros2_payload.capture.save_image_png', fail_save)
    result = camera_provider().capture(WP, 1.0, FakeSampler(age=0.0), {}, tmp_path)
    assert not result.ok and 'disk full' in result.error


def test_capture_none_has_explicit_unsupported_capture(tmp_path):
    provider = NoCapture(TASK)
    assert provider.supports_capture is False
    result = provider.capture(WP, 1.0, FakeSampler(age=0.0), {}, tmp_path)
    assert not result.ok and result.error == 'capture provider 不可用'


def test_condition_sampling_uses_optional_illumination_and_image_timeout():
    for provider in (camera_provider(), NoCapture(TASK)):
        sampler = FakeSampler(age=2.0)
        sample = provider.sample_conditions(WP, 1.5, sampler, {})
        assert sample.linear_speed == 0.01 and sample.angular_speed == -0.02
        assert sample.illumination_lux is None and sample.exposure_gain == 1.5
        assert sample.image_ready is (provider.supports_capture and True)
        assert sampler.fresh_timeouts == ([5.0] if provider.supports_capture else [])
        sample = provider.sample_conditions(WP, 1.0, sampler, {'illumination_lux': 80.0})
        assert sample.illumination_lux == 80.0
