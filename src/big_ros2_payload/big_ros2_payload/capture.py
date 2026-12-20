"""Capture providers that consume Sampler snapshots and return typed results."""
from datetime import datetime, timezone
from pathlib import Path
from typing import Protocol

from .conditions import CaptureResult, ConditionSample
from .image_io import save_image_png


class CaptureProvider(Protocol):
    supports_capture: bool

    def sample_conditions(self, waypoint, gain, sampler, measurement_fields):
        ...

    def capture(self, waypoint, gain, sampler, measurement_fields, run_dir: Path):
        ...


def _condition_sample(task, waypoint, gain, sampler, measurement_fields, use_camera):
    return ConditionSample(
        linear_speed=sampler.linear_speed(),
        angular_speed=sampler.angular_speed(),
        image_ready=(
            sampler.image_fresh(task.policy.capture.image_timeout_s)
            if use_camera else False
        ),
        illumination_lux=measurement_fields.get('illumination_lux'),
        exposure_gain=gain,
    )


class CameraCapture:
    supports_capture = True

    def __init__(self, profile, task):
        self._map_frame = profile.frames.map
        self._base_frame = profile.frames.base
        self._task = task
        self._image_timeout_s = task.policy.capture.image_timeout_s

    def sample_conditions(self, waypoint, gain, sampler, measurement_fields):
        return _condition_sample(
            self._task, waypoint, gain, sampler, measurement_fields, True)

    def capture(self, waypoint, gain, sampler, measurement_fields, run_dir):
        try:
            age = sampler.image_age()
            image = sampler.latest_image() if age is not None else None
            if age is None or age > self._image_timeout_s or image is None:
                return CaptureResult(ok=False, error='拍照时没有新鲜相机图像')
            lookup = sampler.lookup_pose(self._map_frame, self._base_frame)
            if lookup.pose is None:
                reason = lookup.error or '未知 TF 错误'
                return CaptureResult(ok=False, error=f'拍照时无法获取实际位姿: {reason}')
            destination = Path(run_dir) / 'images' / f'{waypoint.name}.png'
            save_image_png(image, destination, exposure_gain=gain)
            return CaptureResult(
                ok=True,
                photo=destination.relative_to(Path(run_dir)).as_posix(),
                actual_pose=lookup.pose,
                timestamp=datetime.now(timezone.utc).isoformat(),
            )
        except Exception as exc:  # Provider boundary: engine records and retries failure.
            return CaptureResult(ok=False, error=f'{type(exc).__name__}: {exc}')


class NoCapture:
    supports_capture = False

    def __init__(self, task):
        self._task = task

    def sample_conditions(self, waypoint, gain, sampler, measurement_fields):
        return _condition_sample(
            self._task, waypoint, gain, sampler, measurement_fields, False)

    def capture(self, waypoint, gain, sampler, measurement_fields, run_dir):
        return CaptureResult(ok=False, error='capture provider 不可用')
