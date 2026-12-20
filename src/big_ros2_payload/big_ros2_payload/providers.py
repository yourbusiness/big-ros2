"""Construct the four payload providers selected by a validated robot profile."""
from dataclasses import dataclass

from big_ros2_core.errors import ConfigError
from big_ros2_core.task_config import load_measurements

from .battery import NoBattery, ScriptedBattery, TopicBattery
from .capture import CameraCapture, NoCapture
from .charging import ManualCharging, TimedCharging
from .measurements import NoMeasurements, SyntheticMeasurements, TableMeasurements


class PayloadConfigError(ConfigError):
    pass


@dataclass(frozen=True)
class PayloadBundle:
    capture: object
    measurements: object
    battery: object
    charging: object


def _capture(provider_id, profile, task):
    if provider_id == 'camera_topic':
        return CameraCapture(profile, task)
    if provider_id == 'none':
        return NoCapture(task)
    raise PayloadConfigError(f'未知 capture provider: {provider_id}')


def _measurements(provider_id, site, task):
    if provider_id == 'none':
        return NoMeasurements()
    if provider_id not in ('table', 'synthetic'):
        raise PayloadConfigError(f'未知 measurements provider: {provider_id}')
    if site.measurements is None:
        raise PayloadConfigError(
            f'measurements provider={provider_id} 需要 site.measurements 文件')
    data = load_measurements(site.measurements, task, provider_id)
    cls = TableMeasurements if provider_id == 'table' else SyntheticMeasurements
    return cls(data)


def _battery(provider_id, task, sampler):
    if provider_id == 'scripted':
        return ScriptedBattery(task)
    if provider_id == 'battery_topic':
        return TopicBattery(sampler)
    if provider_id == 'none':
        return NoBattery()
    raise PayloadConfigError(f'未知 battery provider: {provider_id}')


def _charging(provider_id):
    if provider_id == 'timed':
        return TimedCharging()
    if provider_id == 'manual':
        return ManualCharging()
    if provider_id == 'docking':
        raise PayloadConfigError('charging provider=docking 尚未实现（M4）')
    raise PayloadConfigError(f'未知 charging provider: {provider_id}')


def build_payload(profile, site, task, sampler):
    providers = profile.runtime.providers
    return PayloadBundle(
        capture=_capture(providers.capture, profile, task),
        measurements=_measurements(providers.measurements, site, task),
        battery=_battery(providers.battery, task, sampler),
        charging=_charging(providers.charging),
    )
