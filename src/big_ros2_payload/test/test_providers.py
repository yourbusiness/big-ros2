import ast
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from big_ros2_core.robot_profile import ProviderSelection
from big_ros2_core.task_config import (
    CapturePolicy,
    LowBatteryPolicy,
    Waypoint,
    load_measurements,
)
from big_ros2_payload.battery import NoBattery, ScriptedBattery, TopicBattery
from big_ros2_payload.capture import CameraCapture, NoCapture
from big_ros2_payload.charging import ManualCharging, TimedCharging
from big_ros2_payload.measurements import NoMeasurements, SyntheticMeasurements, TableMeasurements
from big_ros2_payload.providers import PayloadConfigError, build_payload


WP = Waypoint('p1', '', 0.0, 0.0, 0.0, ('capture',))
TASK = SimpleNamespace(
    waypoints=(WP,),
    policy=SimpleNamespace(
        capture=CapturePolicy(),
        low_battery=LowBatteryPolicy('p1', 15.0, 20.0),
    ),
)


def profile(capture='camera_topic', measurements='synthetic',
            battery='scripted', charging='timed'):
    return SimpleNamespace(
        frames=SimpleNamespace(map='map', base='base_link'),
        runtime=SimpleNamespace(providers=ProviderSelection(
            capture, measurements, battery, charging)),
    )


def write_measurements(tmp_path, synthetic=True):
    path = tmp_path / 'measurements.yaml'
    entry = {'illumination_lux': 200.0, 'device_label': 'pump'}
    if synthetic:
        entry['ranges'] = {'value': {'min': 1.0, 'max': 2.0, 'digits': 2}}
    path.write_text(yaml.safe_dump({'p1': entry}), encoding='utf-8')
    return path


def loaded_site(tmp_path, synthetic=True):
    """加载 site 之后的样子：measurements 是路径，measurement_values 是解析过的数据。"""
    path = write_measurements(tmp_path, synthetic=synthetic)
    provider = 'synthetic' if synthetic else 'table'
    return SimpleNamespace(
        measurements=path,
        measurement_values=load_measurements(path, TASK, provider))


def test_factory_returns_four_selected_providers(tmp_path):
    site = loaded_site(tmp_path)
    bundle = build_payload(profile(), site, TASK, object())
    assert isinstance(bundle.capture, CameraCapture)
    assert isinstance(bundle.measurements, SyntheticMeasurements)
    assert isinstance(bundle.battery, ScriptedBattery)
    assert isinstance(bundle.charging, TimedCharging)
    assert bundle.measurements.report_fields(WP, 'run')['simulated'] is True


def test_factory_supports_table_topic_and_manual(tmp_path):
    site = loaded_site(tmp_path, synthetic=False)
    sampler = SimpleNamespace(battery_percent=lambda: 80.0)
    bundle = build_payload(
        profile(measurements='table', battery='battery_topic', charging='manual'),
        site, TASK, sampler)
    assert isinstance(bundle.measurements, TableMeasurements)
    assert isinstance(bundle.battery, TopicBattery)
    assert bundle.battery.sample(WP) == 80.0
    assert isinstance(bundle.charging, ManualCharging)


def test_factory_supports_all_none_providers():
    bundle = build_payload(
        profile(capture='none', measurements='none', battery='none'),
        SimpleNamespace(measurements=None, measurement_values=None), TASK, object())
    assert isinstance(bundle.capture, NoCapture)
    assert isinstance(bundle.measurements, NoMeasurements)
    assert isinstance(bundle.battery, NoBattery)
    assert bundle.capture.supports_capture is False


def test_factory_rejects_docking_and_unknown_provider(tmp_path):
    site = loaded_site(tmp_path)
    with pytest.raises(PayloadConfigError, match='docking.*未实现'):
        build_payload(profile(charging='docking'), site, TASK, object())
    with pytest.raises(PayloadConfigError, match='未知 capture provider'):
        build_payload(profile(capture='bad'), site, TASK, object())


def test_factory_requires_measurements_path_for_file_providers():
    with pytest.raises(PayloadConfigError, match='measurements'):
        build_payload(profile(), SimpleNamespace(measurements=None), TASK, object())


def test_factory_reuses_measurements_parsed_by_site_loading(monkeypatch):
    """measurements.yaml 只在加载 site 时读一次；build_payload 不再碰文件。"""
    site = SimpleNamespace(
        measurements='/must/not/be/read.yaml',
        measurement_values={WP.name: {'illumination_lux': 300.0, 'ranges': {}}})
    monkeypatch.setattr(
        'big_ros2_core.task_config.load_measurements',
        lambda *args: pytest.fail('build_payload 不应该再读 measurements 文件'))
    bundle = build_payload(profile(), site, TASK, object())
    assert bundle.measurements.lookup(WP)['illumination_lux'] == 300.0


def test_payload_production_modules_have_no_ros_or_engine_dependency():
    package = Path(__file__).resolve().parents[1] / 'big_ros2_payload'
    forbidden = {'rclpy', 'sensor_msgs', 'geometry_msgs', 'big_ros2_patrol'}
    for path in package.glob('*.py'):
        tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                roots = {alias.name.split('.')[0] for alias in node.names}
            elif isinstance(node, ast.ImportFrom):
                roots = {(node.module or '').split('.')[0]}
            else:
                continue
            assert roots.isdisjoint(forbidden), f'{path}: {roots & forbidden}'
        text = path.read_text(encoding='utf-8').lower()
        assert 'go2' not in text and 'go2_factory' not in text
