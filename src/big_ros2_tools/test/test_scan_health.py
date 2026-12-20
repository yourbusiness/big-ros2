"""scan_health summary/resolution tests and health_snapshot CLI smoke tests."""
from pathlib import Path
import subprocess
from types import SimpleNamespace

import pytest

from big_ros2_core.errors import ConfigError
from big_ros2_tools import scan_health

PKG = Path(__file__).resolve().parents[1]
SNAPSHOT = PKG / 'scripts' / 'health_snapshot.sh'


def make_scan(ranges, *, frame='lidar', range_min=0.1, range_max=10.0):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        ranges=ranges,
        range_min=range_min,
        range_max=range_max,
        angle_min=-1.0,
        angle_max=1.0,
        angle_increment=0.1,
    )


def test_summarize_and_format_scan():
    summary = scan_health.summarize_scan(
        make_scan([float('inf'), 0.05, 1.0, 2.0, 11.0]))
    assert summary['frame_id'] == 'lidar'
    assert summary['points'] == 5
    assert summary['finite'] == 4
    assert summary['valid'] == 2
    assert summary['distance_min'] == 1.0
    assert summary['distance_max'] == 2.0
    assert summary['distance_avg'] == 1.5
    text = scan_health.format_summary(summary)
    assert 'frame_id        = lidar' in text
    assert 'valid           = 2' in text
    assert 'distance avg    = 1.500 m' in text


def test_format_scan_without_valid_ranges():
    summary = scan_health.summarize_scan(make_scan([float('inf'), 0.0]))
    assert summary['valid'] == 0
    assert '无有效距离' in scan_health.format_summary(summary)


def test_resolve_topic_from_explicit_topic_or_site(monkeypatch):
    args = SimpleNamespace(topic='/laser', site=None)
    assert scan_health.resolve_topic(args, env={}) == ('/laser', False)

    args = SimpleNamespace(topic=None, site='/tmp/site.yaml')
    fake_site = SimpleNamespace(
        profile=SimpleNamespace(
            use_sim_time=True,
            topics=SimpleNamespace(scan='/lidar/scan')))
    monkeypatch.setattr(
        scan_health, 'load_site_and_profile', lambda _: fake_site)
    assert scan_health.resolve_topic(args, env={}) == ('/lidar/scan', True)

    with pytest.raises(ConfigError, match='--topic'):
        scan_health.resolve_topic(SimpleNamespace(topic=None, site=None), env={})


def test_health_snapshot_help_needs_no_ros():
    proc = subprocess.run(
        ['bash', str(SNAPSHOT), '--help'],
        env={'PATH': '/usr/bin:/bin', 'HOME': '/tmp'},
        capture_output=True, text=True, timeout=15)
    assert proc.returncode == 0, proc.stderr
    assert '用法' in proc.stdout
