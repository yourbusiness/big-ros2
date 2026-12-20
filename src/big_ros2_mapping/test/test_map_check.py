"""map_check：PGM/YAML 地图检查与 site task 点位空闲格检查。"""
from pathlib import Path
from types import SimpleNamespace

import pytest

from big_ros2_core.errors import SiteConfigError
from big_ros2_mapping import map_check


def write_pgm(path: Path, width: int, height: int, pixels: bytes) -> None:
    path.write_bytes(b'P5\n%d %d\n255\n' % (width, height) + pixels)


def write_map(tmp_path: Path, width=10, height=10, pixels=None, image='map.pgm'):
    if pixels is None:
        pixels = bytes([254]) * (width * height)
    yaml_path = tmp_path / 'map.yaml'
    yaml_path.write_text(
        'image: map.pgm\n'
        'mode: trinary\n'
        'resolution: 1.0\n'
        'origin: [0.0, 0.0, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n'.replace('image: map.pgm', f'image: {image}'),
        encoding='utf-8',
    )
    write_pgm(tmp_path / image, width, height, pixels)
    return yaml_path


def fake_site(waypoints, charging=None, with_task=True):
    if not with_task:
        return SimpleNamespace(task=None)
    wps = tuple(
        SimpleNamespace(name=name, x=x, y=y) for name, x, y in waypoints)
    cp = (
        SimpleNamespace(name=charging[0], x=charging[1], y=charging[2])
        if charging else None)
    return SimpleNamespace(task=SimpleNamespace(
        frame_id='map', waypoints=wps, charging_point=cp))


def test_read_pgm_parses_header_and_pixels(tmp_path):
    path = tmp_path / 'tiny.pgm'
    pixels = bytes([254, 0, 205, 254, 254, 0])
    write_pgm(path, 3, 2, pixels)
    width, height, maxval, parsed = map_check.read_pgm(path)
    assert (width, height, maxval) == (3, 2, 255)
    assert parsed == pixels


def test_main_all_points_free_and_charging_checked(tmp_path, monkeypatch, capsys):
    map_yaml = write_map(tmp_path)
    site = fake_site([('a', 1.5, 1.5), ('b', 5.5, 5.5)], ('charger', 2.5, 2.5))
    monkeypatch.setattr(map_check, 'load_site_and_profile', lambda ref: site)
    code = map_check.main([str(map_yaml), '--site', 'site.yaml'])
    output = capsys.readouterr().out
    assert code == 0
    assert 'a' in output and 'b' in output and 'charger' in output
    assert '所有点位在空闲格' in output


def test_main_detects_occupied_out_of_map_and_charging_point(
        tmp_path, monkeypatch, capsys):
    width = height = 10
    pixels = bytearray([254]) * (width * height)
    pixels[4 * width + 5] = 0  # (5.5, 5.5)
    map_yaml = write_map(tmp_path, width, height, bytes(pixels))
    site = fake_site(
        [('blocked', 5.5, 5.5), ('outside', 20.0, 20.0)],
        ('charger', 5.5, 5.5))
    monkeypatch.setattr(map_check, 'load_site_and_profile', lambda ref: site)
    code = map_check.main([str(map_yaml), '--site', 'site.yaml'])
    output = capsys.readouterr().out
    assert code == 1
    assert 'NOT_FREE' in output and 'OUT_OF_MAP' in output
    assert 'charger' in output


def test_main_without_task_skips_point_checks(tmp_path, monkeypatch, capsys):
    map_yaml = write_map(tmp_path)
    monkeypatch.setattr(
        map_check, 'load_site_and_profile',
        lambda ref: fake_site([], with_task=False))
    code = map_check.main([str(map_yaml), '--site', 'site.yaml'])
    output = capsys.readouterr().out
    assert code == 0
    assert '未配置点位，跳过点位检查' in output


def test_main_rejects_bad_map_and_site(tmp_path, monkeypatch, capsys):
    map_yaml = write_map(tmp_path, image='map.pgm')
    (tmp_path / 'map.pgm').write_text('not a pgm')
    monkeypatch.setattr(
        map_check, 'load_site_and_profile', lambda ref: fake_site([]))
    assert map_check.main([str(map_yaml), '--site', 'site.yaml']) == 2

    def fail(ref):
        raise SiteConfigError('missing site')

    monkeypatch.setattr(map_check, 'load_site_and_profile', fail)
    map_yaml = write_map(tmp_path)
    assert map_check.main([str(map_yaml), '--site', 'missing.yaml']) == 2


def test_main_requires_site_argument(tmp_path):
    map_yaml = write_map(tmp_path)
    assert map_check.main([str(map_yaml)]) == 2
