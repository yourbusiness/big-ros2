import pytest
import yaml

from big_ros2_core.task_config import (
    TaskConfigError,
    load_measurements,
    load_task_config,
)


def write_task(tmp_path):
    path = tmp_path / 'task.yaml'
    path.write_text(yaml.safe_dump({
        'name': 'task', 'frame_id': 'map',
        'waypoints': [
            {'name': 'a', 'pose': {'x': 0, 'y': 0, 'yaw': 0}},
            {'name': 'b', 'pose': {'x': 1, 'y': 1, 'yaw': 0}},
        ],
    }), encoding='utf-8')
    return load_task_config(path)


def write_measurements(tmp_path, data, provider='synthetic'):
    path = tmp_path / 'measurements.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return load_measurements(path, write_task(tmp_path), provider)


def valid_measurements():
    return {
        'a': {
            'illumination_lux': 300,
            'temperature_c': 40.2,
            'ranges': {'vibration': {'min': 1, 'max': 2, 'digits': 3}},
        },
        'b': {'illumination_lux': 200, 'ranges': {}},
    }


def test_table_and_synthetic_shapes_load(tmp_path):
    table = valid_measurements()
    for entry in table.values():
        del entry['ranges']
    loaded = write_measurements(tmp_path, table, provider='table')
    assert loaded['a']['illumination_lux'] == 300.0
    synthetic = write_measurements(tmp_path, valid_measurements())
    assert synthetic['a']['ranges']['vibration']['min'] == 1.0


def test_measurements_must_cover_every_waypoint(tmp_path):
    data = valid_measurements()
    del data['b']
    with pytest.raises(TaskConfigError, match='覆盖'):
        write_measurements(tmp_path, data)


@pytest.mark.parametrize('key', ['ranges', 'simulated'])
def test_reserved_static_fields_cannot_conflict(tmp_path, key):
    data = valid_measurements()
    if key == 'ranges':
        data['a']['ranges'] = {'temperature_c': {'min': 0, 'max': 1, 'digits': 1}}
    else:
        data['a']['simulated'] = False
    with pytest.raises(TaskConfigError, match='冲突|保留'):
        write_measurements(tmp_path, data)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), True, 'bright'])
def test_illumination_must_be_finite_number(tmp_path, value):
    data = valid_measurements()
    data['a']['illumination_lux'] = value
    with pytest.raises(TaskConfigError, match='illumination_lux'):
        write_measurements(tmp_path, data)


def test_range_bounds_digits_and_static_scalars_are_validated(tmp_path):
    data = valid_measurements()
    data['a']['ranges']['vibration']['min'] = 3
    with pytest.raises(TaskConfigError, match='min'):
        write_measurements(tmp_path, data)
    data = valid_measurements()
    data['a']['ranges']['vibration']['digits'] = -1
    with pytest.raises(TaskConfigError, match='digits'):
        write_measurements(tmp_path, data)
    data = valid_measurements()
    data['a']['bad_static'] = [1, 2]
    with pytest.raises(TaskConfigError, match='标量'):
        write_measurements(tmp_path, data)


def test_table_rejects_synthetic_ranges_and_none_is_not_a_file_provider(tmp_path):
    with pytest.raises(TaskConfigError, match='ranges'):
        write_measurements(tmp_path, valid_measurements(), provider='table')
    with pytest.raises(TaskConfigError, match='provider'):
        write_measurements(tmp_path, valid_measurements(), provider='none')
