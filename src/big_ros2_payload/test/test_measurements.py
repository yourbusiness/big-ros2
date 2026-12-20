import random

import pytest

from big_ros2_core.task_config import Waypoint
from big_ros2_payload.measurements import (
    NoMeasurements,
    SyntheticMeasurements,
    TableMeasurements,
)


WP = Waypoint('p1', 'meter', 1.0, 2.0, 0.0, ('capture',))
DATA = {
    'p1': {
        'illumination_lux': 250.0,
        'device_label': 'pump',
        'ranges': {
            'temperature_c': {'min': 30.0, 'max': 40.0, 'digits': 2},
            'pressure_mpa': {'min': 0.4, 'max': 0.6, 'digits': 3},
        },
    },
}


def test_table_lookup_returns_raw_copy_and_report_filters_illumination():
    provider = TableMeasurements(DATA)
    raw = provider.lookup(WP)
    assert raw == DATA['p1'] and raw is not DATA['p1']
    raw['device_label'] = 'changed'
    assert provider.lookup(WP)['device_label'] == 'pump'
    assert provider.report_fields(WP, 'run-1') == {'device_label': 'pump'}


def test_synthetic_is_deterministic_and_filters_internal_fields():
    provider = SyntheticMeasurements(DATA)
    first = provider.report_fields(WP, 'run-7')
    assert first == provider.report_fields(WP, 'run-7')
    assert first['simulated'] is True
    assert first['device_label'] == 'pump'
    assert 'ranges' not in first and 'illumination_lux' not in first
    rng = random.Random('run-7:p1')
    assert first['temperature_c'] == round(rng.uniform(30.0, 40.0), 2)
    assert first['pressure_mpa'] == round(rng.uniform(0.4, 0.6), 3)


def test_synthetic_run_id_changes_generated_values():
    provider = SyntheticMeasurements(DATA)
    assert provider.report_fields(WP, 'run-a') != provider.report_fields(WP, 'run-b')


def test_synthetic_without_ranges_still_marks_simulated():
    provider = SyntheticMeasurements({'p1': {'illumination_lux': 100.0, 'value': 3}})
    assert provider.report_fields(WP, 'run') == {'value': 3, 'simulated': True}


def test_missing_waypoint_and_none_provider_return_empty_dicts():
    other = Waypoint('other', '', 0.0, 0.0, 0.0, ())
    for provider in (TableMeasurements(DATA), SyntheticMeasurements(DATA), NoMeasurements()):
        assert provider.lookup(other) == {}
        assert provider.report_fields(other, 'run') == {}
    assert NoMeasurements().lookup(WP) == {}
    assert NoMeasurements().report_fields(WP, 'run') == {}


def test_synthetic_present_empty_entry_still_marks_simulated():
    provider = SyntheticMeasurements({'p1': {}})
    assert provider.lookup(WP) == {}
    assert provider.report_fields(WP, 'run') == {'simulated': True}


def test_report_result_is_independent_copy():
    provider = SyntheticMeasurements(DATA)
    result = provider.report_fields(WP, 'run')
    result['device_label'] = 'changed'
    assert provider.report_fields(WP, 'run')['device_label'] == 'pump'
