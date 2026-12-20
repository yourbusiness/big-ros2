"""Measurement providers for static and deterministically generated readings."""
import random
from typing import Protocol


class MeasurementProvider(Protocol):
    def lookup(self, waypoint) -> dict: ...

    def report_fields(self, waypoint, run_id: str) -> dict: ...


class TableMeasurements:
    def __init__(self, data):
        self._data = data

    def lookup(self, waypoint):
        return dict(self._data.get(waypoint.name, {}))

    def report_fields(self, waypoint, run_id):
        return {
            key: value for key, value in self.lookup(waypoint).items()
            if key not in ('illumination_lux', 'ranges')
        }


class SyntheticMeasurements(TableMeasurements):
    def report_fields(self, waypoint, run_id):
        if waypoint.name not in self._data:
            return {}
        raw = self.lookup(waypoint)
        result = {
            key: value for key, value in raw.items()
            if key not in ('illumination_lux', 'ranges')
        }
        rng = random.Random(f'{run_id}:{waypoint.name}')
        for key, value in raw.get('ranges', {}).items():
            result[key] = round(
                rng.uniform(value['min'], value['max']), value['digits'])
        result['simulated'] = True
        return result


class NoMeasurements:
    def lookup(self, waypoint):
        return {}

    def report_fields(self, waypoint, run_id):
        return {}
