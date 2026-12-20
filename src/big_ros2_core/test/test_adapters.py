import pytest

from big_ros2_core.adapters import (
    AdapterLoadError,
    AdapterNotFoundError,
    RobotAdapterSpec,
    list_adapters,
    resolve_adapter,
)


class EntryPoint:
    def __init__(self, name, factory):
        self.name = name
        self._factory = factory

    def load(self):
        return self._factory


def spec(adapter_id='generic', mode='sim'):
    return RobotAdapterSpec(
        id=adapter_id, mode=mode, launch_package='generic_package',
        launch_file='bringup.launch.py', supports_world=True,
        supports_headless=True,
    )


def test_resolve_loads_only_the_matching_entry_point(monkeypatch):
    calls = []

    def good():
        calls.append('good')
        return spec()

    def broken():
        calls.append('broken')
        raise RuntimeError('broken plugin')

    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('broken', broken), EntryPoint('generic', good)])
    assert resolve_adapter('generic') == spec()
    assert calls == ['good']


def test_resolve_reports_matching_plugin_failure(monkeypatch):
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('generic', lambda: (_ for _ in ()).throw(RuntimeError('bad describe')))])
    with pytest.raises(AdapterLoadError, match='generic.*bad describe'):
        resolve_adapter('generic')


def test_missing_adapter_lists_other_valid_ids(monkeypatch):
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('generic', lambda: spec())])
    with pytest.raises(AdapterNotFoundError, match='generic'):
        resolve_adapter('missing')


def test_list_skips_invalid_entries_but_reports_stderr(monkeypatch, capsys):
    entries = [
        EntryPoint('good', lambda: spec('good')),
        EntryPoint('raises', lambda: (_ for _ in ()).throw(RuntimeError('bad'))),
        EntryPoint('wrong_type', lambda: object()),
        EntryPoint('id_mismatch', lambda: spec('other')),
        EntryPoint('bad_mode', lambda: spec('bad_mode', mode='auto')),
    ]
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: entries)
    assert set(list_adapters()) == {'good'}
    errors = capsys.readouterr().err
    for name in ('raises', 'wrong_type', 'id_mismatch', 'bad_mode'):
        assert name in errors


def test_adapter_defaults_and_frozen_spec():
    value = spec()
    assert value.standard_args == ('use_sim_time', 'x_pose', 'y_pose', 'z_pose', 'yaw')
    with pytest.raises((AttributeError, TypeError)):
        value.id = 'changed'


def spec_with_standard_args(names):
    return RobotAdapterSpec(
        id='generic', mode='sim', launch_package='generic_package',
        launch_file='bringup.launch.py', standard_args=names)


def test_unknown_standard_argument_names_are_rejected(monkeypatch):
    """bringup 只传 spec 里声明了的标准参数：写错的名字会被静默跳过，所以必须在加载期拦住。"""
    for names in (('x_pose', 'use_sim_tim'), ('x_pose', 'world'), ('x_pose', '')):
        monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
            EntryPoint('generic', lambda: spec_with_standard_args(names))])
        with pytest.raises(AdapterLoadError, match='standard_args') as caught:
            resolve_adapter('generic')
        assert 'generic' in str(caught.value), names


def test_standard_arguments_may_be_declared_as_a_subset(monkeypatch):
    subset = spec_with_standard_args(('x_pose', 'yaw'))
    monkeypatch.setattr('big_ros2_core.adapters._entry_points', lambda: [
        EntryPoint('generic', lambda: subset)])
    assert resolve_adapter('generic') == subset
