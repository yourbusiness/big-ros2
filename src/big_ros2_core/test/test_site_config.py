import copy

import pytest
import yaml

from big_ros2_core.adapters import RobotAdapterSpec
from big_ros2_core.errors import SiteConfigError
from big_ros2_core.site_config import load_site_and_profile


def profile_data():
    return {
        'name': 'generic', 'mode': 'sim',
        'runtime': {'adapter': 'generic', 'providers': {
            'capture': 'camera_topic', 'measurements': 'synthetic',
            'battery': 'scripted', 'charging': 'timed'}},
        'frames': {'map': 'map', 'odom': 'odom', 'base': 'base',
                   'scan': 'scan', 'camera': 'camera'},
        'topics': {'scan': '/scan', 'odom': '/odom', 'joints': '',
                   'camera': '/image', 'clock': '/clock', 'cmd_vel': '/cmd_vel',
                   'cmd_vel_type': 'Twist', 'battery': ''},
        'sensors': {'map_resolution': 0.05},
        'lidar': {'range_min': 0.1, 'range_max': 10},
        'motion': {'robot_radius': 0.3, 'max_linear_speed_mps': 0.5,
                   'max_angular_speed_rps': 1.0},
        'nav2': {'distro': 'jazzy', 'lifecycle_nodes': ['amcl']},
        'capabilities': {'mapping': True, 'navigation': True,
                         'patrol': True, 'safety': False},
    }


def task_data():
    return {
        'name': 'task', 'frame_id': 'map',
        'waypoints': [
            {'name': 'a', 'pose': {'x': 1, 'y': 1, 'yaw': 0}},
            {'name': 'b', 'pose': {'x': 2, 'y': 2, 'yaw': 0}},
        ],
        'charging_point': {'name': 'dock', 'pose': {'x': 0, 'y': 0, 'yaw': 0}},
        'policy': {'low_battery': {
            'after_waypoint': 'a', 'battery_percent': 15, 'threshold_percent': 20}},
    }


def write_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data), encoding='utf-8')


def make_site(tmp_path, with_task=False):
    site_dir = tmp_path / 'site'
    write_yaml(site_dir / 'profile.yaml', profile_data())
    write_yaml(site_dir / 'dock.yaml', {'x': 0, 'y': 0, 'yaw': 0})
    write_yaml(site_dir / 'slam.yaml', {'slam_toolbox': {'ros__parameters': {
        'map_frame': 'map', 'odom_frame': 'odom', 'base_frame': 'base',
        'scan_topic': '/scan', 'resolution': 0.05}}})
    write_yaml(site_dir / 'world.sdf', {})
    site = {
        'name': 'generic_site', 'mode': 'sim', 'robot_profile': 'profile.yaml',
        'map_yaml': 'map/map.yaml', 'dock_yaml': 'dock.yaml',
        'slam_params': 'slam.yaml', 'world': 'world.sdf',
    }
    if with_task:
        write_yaml(site_dir / 'task.yaml', task_data())
        write_yaml(site_dir / 'measurements.yaml', {
            'a': {'illumination_lux': 300, 'ranges': {}},
            'b': {'illumination_lux': 400, 'ranges': {}},
        })
        site['task_config'] = 'task.yaml'
        site['measurements'] = 'measurements.yaml'
    write_yaml(site_dir / 'site.yaml', site)
    return site_dir / 'site.yaml'


def adapter(mode='sim', supports_world=True):
    return RobotAdapterSpec(
        id='generic', mode=mode, launch_package='generic',
        launch_file='launch.py', supports_world=supports_world)


def load(tmp_path, monkeypatch, with_task=False, spec=None):
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda adapter_id: spec or adapter())
    return load_site_and_profile(str(make_site(tmp_path, with_task)), tmp_path, {})


def test_mapping_site_loads_without_task_or_map(tmp_path, monkeypatch):
    site = load(tmp_path, monkeypatch)
    assert site.task is None and site.task_yaml is None
    assert site.map_name == 'map'
    assert not site.map_yaml.exists()
    with pytest.raises(SiteConfigError, match='task_config'):
        site.require_task()
    with pytest.raises(SiteConfigError, match='正式地图'):
        site.require_map_file()
    site.map_yaml.parent.mkdir()
    site.map_yaml.write_text('image: map.pgm\n', encoding='utf-8')
    assert site.require_map_file() == site.map_yaml


def test_complete_site_loads_task_and_measurements(tmp_path, monkeypatch):
    site = load(tmp_path, monkeypatch, with_task=True)
    assert site.require_task().name == 'task'
    assert site.measurements.is_file()
    assert site.dock.x == 0.0
    assert site.adapter_args == {}
    assert site.rviz.mapping is None


def test_loaded_site_carries_the_parsed_measurements(tmp_path, monkeypatch):
    """measurements.yaml 只在加载 site 时解析一次，结果随 ResolvedSite 带下去。"""
    assert load(tmp_path, monkeypatch, with_task=False).measurement_values is None
    site = load(tmp_path, monkeypatch, with_task=True)
    assert set(site.measurement_values) == {
        waypoint.name for waypoint in site.require_task().waypoints}
    first = site.require_task().waypoints[0].name
    assert site.measurement_values[first]['illumination_lux'] == 300.0


def test_missing_measurements_file_fails_at_load(tmp_path, monkeypatch):
    """文件只读一次：measurements.yaml 不在就在加载 site 时报错，不留到构造 provider 时。"""
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda adapter_id: adapter())
    site_path = make_site(tmp_path, with_task=True)
    (site_path.parent / 'measurements.yaml').unlink()
    with pytest.raises(SiteConfigError, match='measurements'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_adapter_mode_world_slam_and_task_frame_are_cross_checked(tmp_path, monkeypatch):
    with pytest.raises(SiteConfigError, match='mode'):
        load(tmp_path, monkeypatch, spec=adapter(mode='real'))
    with pytest.raises(SiteConfigError, match='world'):
        load(tmp_path / 'world', monkeypatch, spec=adapter(supports_world=False))
    site_path = make_site(tmp_path / 'slam')
    data = yaml.safe_load((site_path.parent / 'slam.yaml').read_text())
    data['slam_toolbox']['ros__parameters']['scan_topic'] = '/wrong'
    write_yaml(site_path.parent / 'slam.yaml', data)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='scan_topic'):
        load_site_and_profile(str(site_path), tmp_path, {})
    site_path = make_site(tmp_path / 'frame', with_task=True)
    data = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    data['frame_id'] = 'other'
    write_yaml(site_path.parent / 'task.yaml', data)
    with pytest.raises(SiteConfigError, match='frame_id'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_map_must_be_direct_child_of_site_map(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    data = yaml.safe_load(site_path.read_text())
    data['map_yaml'] = 'map/nested/map.yaml'
    write_yaml(site_path, data)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='map/'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_real_site_must_not_declare_world(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['mode'] = 'real'
    profile['runtime']['providers'] = {
        'capture': 'camera_topic', 'measurements': 'none',
        'battery': 'none', 'charging': 'manual'}
    write_yaml(site_path.parent / 'profile.yaml', profile)
    site = yaml.safe_load(site_path.read_text())
    site['mode'] = 'real'
    write_yaml(site_path, site)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter('real'))
    with pytest.raises(SiteConfigError, match='world'):
        load_site_and_profile(str(site_path), tmp_path, {})
    del site['world']
    write_yaml(site_path, site)
    assert load_site_and_profile(str(site_path), tmp_path, {}).world is None


def test_teleop_defaults_are_capped_and_explicit_values_checked(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['motion']['max_linear_speed_mps'] = 0.1
    profile['motion']['max_angular_speed_rps'] = 0.2
    write_yaml(site_path.parent / 'profile.yaml', profile)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    loaded = load_site_and_profile(str(site_path), tmp_path, {})
    assert loaded.teleop.linear_speed == 0.1
    assert loaded.teleop.angular_speed == 0.2
    site = yaml.safe_load(site_path.read_text())
    site['teleop'] = {'linear_speed': 0.3}
    write_yaml(site_path, site)
    with pytest.raises(SiteConfigError, match='linear_speed'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_rviz_asset_values_must_be_strings(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    data = yaml.safe_load(site_path.read_text(encoding='utf-8'))
    data['rviz'] = {'mapping': False}
    write_yaml(site_path, data)
    monkeypatch.setattr(
        'big_ros2_core.site_config.resolve_adapter',
        lambda adapter_id: adapter())
    with pytest.raises(SiteConfigError, match='资产路径必须是字符串'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_adapter_args_require_identifier_keys_and_string_values(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    site = yaml.safe_load(site_path.read_text())
    site['adapter_args'] = {'valid': '1', 'not-valid': 'x'}
    write_yaml(site_path, site)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='adapter_args'):
        load_site_and_profile(str(site_path), tmp_path, {})
    site['adapter_args'] = {'valid': 1}
    write_yaml(site_path, site)
    with pytest.raises(SiteConfigError, match='字符串'):
        load_site_and_profile(str(site_path), tmp_path, {})


@pytest.mark.parametrize(('provider_kind', 'provider', 'reason'), [
    ('capture', 'none', 'capture'),
    ('battery', 'none', 'low_battery'),
])
def test_invalid_provider_task_combinations_fail_at_load(
        tmp_path, monkeypatch, provider_kind, provider, reason):
    site_path = make_site(tmp_path, with_task=True)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['runtime']['providers'][provider_kind] = provider
    write_yaml(site_path.parent / 'profile.yaml', profile)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match=reason):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_scripted_battery_requires_low_battery(tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    del task['policy']['low_battery']
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='scripted'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_capture_none_allows_explicit_non_capture_actions_and_subset_conditions(
        tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    profile = yaml.safe_load((site_path.parent / 'profile.yaml').read_text())
    profile['runtime']['providers'].update(capture='none', battery='none')
    write_yaml(site_path.parent / 'profile.yaml', profile)
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    for waypoint in task['waypoints']:
        waypoint['actions'] = ['check_conditions']
    task['policy'].setdefault('capture', {})['conditions'] = [
        'motion_stable', 'illumination_range']
    del task['policy']['low_battery']
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    assert load_site_and_profile(str(site_path), tmp_path, {}).task is not None


def test_illumination_condition_requires_measurement_value(tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    measurements = yaml.safe_load((site_path.parent / 'measurements.yaml').read_text())
    del measurements['a']['illumination_lux']
    write_yaml(site_path.parent / 'measurements.yaml', measurements)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='illumination_lux'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_charging_point_must_match_dock(tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    task['charging_point']['pose']['x'] = 0.1
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='dock'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_charging_point_uses_absolute_epsilon_not_relative_tolerance(
        tmp_path, monkeypatch):
    site_path = make_site(tmp_path, with_task=True)
    write_yaml(site_path.parent / 'dock.yaml',
               {'x': 1000000.0, 'y': 0.0, 'yaw': 0.0})
    task = yaml.safe_load((site_path.parent / 'task.yaml').read_text())
    task['charging_point']['pose']['x'] = 1000000.0 + 1e-8
    write_yaml(site_path.parent / 'task.yaml', task)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    with pytest.raises(SiteConfigError, match='不一致'):
        load_site_and_profile(str(site_path), tmp_path, {})


def test_measurements_are_ignored_without_task_config(tmp_path, monkeypatch):
    site_path = make_site(tmp_path)
    site = yaml.safe_load(site_path.read_text())
    site['measurements'] = 'measurements.yaml'
    write_yaml(site_path.parent / 'measurements.yaml', {})
    write_yaml(site_path, site)
    monkeypatch.setattr('big_ros2_core.site_config.resolve_adapter', lambda _: adapter())
    loaded = load_site_and_profile(str(site_path), tmp_path, {})
    assert loaded.task is None
    assert loaded.measurements is None
