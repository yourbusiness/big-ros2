import copy
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from big_ros2_core.dock_pose import DockPose
from big_ros2_navigation.params import (
    ParamsError,
    apply_rewrites,
    build_param_rewrites,
    build_params,
    build_params_file,
    load_template,
    merge_overrides,
    template_path,
)


def profile(cmd_vel_type='Twist', distro='jazzy'):
    return SimpleNamespace(
        frames=SimpleNamespace(
            map='site_map', odom='site_odom', base='site_base', scan='site_scan'),
        topics=SimpleNamespace(
            scan='/site/scan', odom='/site/odom', cmd_vel='/site/cmd_vel',
            cmd_vel_type=cmd_vel_type),
        motion=SimpleNamespace(
            robot_radius=0.31, max_linear_speed_mps=0.42,
            max_angular_speed_mps=1.1, max_angular_speed_rps=1.23),
        lidar=SimpleNamespace(range_min=0.12, range_max=18.0),
        nav2=SimpleNamespace(distro=distro),
    )


DOCK = DockPose(3.5, -2.25, 0.75)
STAMPED_NODES = (
    'controller_server', 'velocity_smoother', 'collision_monitor',
    'behavior_server', 'docking_server',
)


def test_jazzy_template_loads_from_source_and_has_required_real_nodes():
    source_root = Path(__file__).resolve().parents[1]
    path = template_path('jazzy', source_root=source_root)
    assert path == source_root / 'config' / 'nav2_params_jazzy.yaml'
    data = load_template('jazzy')
    for node in ('amcl', 'controller_server', 'local_costmap', 'global_costmap',
                 'velocity_smoother', 'collision_monitor', 'docking_server'):
        assert node in data
    amcl = data['amcl']['ros__parameters']
    assert amcl['set_initial_pose'] is True
    for key in ('initial_pose.x', 'initial_pose.y', 'initial_pose.yaw'):
        assert isinstance(amcl[key], float)
    for node in STAMPED_NODES:
        assert data[node]['ros__parameters']['enable_stamped_cmd_vel'] is False
    text = path.read_text(encoding='utf-8').lower()
    assert 'go2' not in text and 'go2_factory' not in text


def test_missing_distro_template_is_explicit(tmp_path):
    with pytest.raises(ParamsError, match='humble'):
        template_path('humble', source_root=tmp_path)


def test_merge_recurses_converts_int_to_float_and_preserves_inputs():
    base = {'node': {'ros__parameters': {'rate': 2.0, 'count': 2}}}
    overrides = {'node': {'ros__parameters': {'rate': 3}}, 'new': {'enabled': True}}
    result = merge_overrides(base, overrides)
    assert result == {
        'node': {'ros__parameters': {'rate': 3.0, 'count': 2}},
        'new': {'enabled': True},
    }
    assert isinstance(result['node']['ros__parameters']['rate'], float)
    assert base['node']['ros__parameters']['rate'] == 2.0
    assert 'new' not in base


def test_merge_rejects_bool_as_int_or_float():
    base = {'node': {'ros__parameters': {'count': 2, 'rate': 2.0}}}
    for key in ('count', 'rate'):
        with pytest.raises(ParamsError, match=key):
            merge_overrides(base, {'node': {'ros__parameters': {key: True}}})


@pytest.mark.parametrize('original,replacement', [
    (True, 1), (2, 2.0), ('scan', 3), (2.0, 'fast'),
])
def test_merge_rejects_incompatible_scalar_types(original, replacement):
    with pytest.raises(ParamsError, match='value'):
        merge_overrides({'value': original}, {'value': replacement})


def test_merge_validates_existing_lists_element_by_element():
    base = {'limits': [0.5, 0.0, 2.0]}
    assert merge_overrides(base, {'limits': [1, 0.0, 3]}) == {
        'limits': [1.0, 0.0, 3.0]}
    for replacement in ([1.0, 2.0], [1.0, True, 2.0], 'not-a-list'):
        with pytest.raises(ParamsError, match='limits'):
            merge_overrides(base, {'limits': replacement})


def test_merge_lets_string_lists_grow_or_shrink():
    """插件名、critic 名一类的列表：新场地要能增减插件，不受模板长度限制。"""
    base = {'plugins': ['voxel_layer', 'inflation_layer']}
    grown = merge_overrides(
        base, {'plugins': ['voxel_layer', 'inflation_layer', 'static_layer']})
    assert grown['plugins'] == ['voxel_layer', 'inflation_layer', 'static_layer']
    assert merge_overrides(base, {'plugins': ['voxel_layer']})['plugins'] == [
        'voxel_layer']
    assert merge_overrides({'names': []}, {'names': ['a']})['names'] == ['a']
    assert base['plugins'] == ['voxel_layer', 'inflation_layer']
    for replacement in (['voxel_layer', 2], 'voxel_layer'):
        with pytest.raises(ParamsError, match='plugins'):
            merge_overrides(base, {'plugins': replacement})


def test_merge_keeps_numeric_vectors_length_locked():
    """max_velocity 这类数值向量：每个位置含义固定（x/y/yaw），长度不能变。"""
    base = {'max_velocity': [0.5, 0.0, 2.0]}
    assert merge_overrides(base, {'max_velocity': [0.3, 0.0, 1.0]}) == {
        'max_velocity': [0.3, 0.0, 1.0]}
    for replacement in ([0.3, 0.0], [0.3, 0.0, 1.0, 0.0], [0.3, True, 1.0]):
        with pytest.raises(ParamsError, match='max_velocity'):
            merge_overrides(base, {'max_velocity': replacement})


def test_merge_warns_about_keys_missing_from_template(capsys):
    """模板外的参数 Nav2 不报错也不生效：拼错的键只能在这里提醒。"""
    base = {'node': {'ros__parameters': {'controller_frequency': 20.0}}}
    result = merge_overrides(base, {
        'node': {'ros__parameters': {
            'controller_frequency': 10.0, 'controller_freqency': 30.0}},
        'custom_node': {'ros__parameters': {'enabled': True}},
    })
    assert result['node']['ros__parameters']['controller_frequency'] == 10.0
    assert result['node']['ros__parameters']['controller_freqency'] == 30.0
    assert result['custom_node'] == {'ros__parameters': {'enabled': True}}
    err = capsys.readouterr().err
    assert 'params.node.ros__parameters.controller_freqency' in err
    assert 'params.custom_node' in err and '警告' in err
    assert 'controller_frequency' not in err.replace('controller_freqency', '')


def test_merge_does_not_warn_for_keys_present_in_template(capsys):
    merge_overrides(
        {'node': {'ros__parameters': {'rate': 2.0, 'plugins': ['a', 'b']}}},
        {'node': {'ros__parameters': {'rate': 3, 'plugins': ['a']}}})
    assert capsys.readouterr().err == ''


def test_merge_rejects_mapping_over_scalar_and_scalar_over_mapping():
    with pytest.raises(ParamsError, match='node'):
        merge_overrides({'node': 1}, {'node': {'child': 2}})
    with pytest.raises(ParamsError, match='node'):
        merge_overrides({'node': {'child': 2}}, {'node': 1})


def test_rewrite_table_contains_leaf_and_exact_path_values():
    params = load_template('jazzy')
    rewrites = build_param_rewrites(profile(), DOCK, params)
    assert rewrites['robot_base_frame'] == 'site_base'
    assert rewrites['base_frame_id'] == 'site_base'
    assert rewrites['robot_radius'] == 0.31
    assert rewrites['scan_topic'] == '/site/scan'
    assert rewrites['odom_topic'] == '/site/odom'
    assert rewrites['laser_min_range'] == 0.12
    assert rewrites['laser_max_range'] == 18.0
    assert rewrites['vx_max'] == 0.42 and rewrites['wz_max'] == 1.23
    assert rewrites['initial_pose.x'] == 3.5
    assert rewrites[('amcl', 'ros__parameters', 'global_frame_id')] == 'site_map'
    assert rewrites[('local_costmap', 'local_costmap', 'ros__parameters',
                     'voxel_layer', 'scan', 'topic')] == '/site/scan'
    assert rewrites[('velocity_smoother', 'ros__parameters', 'max_velocity')] == [
        0.42, 0.0, 1.23]
    assert rewrites[('velocity_smoother', 'ros__parameters', 'min_velocity')] == [
        -0.42, 0.0, -1.23]


def test_apply_rewrites_changes_all_leaf_occurrences_and_exact_paths():
    params = load_template('jazzy')
    result = apply_rewrites(params, build_param_rewrites(profile(), DOCK, params))
    assert result['amcl']['ros__parameters']['base_frame_id'] == 'site_base'
    assert result['collision_monitor']['ros__parameters']['base_frame_id'] == 'site_base'
    assert result['bt_navigator']['ros__parameters']['odom_topic'] == '/site/odom'
    assert result['velocity_smoother']['ros__parameters']['odom_topic'] == '/site/odom'
    assert result['amcl']['ros__parameters']['initial_pose.y'] == -2.25
    assert result['amcl']['ros__parameters']['initial_pose.yaw'] == 0.75
    assert result['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] == '/site/cmd_vel'
    assert result['local_costmap']['local_costmap']['ros__parameters']['global_frame'] == 'site_odom'
    assert result['global_costmap']['global_costmap']['ros__parameters']['global_frame'] == 'site_map'
    assert params['amcl']['ros__parameters']['base_frame_id'] == 'base_footprint'


def test_stamped_flags_follow_cmd_vel_type_for_all_jazzy_publishers():
    for cmd_type, expected in (('Twist', False), ('TwistStamped', True)):
        params = load_template('jazzy')
        result = apply_rewrites(
            params, build_param_rewrites(profile(cmd_type), DOCK, params))
        for node in STAMPED_NODES:
            assert result[node]['ros__parameters']['enable_stamped_cmd_vel'] is expected


def test_rewrite_construction_rejects_missing_keys_and_bad_smoother_shape():
    params = load_template('jazzy')
    del params['amcl']['ros__parameters']['global_frame_id']
    with pytest.raises(ParamsError, match='global_frame_id'):
        build_param_rewrites(profile(), DOCK, params)
    params = load_template('jazzy')
    params['velocity_smoother']['ros__parameters']['max_velocity'] = [0.5, 0.0]
    with pytest.raises(ParamsError, match='max_velocity'):
        build_param_rewrites(profile(), DOCK, params)


def test_build_params_merges_overrides_then_applies_profile_values():
    result = build_params(profile(), DOCK, {
        'controller_server': {'ros__parameters': {
            'controller_frequency': 10,
            'vx_max': 99.0,
        }},
        'custom_node': {'ros__parameters': {'enabled': True}},
    })
    controller = result['controller_server']['ros__parameters']
    assert controller['controller_frequency'] == 10.0
    assert isinstance(controller['controller_frequency'], float)
    assert controller['FollowPath']['vx_max'] == 0.42
    assert result['custom_node']['ros__parameters']['enabled'] is True


def test_build_params_file_round_trips_native_yaml_types(tmp_path):
    overrides = tmp_path / 'overrides.yaml'
    overrides.write_text(yaml.safe_dump({
        'velocity_smoother': {'ros__parameters': {'max_velocity': [0.2, 0.1, 0.8]}},
    }), encoding='utf-8')
    output = build_params_file(profile('TwistStamped'), DOCK, overrides)
    try:
        data = yaml.safe_load(output.read_text(encoding='utf-8'))
        assert data['amcl']['ros__parameters']['initial_pose.x'] == 3.5
        assert data['velocity_smoother']['ros__parameters']['max_velocity'] == [
            0.42, 0.1, 1.23]
        assert data['controller_server']['ros__parameters']['enable_stamped_cmd_vel'] is True
        assert isinstance(data['global_costmap']['global_costmap']['ros__parameters']['robot_radius'], float)
    finally:
        output.unlink()
