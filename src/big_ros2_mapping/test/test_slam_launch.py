import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import normalize_to_list_of_substitutions

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'slam.launch.py'


def load_launch():
    spec = importlib.util.spec_from_file_location('big_slam_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def declared_defaults(description):
    context = LaunchContext()
    return {
        action.name: ''.join(
            item.perform(context)
            for item in normalize_to_list_of_substitutions(action.default_value)
        )
        for action in description.entities
        if isinstance(action, DeclareLaunchArgument)
    }


def test_slam_launch_has_generic_required_parameters():
    module = load_launch()
    defaults = declared_defaults(module.generate_launch_description())
    assert defaults == {'slam_params_file': '', 'use_sim_time': 'true'}
    source = LAUNCH.read_text(encoding='utf-8')
    assert "get_package_share_directory('slam_toolbox')" in source
    assert 'online_async_launch.py' in source
    for forbidden in ('go2', 'factory_20x15', 'ros2_demo'):
        assert forbidden not in source
