from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_NAMES = (
    'big_ros2_core',
    'big_ros2_ros',
    'big_ros2_payload',
    'big_ros2_mapping',
    'big_ros2_navigation',
    'big_ros2_patrol',
    'big_ros2_safety',
    'big_ros2_bringup',
    'big_ros2_tools',
)


def test_nine_packages_have_matching_manifest_and_initializer():
    workspace = Path(__file__).resolve().parents[3]
    for name in PACKAGE_NAMES:
        package_dir = workspace / 'src' / name
        manifest = package_dir / 'package.xml'
        initializer = package_dir / name / '__init__.py'
        assert manifest.is_file(), f'missing manifest: {manifest}'
        assert initializer.is_file(), f'missing initializer: {initializer}'
        assert ET.parse(manifest).getroot().findtext('name') == name


def test_generated_style_lint_dependencies_are_not_present():
    workspace = Path(__file__).resolve().parents[3]
    forbidden = {'ament_copyright', 'ament_flake8', 'ament_pep257'}
    for name in PACKAGE_NAMES:
        root = ET.parse(workspace / 'src' / name / 'package.xml').getroot()
        dependencies = {node.text for node in root.findall('test_depend')}
        assert dependencies.isdisjoint(forbidden), name
