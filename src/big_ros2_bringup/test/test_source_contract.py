"""源码级契约：package.xml 与代码的真实依赖一致；生产模块没有未使用的导入。"""
import ast
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

WORKSPACE = Path(__file__).resolve().parents[3]
PACKAGES = (
    'big_ros2_core', 'big_ros2_ros', 'big_ros2_payload', 'big_ros2_mapping',
    'big_ros2_navigation', 'big_ros2_patrol', 'big_ros2_safety',
    'big_ros2_bringup', 'big_ros2_tools',
)
MESSAGE_PACKAGES = {
    'action_msgs', 'builtin_interfaces', 'geometry_msgs', 'lifecycle_msgs',
    'nav2_msgs', 'nav_msgs', 'rosgraph_msgs', 'sensor_msgs', 'std_msgs',
}
MODULE_TO_PACKAGE = {
    'yaml': 'python3-yaml', 'pytest': 'python3-pytest', 'rclpy': 'rclpy',
    'launch': 'launch', 'launch_ros': 'launch_ros',
    'ament_index_python': 'ament_index_python', 'tf2_ros': 'tf2_ros',
}
# 施工图 §3 要求 bringup 依赖全部框架包（聚合包，保证构建顺序与安装完整）
DECLARED_ON_PURPOSE = {
    'big_ros2_bringup': {'big_ros2_payload', 'big_ros2_safety'},
}
STDLIB = set(sys.stdlib_module_names)


def package_of(token):
    """python 模块名或被按名字引用的包 -> package.xml 里的依赖名。"""
    if token in PACKAGES or token in MESSAGE_PACKAGES:
        return token
    return MODULE_TO_PACKAGE.get(token, token)


def references(path, by_name):
    """一个文件里 import 的外部模块（不含标准库、包内相对导入、同目录的测试辅助模块）；
    by_name 为真时再加上按名字引用的包（ros2 run/launch、python3 -m、package=…、
    get_package_share_directory）。测试夹具里 launch_package='generic_adapter' 这类
    字符串不是真实依赖，所以测试文件不做按名字的识别。"""
    text = path.read_text(encoding='utf-8')
    found = set()
    if path.suffix == '.py':
        for node in ast.walk(ast.parse(text)):
            if isinstance(node, ast.Import):
                found.update(alias.name.split('.')[0] for alias in node.names)
            elif (isinstance(node, ast.ImportFrom) and node.module
                  and node.level == 0):
                found.add(node.module.split('.')[0])
    if by_name:
        for pattern in (r'(?:ros2 run|ros2 launch|python3 -m) ([A-Za-z0-9_]+)',
                        r"(?<![A-Za-z0-9_])package='([A-Za-z0-9_]+)'",
                        r"get_package_share_directory\('([A-Za-z0-9_]+)'\)"):
            found.update(match.group(1) for match in re.finditer(pattern, text))
    local = {item.stem for item in path.parent.glob('*.py')}
    return found - STDLIB - local


def usage(package_dir, name):
    """(生产代码用到的依赖, 测试用到的依赖)。"""
    production, tests = set(), set()
    for path in sorted(package_dir.rglob('*')):
        if (not path.is_file() or path.suffix not in ('.py', '.sh')
                or path.name == 'setup.py'):
            continue
        in_test = 'test' in path.relative_to(package_dir).parts
        target = tests if in_test else production
        target.update(package_of(token)
                      for token in references(path, by_name=not in_test)
                      if token != name)
    return production, tests


def manifest(package_dir):
    root = ET.parse(package_dir / 'package.xml').getroot()
    declared, test_declared = set(), set()
    for node in root:
        if node.tag in ('depend', 'exec_depend', 'build_depend'):
            declared.add(node.text.strip())
        elif node.tag == 'test_depend':
            test_declared.add(node.text.strip())
    return declared, test_declared


def test_manifests_match_real_dependencies():
    problems = []
    for name in PACKAGES:
        package_dir = WORKSPACE / 'src' / name
        declared, test_declared = manifest(package_dir)
        production, tests = usage(package_dir, name)
        for dependency in sorted(production - declared):
            problems.append(
                f'{name}: 生产代码用了 {dependency}，package.xml 没有声明为 <depend>')
        for dependency in sorted(tests - declared - test_declared):
            problems.append(f'{name}: 测试用了 {dependency}，package.xml 没有声明')
        unused = declared - production - DECLARED_ON_PURPOSE.get(name, set())
        for dependency in sorted(unused):
            where = '只有测试在用，应声明为 <test_depend>' if dependency in tests \
                else '包里没有任何地方用到'
            problems.append(f'{name}: 声明了 {dependency}，但{where}')
        for dependency in sorted(test_declared & production):
            problems.append(
                f'{name}: {dependency} 生产代码也在用，不能只声明为 <test_depend>')
    assert not problems, '\n'.join(problems)


def test_cmd_vel_command_has_a_single_implementation():
    """build_command 是下发给机器人的速度指令构造：全仓库只定义一次，mapping 与 tools
    都从 big_ros2_ros 导入。用静态检查而不是 import：底层包的测试不该依赖上层包。"""
    definitions = []
    for path in sorted((WORKSPACE / 'src').rglob('*.py')):
        if 'test' in path.relative_to(WORKSPACE / 'src').parts:
            continue
        for node in ast.parse(path.read_text(encoding='utf-8')).body:
            if isinstance(node, ast.FunctionDef) and node.name == 'build_command':
                definitions.append(str(path.relative_to(WORKSPACE)))
    assert definitions == ['src/big_ros2_ros/big_ros2_ros/cmd_vel.py']
    for caller in ('src/big_ros2_mapping/big_ros2_mapping/route_driver.py',
                   'src/big_ros2_tools/big_ros2_tools/teleop_arrow.py'):
        source = (WORKSPACE / caller).read_text(encoding='utf-8')
        assert 'from big_ros2_ros.cmd_vel import build_command' in source, caller


def test_production_modules_have_no_unused_imports():
    problems = []
    for name in PACKAGES:
        package_dir = WORKSPACE / 'src' / name
        for path in sorted(package_dir.rglob('*.py')):
            if ('test' in path.relative_to(package_dir).parts
                    or path.name in ('setup.py', '__init__.py')):
                continue
            tree = ast.parse(path.read_text(encoding='utf-8'))
            imported = {}
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        imported[(alias.asname or alias.name).split('.')[0]] = node.lineno
                elif isinstance(node, ast.ImportFrom):
                    for alias in node.names:
                        imported[alias.asname or alias.name] = node.lineno
            used = {node.id for node in ast.walk(tree) if isinstance(node, ast.Name)}
            for symbol, line in imported.items():
                if symbol not in used:
                    problems.append(
                        f'{path.relative_to(WORKSPACE)}:{line} 未使用的导入 {symbol}')
    assert not problems, '\n'.join(problems)
