from setuptools import find_packages, setup

package_name = 'big_ros2_patrol'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='Configurable patrol engine, reporting, monitoring, and nodes.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'big_patrol_client = big_ros2_patrol.node:main',
            'big_patrol_monitor = big_ros2_patrol.monitor:main',
            'big_patrol_config_summary = big_ros2_patrol.config_summary:main',
        ],
    },
)
