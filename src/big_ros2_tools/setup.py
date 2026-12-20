from glob import glob

from setuptools import find_packages, setup

package_name = 'big_ros2_tools'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marcuswang',
    maintainer_email='976587939@qq.com',
    description='Generic teleoperation and diagnostic tools.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'teleop_arrow = big_ros2_tools.teleop_arrow:main',
            'scan_health = big_ros2_tools.scan_health:main',
        ],
    },
)
