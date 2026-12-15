from glob import glob
from setuptools import setup

package_name = 'amr_base_ros'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/tools', sorted(glob('tools/*.py'))),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=False,
    maintainer='AMR operator',
    maintainer_email='amr-operator@example.invalid',
    description='Entry points for unchanged canonical AmrRosBase tools',
    license='UNLICENSED',
    entry_points={'console_scripts': [
        'teleop_bridge = amr_base_ros.entrypoints:teleop_bridge',
        'teleop_keyboard = amr_base_ros.entrypoints:teleop_keyboard',
        'teleop_keyboard_sticky = amr_base_ros.entrypoints:teleop_keyboard_sticky',
        'watch_data = amr_base_ros.entrypoints:watch_data',
        'base_check = amr_base_ros.entrypoints:base_check',
        'imu_stationary_check = amr_base_ros.entrypoints:imu_stationary_check',
    ]},
)
