from glob import glob
from setuptools import setup

name = 'amr_gamepad_teleop'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md']),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], tests_require=['pytest'], zip_safe=False,
    maintainer='AMR operator', maintainer_email='amr-operator@example.invalid',
    description='Redgear controller adapter using existing AMR safety gates',
    license='UNLICENSED',
    entry_points={'console_scripts': ['gamepad = amr_gamepad_teleop.node:main']},
)
