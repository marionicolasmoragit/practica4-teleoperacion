from glob import glob
from setuptools import setup

name = 'kinova_teleop'
setup(
    name=name,
    version='1.0.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        f'{n} = {name}.{n}:main'
        for n in ('robot_node', 'operator_node', 'delay_node', 'gui_node', 'calibrate_omni', 'test_force')
    ]},
)
