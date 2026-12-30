from glob import glob
from setuptools import setup

package_name = 'yumi_exploration_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/meshes', glob('meshes/*.STL')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khoa',
    maintainer_email='khoa@example.com',
    description='Gazebo simulation of Yumi bounded autonomous exploration',
    license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'scan_noise = yumi_exploration_sim.scan_noise:main',
        'scan_merger = yumi_exploration_sim.scan_merger:main',
        'person_patrol = yumi_exploration_sim.person_patrol:main',
        'velocity_arbiter = yumi_exploration_sim.velocity_arbiter:main',
        'clock_throttle = yumi_exploration_sim.clock_throttle:main',
    ]},
)
