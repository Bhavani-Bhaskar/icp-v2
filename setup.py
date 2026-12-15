"""Packaging configuration for the isolated ICP ROS 2 package."""

from glob import glob
from pathlib import Path

from setuptools import find_packages, setup

package_name = 'icp'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.json')),
        ('share/' + package_name + '/docs', glob('docs/*')),
        ('share/' + package_name + '/trajectories/dataset_1',
         [str(path) for path in Path('trajectories/dataset_1').glob('*')]),
        ('share/' + package_name + '/trajectories/dataset_2',
         [str(path) for path in Path('trajectories/dataset_2').glob('*')]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhaskar',
    maintainer_email='gandhambhaskar975@gmail.com',
    description='Readable standalone LocBench V2 point-to-plane ICP localization.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'icp_node = icp.live_node:main',
            'icp_pipeline = icp.pipeline:main',
            'trajectory_viewer = icp.view_trajectory:main',
        ],
    },
)
