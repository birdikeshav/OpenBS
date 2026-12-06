"""ROS 2 package for the OpenBS lamp.

The nodes are thin wrappers around the plain-Python `lamp` package at the repo
root. This setup.py installs `lamp` alongside the nodes (package_dir points two
levels up), so after `colcon build` in openbs_ws and sourcing the workspace,
`import lamp` works without pip. Don't use --symlink-install with this package:
setuptools' develop mode can't map a package that lives outside this folder.
"""

import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'openbs_lamp'
repo = os.path.join('..', '..')                  # this file is <repo>/ros/openbs_lamp/setup.py
lamp_dir = os.path.join(repo, 'lamp')
lamp_packages = ['lamp'] + ['lamp.' + p for p in find_packages(lamp_dir)]

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name] + lamp_packages,
    package_dir={'lamp': lamp_dir},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [os.path.join(repo, 'config', 'robot.yaml')]),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='OpenBS team',
    maintainer_email='openbs@todo.todo',
    description='ROS 2 nodes for the OpenBS lamp: RealSense hand tracking, pointing and hopping',
    license='TODO',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'hand_tracker = openbs_lamp.hand_tracker_node:main',
            'lamp_controller = openbs_lamp.lamp_controller_node:main',
            'hopper = openbs_lamp.hop_node:main',
        ],
    },
)
