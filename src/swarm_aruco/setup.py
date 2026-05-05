import os
from glob import glob
from setuptools import setup

package_name = 'swarm_aruco'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='divya',
    maintainer_email='divya@swarm.local',
    description=(
        'ArUco-based peer detection, range/bearing, and initial-pose '
        'bootstrap for the swarm stack.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'aruco_detector_node = swarm_aruco.aruco_detector_node:main',
        ],
    },
)
