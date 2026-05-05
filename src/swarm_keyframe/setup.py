from setuptools import setup

package_name = 'swarm_keyframe'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='divya',
    maintainer_email='divya@swarm.local',
    description='Per-robot SLAM keyframe builder and broadcaster.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'keyframe_node = swarm_keyframe.keyframe_node:main',
        ],
    },
)
