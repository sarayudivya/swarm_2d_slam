from setuptools import setup

package_name = 'swarm_map_merger'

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
    description='Decentralized occupancy-grid merger.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'map_merger_node = swarm_map_merger.map_merger_node:main',
        ],
    },
)
