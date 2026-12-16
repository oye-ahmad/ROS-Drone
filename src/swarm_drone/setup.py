import os
from glob import glob
from setuptools import setup

package_name = 'swarm_drone'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'mission'), glob('mission/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='UAV Swarm Team',
    maintainer_email='you@example.com',
    description='Fly one or many ArduPilot drones through ROS 2 and MAVROS, decentralised',
    license='MIT',
    entry_points={
        'console_scripts': [
            'single_drone = swarm_drone.single_drone:main',
            'swarm_agent = swarm_drone.swarm_agent:main',
            'mission_check = swarm_drone.mission_loader:main',
        ],
    },
)
