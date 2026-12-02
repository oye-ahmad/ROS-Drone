"""MAVROS for drone 1 under /uav1, plus the single_drone node."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    apm = os.path.join(get_package_share_directory('mavros'), 'launch', 'apm.launch')
    return LaunchDescription([
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(apm),
            launch_arguments={
                'fcu_url': 'udp://:14550@',
                'tgt_system': '1',
                'namespace': 'uav1/mavros',
            }.items(),
        ),
        Node(package='swarm_drone', executable='single_drone', namespace='uav1',
             output='screen'),
    ])
