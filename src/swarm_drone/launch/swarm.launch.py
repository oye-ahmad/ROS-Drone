"""N drones: for each one, MAVROS under /uavN/mavros and an identical swarm_agent under /uavN.
SITL instance -I k sends MAVLink to UDP 14550 + 10*k, and has --sysid k+1."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_drones(context):
    n = int(LaunchConfiguration('num_drones').perform(context))
    mission = LaunchConfiguration('mission_file').perform(context)
    apm = os.path.join(get_package_share_directory('mavros'), 'launch', 'apm.launch')
    actions = []
    for i in range(1, n + 1):
        ns = f'uav{i}'
        port = 14550 + 10 * (i - 1)
        actions.append(GroupAction([   # scoped, so each include keeps its own arguments
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(apm),
                launch_arguments={
                    'fcu_url': f'udp://:{port}@',
                    'tgt_system': str(i),
                    'namespace': f'{ns}/mavros',
                }.items(),
            ),
            Node(package='swarm_drone', executable='swarm_agent', namespace=ns,
                 output='screen',
                 parameters=[{'drone_id': i, 'num_drones': n,
                              'mission_file': mission}]),
        ]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_drones', default_value='3'),
        DeclareLaunchArgument('mission_file', default_value='',
                              description='mission YAML; every agent loads and checks it'),
        OpaqueFunction(function=make_drones),
    ])
