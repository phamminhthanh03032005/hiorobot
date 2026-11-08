"""Map a Gazebo room with hiorobot and SLAM Toolbox (simulation only)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('hiorobot')
    slam_path = get_package_share_directory('slam_toolbox')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'launch_sim.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'rviz': 'false',  # Open one RViz, using the mapping view below.
        }.items(),
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_path, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_path, 'config', 'slam.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_path, 'worlds', 'mapping_room.sdf'),
            description='Gazebo world to map',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                pkg_path, 'config', 'mapper_params_online_async.yaml'
            ),
            description='SLAM Toolbox mapping parameters',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Open the mapping view'
        ),
        # Keep the child's rviz=false argument from overriding this launch's
        # rviz option. Launch configurations otherwise share their scope.
        GroupAction(actions=[simulation]),
        mapping,
        rviz,
    ])
