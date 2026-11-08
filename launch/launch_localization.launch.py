"""Localize in a saved SLAM Toolbox graph in the Gazebo training room."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def start_localization(context, pkg_path, slam_path):
    # Use a prefix, not the .yaml grid map or either graph file's extension.
    prefix = Path(LaunchConfiguration('map_file').perform(context)).expanduser()
    prefix = prefix.resolve()
    missing = [str(prefix) + ext for ext in ('.data', '.posegraph')
               if not Path(str(prefix) + ext).is_file()]
    if missing:
        raise RuntimeError(
            'Saved SLAM graph not found: ' + ', '.join(missing)
            + '. Save/serialize the mapping session first; map_file must be '
            'the path prefix without .data, .posegraph or .yaml.'
        )

    return [GroupAction(actions=[
        # This parameter applies only to the localization node in this group.
        # mapper_params_localization.yaml intentionally leaves it unspecified.
        SetParameter(name='map_file_name', value=str(prefix)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_path, 'launch', 'localization_launch.py')
            ),
            launch_arguments={
                'slam_params_file': os.path.join(
                    pkg_path, 'config', 'mapper_params_localization.yaml'
                ),
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_lifecycle_manager': 'false',
            }.items(),
        ),
    ])]


def generate_launch_description():
    pkg_path = get_package_share_directory('hiorobot')
    slam_path = get_package_share_directory('slam_toolbox')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'launch_sim.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'rviz': 'false',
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
            'map_file',
            description='Saved graph path prefix without .data/.posegraph',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_path, 'worlds', 'mapping_room.sdf'),
            description='Use the same Gazebo environment that was mapped',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Open the map view'
        ),
        # Validate the saved graph before launching the simulator.
        OpaqueFunction(
            function=start_localization, args=[pkg_path, slam_path]
        ),
        GroupAction(actions=[simulation]),
        rviz,
    ])
