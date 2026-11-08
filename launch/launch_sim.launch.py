"""Start Gazebo, ros2_control, sensor bridges, and optional RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('hiorobot')
    gz_path = get_package_share_directory('ros_gz_sim')
    controllers_file = os.path.join(pkg_path, 'config', 'my_controllers.yaml')
    world = LaunchConfiguration('world')

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_path, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r -v 4 "', world, '"'],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # create waits for Gazebo and the robot_description topic to be available.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'hiorobot',
            '-z', '0.1',
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_broad',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '120',
            '--switch-timeout', '30',
        ],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_cont',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '120',
            '--switch-timeout', '30',
            # Remap the controller's private topics to our existing ROS names.
            '--controller-ros-args',
            '-r /diff_cont/cmd_vel:=/cmd_vel -r /diff_cont/odom:=/odom',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_path, 'config', 'gz_bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_path, 'config', 'sim.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_path, 'worlds', 'empty.sdf'),
            description='Gazebo world filename or path to an SDF world file',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Open RViz with the simulation displays',
        ),
        # The robot must exist before its Gazebo plugin can create the manager.
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        )),
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge,
        rviz,
    ])
