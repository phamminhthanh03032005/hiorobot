"""Expand the robot model with the requested simulation/real hardware."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def launch_publisher(context):
    # Evaluate launch arguments before the Python API processes Xacro.
    description = xacro.process_file(
        os.path.join(get_package_share_directory('hiorobot'), 'description', 'robot.urdf.xacro'),
        mappings={
            'sim_mode': LaunchConfiguration('sim_mode').perform(context),
            'serial_port': LaunchConfiguration('serial_port').perform(context),
        },
    ).toxml()
    return [Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{
            'robot_description': description,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('sim_mode', default_value='true'),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/serial/by-id/usb-Cytron_MOTION_2350_Pro_F0107F4AB4270408-if00',
        ),
        OpaqueFunction(function=launch_publisher),
    ])
