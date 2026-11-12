"""Real base on Pi: robot model, Motion USB, controllers and odometry."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
    LogInfo, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('hiorobot')
    params_file = os.path.join(pkg_path, 'config', 'real_controllers.yaml')
    publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_path, 'launch', 'rsp.launch.py')),
        launch_arguments={
            'sim_mode': 'false', 'use_sim_time': 'false',
            'serial_port': LaunchConfiguration('serial_port'),
        }.items(),
    )
    manager = Node(
        package='controller_manager', executable='ros2_control_node',
        output='screen', parameters=[params_file],
        remappings=[('~/robot_description', '/robot_description')],
        on_exit=[EmitEvent(event=Shutdown(reason='Controller manager exited'))],
    )
    common = [
        '--controller-manager', '/controller_manager', '--param-file', params_file,
        '--controller-manager-timeout', '60', '--switch-timeout', '10',
    ]
    joint_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_broad'] + common, output='screen',
    )
    diff_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['diff_cont'] + common + [
            '--controller-ros-args',
            [
                '-r /diff_cont/cmd_vel:=/cmd_vel -r /diff_cont/odom:=/odom '
                '-p enable_odom_tf:=',
                IfElseSubstitution(LaunchConfiguration('use_ekf'), 'false', 'true'),
                ' -p twist_covariance_diagonal:=[0.0025,0.0025,1.0,1.0,1.0,0.04]',
            ],
        ], output='screen',
    )
    imu_input = Node(
        package='hiorobot', executable='imu_yaw_input', output='screen',
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('use_ekf')),
        on_exit=[EmitEvent(event=Shutdown(reason='IMU input node exited'))],
    )
    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        parameters=[os.path.join(pkg_path, 'config', 'ekf.yaml')], output='screen',
        condition=IfCondition(LaunchConfiguration('use_ekf')),
        on_exit=[EmitEvent(event=Shutdown(reason='EKF node exited'))],
    )

    def after_joint(event, context):
        del context
        if event.returncode != 0:
            return [LogInfo(msg='joint_broad failed; stopping real base launch'),
                    EmitEvent(event=Shutdown(reason='Joint broadcaster failed'))]
        return [diff_spawner]

    def after_diff(event, context):
        del context
        if event.returncode != 0:
            return [LogInfo(msg='diff_cont failed; stopping real base launch'),
                    EmitEvent(event=Shutdown(reason='Diff drive controller failed'))]
        return []

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_ekf', default_value='false',
            description='Fuse wheel odometry and gyro; EKF becomes the sole odom TF publisher',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/serial/by-id/usb-Cytron_MOTION_2350_Pro_F0107F4AB4270408-if00',
            description='Motion USB port; prefer its stable by-id path',
        ),
        RegisterEventHandler(OnProcessExit(target_action=joint_spawner, on_exit=after_joint)),
        RegisterEventHandler(OnProcessExit(target_action=diff_spawner, on_exit=after_diff)),
        publisher,
        manager,
        joint_spawner,
        imu_input,
        ekf,
    ])
