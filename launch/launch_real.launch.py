"""Real Pi bringup: base + IMU/EKF + LiDAR + mapping/localization + viewers."""

import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.actions import EmitEvent
from launch.events import Shutdown


def lidar_driver(port):
    # Match Slamtec's A1 launch parameters. Own this node here so a failed USB
    # startup can retry without restarting SLAM, the base or the EKF.
    return Node(
        package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
        output='screen', respawn=True, respawn_delay=5.0,
        parameters=[{
            'channel_type': 'serial', 'serial_port': port, 'serial_baudrate': 115200,
            'frame_id': 'laser_frame', 'inverted': False, 'angle_compensate': True,
            'use_sim_time': False,
        }],
    )


def compose(context):
    package = get_package_share_directory('hiorobot')
    mode = LaunchConfiguration('mode').perform(context)
    prefix, pose = None, None
    if mode == 'localization':
        raw_path = LaunchConfiguration('map_file').perform(context)
        if not raw_path:
            raise RuntimeError('Localization needs map_file: graph prefix without .data/.posegraph')
        prefix = Path(raw_path).expanduser().resolve()
        for ext in ('.data', '.posegraph'):
            path = Path(str(prefix) + ext)
            if not path.is_file() or path.stat().st_size == 0:
                raise RuntimeError('Saved graph missing/empty: ' + str(path))
        try:
            pose = json.loads(LaunchConfiguration('initial_pose').perform(context))
            if not isinstance(pose, list) or len(pose) != 3 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in pose
            ):
                raise ValueError()
            pose = [float(v) for v in pose]
        except (ValueError, TypeError):
            raise RuntimeError('Set initial_pose:="[x, y, yaw]" in map coordinates (m, rad)')

    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(package, 'launch', 'launch_robot.launch.py')),
        launch_arguments={
            'serial_port': LaunchConfiguration('serial_port'),
            'use_ekf': LaunchConfiguration('use_ekf'),
        }.items(),
    )
    lidar = lidar_driver(LaunchConfiguration('lidar_port'))
    slam_params_file = os.path.join(package, 'config',
        'mapper_params_online_async.yaml' if mode == 'mapping'
        else 'mapper_params_localization.yaml')
    cleanup = []
    if prefix is not None:
        # A node-specific YAML would override global SetParameter values.
        # Write both graph and pose into the actual parameter file used by SLAM.
        params = yaml.safe_load(Path(slam_params_file).read_text())
        params['slam_toolbox']['ros__parameters'].update(
            map_file_name=str(prefix), map_start_pose=pose)
        with NamedTemporaryFile(mode='w', prefix='hiorobot-localization-',
                                suffix='.yaml', delete=False) as stream:
            yaml.safe_dump(params, stream)
            slam_params_file = stream.name

        def remove_params(_context):
            Path(slam_params_file).unlink(missing_ok=True)
            return []

        cleanup = [RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=remove_params)]))]

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('slam_toolbox'), 'launch',
            'online_async_launch.py' if mode == 'mapping' else 'localization_launch.py'])),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'false', 'autostart': 'true', 'use_lifecycle_manager': 'false',
        }.items(),
    )
    # In dashboard mode this node owns the SLAM child process and its lifecycle.
    # Do not also include a second SLAM node from this launch file.
    dashboard = Node(
        package='hiorobot', executable='dashboard_server.py', output='screen',
        sigterm_timeout='15',
        parameters=[{
            'mode': mode, 'map_file': str(prefix) if prefix else '',
            'initial_pose': json.dumps(pose or [0.0, 0.0, 0.0]),
            'maps_dir': LaunchConfiguration('maps_dir'),
        }],
        on_exit=[EmitEvent(event=Shutdown(reason='Dashboard session manager exited'))],
    )
    viewers = []
    for argument, pkg, launch_file in (
        ('foxglove', 'foxglove_bridge', 'foxglove_bridge_launch.xml'),
        ('rosbridge', 'rosbridge_server', 'rosbridge_websocket_launch.xml'),
    ):
        viewers.append(GroupAction(actions=[IncludeLaunchDescription(
            AnyLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare(pkg), 'launch', launch_file])),
            launch_arguments=({'default_call_service_timeout': '60.0',
                               'incoming_queue_size': '10', 'write_queue_size': '20',
                               'use_compression': 'true'}
                              if argument == 'rosbridge' else {}).items(),
        )], condition=IfCondition(LaunchConfiguration(argument))))
    # Scopes prevent the LiDAR serial_port argument from replacing the Motion port.
    return cleanup + [GroupAction(actions=[base]),
            GroupAction(actions=[lidar], condition=IfCondition(LaunchConfiguration('lidar'))),
            GroupAction(actions=[dashboard if LaunchConfiguration('dashboard').perform(context)
                                    .lower() == 'true' else slam])] + viewers


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('maps_dir', default_value=str(Path.home() / 'hiorobot_ws/maps')),
        DeclareLaunchArgument('map_file', default_value=''),
        DeclareLaunchArgument('initial_pose', default_value='', description='Required for localization'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('rosbridge', default_value='true'),
        DeclareLaunchArgument('serial_port', default_value=
            '/dev/serial/by-id/usb-Cytron_MOTION_2350_Pro_F0107F4AB4270408-if00'),
        DeclareLaunchArgument('lidar_port', default_value=
            '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'),
        OpaqueFunction(function=compose),
    ])
