## Robot Package Template

This is a GitHub template. You can make your own copy by clicking the green "Use this template" button.

It is recommended that you keep the repo/package name the same, but if you do change it, ensure you do a "Find all" using your IDE (or the built-in GitHub IDE by hitting the `.` key) and rename all instances of `hiorobot` to whatever your project's name is.

Note that each directory currently has at least one file in it to ensure that git tracks the files (and, consequently, that a fresh clone has direcctories present for CMake to find). These example files can be removed if required (and the directories can be removed if `CMakeLists.txt` is adjusted accordingly).

## Gazebo simulation (ROS 2 Jazzy)

Install the simulation controllers on the laptop (Ubuntu WSL):

```bash
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-controller-manager ros-jazzy-ros2controlcli ros-jazzy-diff-drive-controller ros-jazzy-joint-state-broadcaster
```

Build from the workspace root after sourcing ROS 2:

```bash
colcon build --symlink-install --packages-select hiorobot
source install/setup.bash
ros2 launch hiorobot launch_sim.launch.py
```

Close any previously launched Gazebo, robot state publisher, and spawn commands
before using this launch file. It starts the robot state publisher with simulation
time, opens Gazebo with the ground plane in `empty.sdf`, and spawns `hiorobot`
at a height of 0.1 m. It then activates the joint-state broadcaster and
diff-drive controller in that order. Gazebo starts playing automatically;
closing it shuts down the launch.

To use another world, pass `world:=/absolute/path/to/world.sdf`.

### ros2_control in Gazebo

`robot.urdf.xacro` includes `description/ros2_control.xacro`. Its
`gz_ros2_control/GazeboSimSystem` hardware component exposes four velocity
command interfaces and eight state interfaces (position and velocity per wheel).
The Gazebo system plugin creates `/controller_manager` inside the simulator;
there is no separate `ros2_control_node` in this simulation launch.

`config/my_controllers.yaml` configures the manager at 100 Hz and loads:

- `diff_cont` (`diff_drive_controller/DiffDriveController`): accepts body velocity
  commands, controls both wheels on each side, and computes odometry from wheel
  position feedback. Its odometry/TF publish rate is 50 Hz.
- `joint_broad` (`joint_state_broadcaster/JointStateBroadcaster`): publishes wheel
  positions and velocities on `/joint_states` for `robot_state_publisher`.

The launch spawners remap `/diff_cont/cmd_vel` to `/cmd_vel` and
`/diff_cont/odom` to `/odom`. Commands use `geometry_msgs/msg/TwistStamped`.
The controller publishes the `odom` to `base_link` transform on ROS `/tf`.
The controller's 0.5 s command timeout stops the wheels when commands become
stale. The installed keyboard teleop publishes on key input; hold a motion key
to keep sending commands using keyboard auto-repeat.

`config/gz_bridge.yaml` now bridges only `/clock` and the simulated lidar's
`/scan` from Gazebo to ROS. Wheel commands, odometry, TF and joint states are
native ROS topics from ros2_control and are not bridged. Stop
`joint_state_publisher_gui` during simulation so the broadcaster supplies
the wheel feedback.

`description/gazebo_control.xacro` retains the earlier direct-Gazebo plugins
for reference and is not included in the robot. Use one implementation to
control these wheel joints.

Vietnamese walkthrough: [ros2_control step by step](docs/ros2_control.md).

Rebuild the package after adding new Xacro or configuration files and restart
the simulation.

### Keyboard control

While the simulation launch is running, open another terminal:

```bash
source ~/dev_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.1 -p turn:=0.5
```

Keep the keyboard terminal focused. Hold `i` to move forward and press `k` to stop.
Releasing a motion key stops the robot once the last command is 0.5 s old.
Gazebo must be playing. To check the connection, run
`ros2 topic info /cmd_vel -v`: the type should be
`geometry_msgs/msg/TwistStamped` and the subscriber should include `diff_cont`.
If the robot does not move, check `ros2 control list_controllers` and
`ros2 topic echo /cmd_vel`. `ros2 topic echo /clock --once` checks the simulation
clock. Both `diff_cont` and `joint_broad` should be `active`.

## Using the simulation

### Compare Gazebo motion with RViz

After building and sourcing the workspace, run:

```bash
ros2 launch hiorobot launch_sim.launch.py rviz:=true
```

The optional RViz window loads `config/sim.rviz` with Grid, RobotModel, TF and
LaserScan.
Its fixed frame is `odom`, and its clock uses simulation time. RobotModel reads
`/robot_description` with transient-local durability so it can receive the
description even when the robot state publisher started earlier.

Drive with the keyboard command above. The transform chain is:

```text
odom --diff_cont--> base_link --robot_state_publisher--> chassis / wheels
```

`/joint_states` supplies the wheel angles to `robot_state_publisher`. The robot
should move relative to the grid in RViz as it moves in Gazebo. The grid cells
are 0.5 m wide; its height is offset by the current 0.0325 m wheel radius because
the robot frame is at axle height. Odometry is an estimate based on wheel
rotation, so wheel slip can cause disagreement with the Gazebo world pose,
especially during skid-steer turns.

### Drive around obstacles

`worlds/obstacles.sdf` contains a ground plane, lighting and three static colored
boxes. All geometry is defined locally, so no Fuel models need downloading.
Restart the simulation with the installed world:

```bash
ros2 launch hiorobot launch_sim.launch.py rviz:=true world:="$(ros2 pkg prefix --share hiorobot)/worlds/obstacles.sdf"
```

Start with a lower keyboard speed for this small robot:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.1 -p turn:=0.5
```

Hold `i` to drive forward or `j` / `l` to turn; press `k` to stop. Practice driving
around the boxes and returning to the start while comparing the two windows.
Obstacles are visible in Gazebo. RViz shows the robot, coordinate frames and
the lidar points returned by surfaces at the scan height. Those points show
what the sensor sees, including occlusion by nearer objects.

In the world file, a model's `pose` is `x y z roll pitch yaw` (meters and
radians). Each 0.4 m tall box is centered at `z=0.2` so it rests on the floor.
Its visual and collision shapes match. `static=true` keeps it fixed in place.
The robot is spawned separately by the launch file. When saving a world from
the Gazebo GUI, remove the robot first to avoid saving a second copy of it.

The world declares these systems explicitly:

| System | Purpose |
| --- | --- |
| Physics | Gravity, rigid-body motion and physical collision response |
| UserCommands | Creating, removing and moving models |
| SceneBroadcaster | Sending the scene to the Gazebo GUI |
| Sensors | Rendering-based sensors when added to the robot |
| Contact | Contact sensor data when contact sensors are present |

The world systems belong in the SDF; the robot's ros2_control declarations
and Gazebo control system belong in `ros2_control.xacro`.

### Check the data if something looks wrong

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /clock --once
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_link
```

Both controllers should be active and all four velocity command interfaces
should be claimed. `/clock` should advance while Gazebo plays, wheel joint states should arrive,
and the transform should change while driving. Confirm the RViz fixed frame
is `odom` and RobotModel's description topic is `/robot_description`. If the
frames are correct but the motion differs, inspect wheel dimensions, inertia
and friction before adjusting the model.

## SLAM in simulation

The wheels use the D65 nominal diameter: radius **0.0325 m** in both the
robot geometry and diff-drive controller. Stop any previous simulation first,
then run on the WSL laptop after building and sourcing the workspace:

```bash
ros2 launch hiorobot launch_slam.launch.py
```

This opens a local training room, the existing ros2_control simulation,
SLAM Toolbox in mapping mode, and RViz with `map` as its fixed frame.
The laptop needs `ros-jazzy-slam-toolbox` (already installed during setup).
In another sourced terminal, drive slowly:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.1 -p turn:=0.3
```

Hold `i` to move, `j`/`l` to turn, and press `k` to stop. The map should show
walls and boxes; the robot should move on that map. This is manual mapping.
No Pi or real motor connection is involved in this launch.

Vietnamese explanation of the files, parameters, TF and checks:
[SLAM, first mapping exercise](docs/slam.md).

### Save the map and reload for localization

Keep the mapping session running and stop the robot with `k`. In a new
sourced WSL terminal, save the grid and serialized SLAM graph:

```bash
mkdir -p ~/dev_ws/src/hiorobot/maps
ros2 run nav2_map_server map_saver_cli -f "$HOME/dev_ws/src/hiorobot/maps/room_demo" --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/dev_ws/src/hiorobot/maps/room_demo'}"
ls -lh ~/dev_ws/src/hiorobot/maps/room_demo.*
```

The CLI must report a successful save; serialization must return `result=0`.
Keep all four files: `.pgm`, `.yaml`,
`.data`, `.posegraph`. The localization node needs the serialized graph pair;
it cannot load the PGM/YAML grid as a graph. `nav2_map_server` provides the
grid saving utility (already installed during setup).
Saving with the same prefix replaces the previous files.

After saving, stop the mapping launch and teleop with Ctrl+C. Start a fresh
simulation using the saved graph prefix, without a file extension:

```bash
ros2 launch hiorobot launch_localization.launch.py map_file:="$HOME/dev_ws/src/hiorobot/maps/room_demo"
```

Run the same teleop command in another sourced terminal. The launch assumes
the same training room and starts near the original mapping pose `(0,0,0)`.
If needed, use RViz **2D Pose Estimate** to suggest the robot's position and
heading; this changes the estimate, not the physical robot position.
Read `map -> base_link` with `tf2_echo` for the estimated pose on the map.
Detailed explanations and verification commands are in sections 7–8 of
[the Vietnamese SLAM guide](docs/slam.md).

## Lidar, step 1: mounting and body

`description/lidar.xacro` adds a fixed `lidar_link` to `upper_chassis`.
It models the RPLIDAR A1M8 as a simple uniform cylinder, 70 mm in diameter and
55 mm tall, with a mass of 170 g. These are nominal dimensions for this
initial approximation; the motor extension, mounting posts and detailed
mass distribution are not represented. Manufacturer specifications:
https://www.slamtec.com/en/lidar/a1spec

The rotation axis is the center of the large circular lid carrying the logo.
Using the measured wide-foot row 42 mm from the rear deck edge and the
drawing's 28 mm offset puts that axis 70 mm from the rear. The narrow row
gives 113 - 42 = 71 mm, a 1 mm measurement difference. With a 300 mm deck,
the selected axis position is `x=-0.080 m` relative to the deck center.
The lateral position is approximated as `y=0` from the nearly symmetric
side measurements; change `lidar_lateral_offset` if a measured offset is needed.

The 30 mm brass standoffs define the distance from the upper deck surface to
the screw mounting plane. `upper_chassis` starts at the underside of its
5 mm deck, so the joint height is `0.005 + 0.030 = 0.035 m` in that frame.
The model's cylinder starts at this mounting plane. `lidar_link` is a
mechanical reference frame; the optical scan plane is positioned separately
using `laser_frame`, described in the next step.

The original 2.35 kg full-robot mass includes the lidar. The upper assembly's
0.650 kg allocation is now split into 0.480 kg for `upper_chassis` and
0.170 kg for `lidar_link`, preserving the total mass. Both inertias remain
simple geometric approximations.

Rebuild after adding the Xacro and restart with
`ros2 launch hiorobot launch_sim.launch.py rviz:=true` to check the body's
position. The sensor and `/scan` setup is described below.

## Lidar, step 2: simulated scans in ROS and RViz

`lidar.xacro` now adds an empty `laser_frame` on a fixed joint above
`lidar_link`, plus a Gazebo `gpu_lidar` sensor attached to the physical link.
The sensor pose and the frame offset use the same `lidar_scan_height`
property, so the scan data and TF agree after fixed-joint merging.
`laser_frame` uses X forward, Y left and Z up. Its zero-angle ray points
forward and positive scan angles rotate toward the left.

The scan-height offset is temporarily **40 mm above the screw mounting
plane**, an explicit simulation assumption. Replace it with a measurement
to the actual optical scan plane when calibrating against the real device.
This gives a scan height of about 199 mm above the ground for the current
robot dimensions. It intersects the 400 mm tall boxes in `obstacles.sdf`.

| Code / property | Meaning | Current setting |
| --- | --- | --- |
| `type="gpu_lidar"` | Generate ranges using Gazebo's rendering engine | GPU lidar |
| `lidar_scan_height` | Scan plane height above the mounting plane | 0.040 m, approximate |
| `lidar_scan_rate` / `update_rate` | Complete scans per simulated second | 5.5 Hz |
| `lidar_samples` / `samples` | Horizontal measurements in a scan | 360 |
| `min_angle`, `max_angle` | Ray angles; omit the duplicate +180 degree ray | -180 to +179 degrees |
| `vertical/samples` | Number of scan layers | 1 (2D) |
| `lidar_range_min`, `lidar_range_max` | Measurement limits | 0.15 to 12 m |
| `topic` | Gazebo Transport output | `/scan` |
| `gz_frame_id` | Coordinate frame written into the scan header | `laser_frame` |

These are initial simulation settings. The 360-ray sampling is simplified,
and the range settings can be adapted to the actual A1M8 revision. The
housing and its joints remain fixed; the sensor generates the full scan
without animating the circular lid.

Rendering requires one `gz::sim::systems::Sensors` plugin in the world.
Both `worlds/empty.sdf` and `worlds/obstacles.sdf` include it with `ogre2`.
The launch default now uses this package's `worlds/empty.sdf` so lidar also
works when the `world` argument is omitted. Custom worlds need the same
Sensors system. It is configured at world level, separately from the robot.

`config/gz_bridge.yaml` bridges `gz.msgs.LaserScan` to
`sensor_msgs/msg/LaserScan` on ROS `/scan`, in the `GZ_TO_ROS` direction.
It uses the sensor-data QoS profile. The LaserScan display in
`config/sim.rviz` uses matching best-effort reliability and displays each
finite range measurement as an orange point. `Decay Time: 0` keeps only
the latest scan, so this is a live view rather than an accumulated map.

Rebuild, source the workspace, close the old simulation, then run:

```bash
ros2 launch hiorobot launch_sim.launch.py rviz:=true world:="$(ros2 pkg prefix --share hiorobot)/worlds/obstacles.sdf"
```

Check the data from another sourced terminal while Gazebo is playing:

```bash
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom laser_frame
```

The scan header should name `laser_frame`; the scan contains 360 ranges
in meters. Values of `inf` indicate no detected return within range. In
the empty world, horizontal rays can have no obstacles to hit, so scans
may contain only `inf` and RViz may show no points. Use the obstacle world
to see finite returns, then drive using the keyboard command above.

For Gazebo beams, add the `Visualize Lidar` GUI plugin from the top-right
menu, refresh its topic list and select `/scan`. If ROS receives no scan,
check `gz topic -e -t /scan` first; Gazebo needs to be playing and the world
needs the Sensors system. If ROS receives scans but RViz shows none,
check LaserScan's `/scan` topic, best-effort reliability and the TF to
`laser_frame`.

## Real lidar: Raspberry Pi and laptop

The RPLIDAR A1M8 has been connected to the Pi using the SLAMTEC
`sllidar_ros2` driver already built in `~/ros2_ws`. On the Pi:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py \
  serial_port:=/dev/ttyUSB0 serial_baudrate:=115200 frame_id:=laser_frame
```

Use the port actually assigned to the lidar. Keep this terminal running.
From a second terminal on the Pi, check the data:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic hz /scan
```

An initial test measured approximately 7.33 scans per second. The driver
reported Sensitivity mode; its startup frequency setting is not a measurement
of the actual topic rate. Earlier attempts timed out with both `rplidar_ros`
and `sllidar_ros2`. Reconnecting the same USB cable allowed a subsequent
`sllidar_ros2` run to start; the underlying cause is not yet confirmed.

### View real scans from Windows with Foxglove

Foxglove on Windows can connect directly to the Pi over WebSocket. This is
useful when Windows can reach the Pi but ROS data does not reach WSL.
Keep the lidar driver running and start the bridge in a second SSH terminal
on the Pi:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

If the bridge package is missing, install it on the Pi with
`sudo apt install ros-jazzy-foxglove-bridge`, then run the launch command again.

In the Windows Foxglove app, choose **Open connection**, select
**Foxglove WebSocket**, and enter `ws://192.168.137.148:8765` (replace the IP
if the Pi's address changes). Add a **3D** panel, enable `/scan`, and set its
display frame and fixed frame to `laser_frame`. Use a **Raw Messages** panel
on `/scan` to check data independently of the 3D display.

The data path is lidar -> driver on Pi -> `/scan` -> `foxglove_bridge` on Pi
-> WebSocket -> Foxglove on Windows. WSL does not participate in this path.
Reference: https://docs.foxglove.dev/docs/getting-started/frameworks/ros2

### View real scans in RViz when ROS networking is available

`config/lidar.rviz` provides a top-down view of `/scan` in `laser_frame`,
with a 0.5 m grid and best-effort reliability. The frame matches the driver
argument above, so this initial sensor-only view does not require odometry.
The Pi and laptop must have matching ROS domain IDs and working DDS discovery
and data transport. Check `/scan` reception on the laptop before troubleshooting
the RViz display. Stop any simulation publishing the same topic during this test.

Once the laptop receives scans, open RViz from its local WSL terminal:

```bash
source /opt/ros/jazzy/setup.bash
rviz2 -d ~/dev_ws/src/hiorobot/config/lidar.rviz --ros-args -p use_sim_time:=false
```

The source-file path works before rebuilding the package. The real driver runs
on the Pi; Gazebo and `ros_gz_bridge` are not part of this real-sensor data path.
