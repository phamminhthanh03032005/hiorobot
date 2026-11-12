#!/usr/bin/env bash
# Use this entry point on the Pi; one consistent ROS environment for every node.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/ros2_ws/install/local_setup.bash" ]]; then
  source "$HOME/ros2_ws/install/local_setup.bash"
fi
source "$HOME/hiorobot_ws/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
for package in hiorobot sllidar_ros2 controller_manager robot_localization rosbridge_server slam_toolbox; do
  ros2 pkg prefix "$package" >/dev/null || { echo "Thieu goi ROS: $package" >&2; exit 1; }
done
motion_port=/dev/serial/by-id/usb-Cytron_MOTION_2350_Pro_F0107F4AB4270408-if00
lidar_port=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
for port in "$motion_port" "$lidar_port"; do
  [[ -r "$port" && -w "$port" ]] || {
    echo "Khong doc/ghi duoc $port. Kiem tra USB va quyen dialout." >&2; exit 1;
  }
  if command -v fuser >/dev/null && fuser "$port" >/dev/null 2>&1; then
    echo "Cong dang bi chuong trinh khac giu: $port. Dung launch/miniterm cu truoc." >&2; exit 1
  fi
done
echo "Pi IP: $(hostname -I)"
echo "HIOROBOT. Huong dan chay: README.md. Thu dung tren gia ke truoc."
echo "C# v5 chay tren Windows, ket noi ws://<IP-Pi>:9090. Giu xe dung yen ~5 giay de lay moc IMU."
if [[ -r /sys/class/thermal/thermal_zone0/temp ]]; then
  awk '{printf "Pi CPU temperature at startup: %.1f C\n", $1/1000}' /sys/class/thermal/thermal_zone0/temp
fi
echo "Khong mo teleop hoac launch SLAM khac cung luc voi dashboard."
exec ros2 launch hiorobot launch_real.launch.py dashboard:=true foxglove:=false "$@"
