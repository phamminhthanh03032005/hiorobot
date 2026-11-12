#!/usr/bin/env bash
# Install the current source and Motion firmware on the Pi. Never starts motion.
set -eo pipefail
app_only=false
if [[ $# -gt 1 ]]; then echo "Dung: bash deploy_robot.sh [--app-only]" >&2; exit 1; fi
case "${1:-}" in
  --app-only) app_only=true ;;
  '') ;;
  *) echo "Dung: bash deploy_robot.sh [--app-only]" >&2; exit 1 ;;
esac
[[ "$(uname -m)" == "aarch64" ]] || { echo "Chay lenh nay trong SSH Raspberry Pi ARM64." >&2; exit 1; }
stage_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
workspace="$HOME/hiorobot_ws"
robot_dir="$workspace/src/hiorobot"
mount_dir=/mnt/motion2350
backup_dir="$HOME/hiorobot_backups/deploy_$(date +%Y%m%d_%H%M%S)"
if [[ "$app_only" == true ]]; then
  echo "Chi cap nhat ung dung ROS, khong sua firmware hay gui lenh motor. Dong C# va teleop."
else
  echo "Ke chac ca 4 banh roi san, day tranh xa banh, co the ngat dien ngay. Dong C# va teleop."
fi
if [[ -f "$robot_dir/scripts/robot_session.py" ]]; then
  python3 "$robot_dir/scripts/robot_session.py" stop
fi
command -v fuser >/dev/null || { echo "Can cai psmisc (lenh fuser)." >&2; exit 1; }
for port in /dev/serial/by-id/usb-Cytron_MOTION_2350_Pro_* /dev/serial/by-id/usb-Silicon_Labs_CP2102_*; do
  if [[ -e "$port" ]] && fuser "$port" >/dev/null 2>&1; then
    echo "Cong dang bi giu: $port. Dong launch/miniterm con lai truoc." >&2; exit 1
  fi
done
source /opt/ros/jazzy/setup.bash
[[ ! -f "$HOME/ros2_ws/install/local_setup.bash" ]] || source "$HOME/ros2_ws/install/local_setup.bash"
for package in rosidl_default_generators robot_localization rosbridge_server sllidar_ros2; do
  ros2 pkg prefix "$package" >/dev/null || { echo "Thieu goi ROS: $package" >&2; exit 1; }
done
if [[ -f "$stage_dir/source-files.txt" ]]; then
  mapfile -t files < "$stage_dir/source-files.txt"
  for file in "${files[@]}"; do
    [[ "$file" != /* && "$file" != *..* && -f "$stage_dir/$file" ]] || {
      echo "Manifest/file nguon khong hop le: $file" >&2; exit 1;
    }
  done
  for file in "${files[@]}"; do
    if [[ -f "$robot_dir/$file" ]] && cmp -s -- "$stage_dir/$file" "$robot_dir/$file"; then continue; fi
    if [[ -f "$robot_dir/$file" ]]; then
      mkdir -p "$backup_dir/source/$(dirname -- "$file")"
      cp -p -- "$robot_dir/$file" "$backup_dir/source/$file"
    fi
    install -D -m 644 -- "$stage_dir/$file" "$robot_dir/$file"
  done
elif [[ "$stage_dir" != "$robot_dir" ]]; then
  echo "Giai nen goi tu package_project.py, hoac chay script ngay trong $robot_dir." >&2
  exit 1
fi
chmod +x "$robot_dir/scripts/dashboard_server.py" "$robot_dir/scripts/run_robot.sh"
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
cd "$workspace"
colcon build --executor sequential --symlink-install --packages-select hiorobot --cmake-args -DBUILD_TESTING=OFF
if [[ "$app_only" == true ]]; then
  echo "DA CAP NHAT UNG DUNG. Backup (neu co thay file): $backup_dir"
  echo "Giu nguyen firmware Motion. Chua khoi dong robot; xem README.md."
  exit 0
fi
python3 - "$robot_dir" <<'PY'
import ast,sys
from pathlib import Path
for name in ('motor_guard.py','code.py'):
    ast.parse((Path(sys.argv[1])/'firmware/motion2350'/name).read_bytes())
PY
if ! mountpoint -q "$mount_dir"; then
  sudo mkdir -p "$mount_dir"
  sudo mount -o ro /dev/disk/by-label/CIRCUITPY "$mount_dir"
fi
[[ "$(findmnt -n -o LABEL --target "$mount_dir")" == CIRCUITPY ]] || {
  echo "Mount khong phai CIRCUITPY; dung cap nhat firmware." >&2; exit 1;
}
restore_ro() { sudo mount -o remount,ro "$mount_dir" || true; }
trap restore_ro EXIT
remounted=false
for name in motor_guard.py code.py; do
  source_file="$robot_dir/firmware/motion2350/$name"
  if cmp -s -- "$source_file" "$mount_dir/$name"; then
    echo "Giu firmware khong doi: $name"
    continue
  fi
  mkdir -p "$backup_dir/motion_before"
  [[ ! -f "$mount_dir/$name" ]] || cp -p "$mount_dir/$name" "$backup_dir/motion_before/$name"
  if [[ "$remounted" == false ]]; then sudo mount -o remount,rw "$mount_dir"; remounted=true; fi
  # Dependency first; CircuitPython may auto-reload after a file is replaced.
  sudo cp -- "$source_file" "$mount_dir/.hiorobot_update.tmp"
  sync
  sudo mv -- "$mount_dir/.hiorobot_update.tmp" "$mount_dir/$name"
  sync
  cmp -- "$source_file" "$mount_dir/$name"
done
restore_ro
trap - EXIT
python3 "$robot_dir/scripts/check_stop_firmware.py" --min-wheel-limit 12
echo "CAP NHAT HOAN TAT. Backup (neu co thay file): $backup_dir"
echo "Chua khoi dong robot. Huong dan chay: README.md."
