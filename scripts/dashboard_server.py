#!/usr/bin/env python3
"""Pi side of the C# dashboard: command watchdog, health and SLAM sessions.

Only this process owns SLAM. Changing maps restarts SLAM, preserving the running
base and EKF. Velocity commands are stamped on the Pi, never with Windows time.
"""

import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
from datetime import datetime
from tempfile import NamedTemporaryFile

import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from hiorobot.srv import DashboardCommand
from drive_lease import DriveLease


def map_prefix(directory, name):
    """Keep dashboard file operations inside its map directory; no shell paths."""
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,95}', name):
        raise ValueError('Ten map chi dung chu, so, _ va -, khong kem duoi file.')
    root = Path(directory).expanduser().resolve()
    prefix = root / name
    for suffix in ('.data', '.posegraph', '.yaml', '.pgm'):
        if not Path(str(prefix) + suffix).resolve().is_relative_to(root):
            raise ValueError('Duong dan map nam ngoai maps_dir.')
    return prefix


def write_grid(prefix, grid):
    """Export the ROS occupancy grid as the usual PGM + YAML pair."""
    w, h, res = grid.info.width, grid.info.height, grid.info.resolution
    if w <= 0 or h <= 0 or w * h != len(grid.data) or not math.isfinite(res) or res <= 0:
        raise ValueError('OccupancyGrid khong hop le.')
    origin = grid.info.origin
    q = origin.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    pixels = bytearray()
    for row in range(h - 1, -1, -1):
        for value in grid.data[row*w:(row+1)*w]:
            pixels.append(205 if value < 0 else round((100 - min(value, 100))*254/100))
    Path(str(prefix) + '.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode() + pixels)
    metadata = dict(image=prefix.name + '.pgm', mode='trinary', resolution=float(res),
                    origin=[origin.position.x, origin.position.y, yaw], negate=0,
                    occupied_thresh=0.65, free_thresh=0.196)
    Path(str(prefix) + '.yaml').write_text(yaml.safe_dump(metadata))


class DashboardServer(Node):
    def __init__(self):
        super().__init__('dashboard_server')
        self.declare_parameter('maps_dir', str(Path.home() / 'hiorobot_ws/maps'))
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('map_file', '')
        self.declare_parameter('initial_pose', '[0.0, 0.0, 0.0]')
        self.declare_parameter('start_slam', True)  # false only in integration tests
        self.declare_parameter('max_linear', 0.35)
        self.declare_parameter('max_angular', 2.0)
        self.maps_dir = Path(self.get_parameter('maps_dir').value).expanduser().resolve()
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.drive = DriveLease(self.max_linear, self.max_angular)
        if not all(math.isfinite(v) and 0 < v <= cap for v, cap in
                   ((self.max_linear, 0.35), (self.max_angular, 2.0))):
            raise ValueError('Drive limits: <= 0.35 m/s, 2.0 rad/s')
        self.motion_enabled = False
        self.lock = threading.RLock()
        self.operation = threading.Lock()
        self.closing = threading.Event()
        self.group = ReentrantCallbackGroup()
        self.seen = {}
        self.imu_ready = False
        self.base_active = False
        self.slam_active = False
        self.busy = True
        self.error = ''
        self.mode = self.get_parameter('mode').value
        self.generation = 0
        self.selected_map = ''
        self.child = None
        self.param_path = None
        self.map = None
        self.last_command = 0.0
        self.target = (0.0, 0.0)
        self.query_futures = {}
        self.qos_latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/dashboard/status', self.qos_latched)
        self.pose_pub = self.create_publisher(PoseStamped, '/dashboard/pose', 5)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        self.create_subscription(Twist, '/dashboard/cmd_vel', self.command, 1)
        self.create_subscription(String, '/dashboard/drive', self.leased_command, 1)
        self.create_subscription(Bool, '/imu/ready', self.ready, self.qos_latched)
        for topic, kind in (('/odom', Odometry), ('/odometry/filtered', Odometry),
                            ('/imu/ekf', Imu), ('/scan', LaserScan),
                            ('/ultrasonic/range', Range)):
            self.create_subscription(kind, topic, lambda msg, t=topic: self.mark(t, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.receive_map, self.qos_latched)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.controllers = self.create_client(ListControllers,
            '/controller_manager/list_controllers', callback_group=self.group)
        self.lifecycle = self.create_client(GetState, '/slam_toolbox/get_state',
                                             callback_group=self.group)
        self.serialize = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map',
                                             callback_group=self.group)
        self.create_service(DashboardCommand, '/dashboard/command', self.request,
                            callback_group=self.group)
        # One mutually exclusive timer owns outgoing velocity messages.
        self.create_timer(0.1, self.tick)
        self.create_timer(0.5, self.report)
        self.create_timer(1.0, self.poll_nodes)
        self.worker = threading.Thread(target=self.initial_session, daemon=True)
        self.worker.start()

    def mark(self, topic, msg):
        # Reject old replayed measurements by comparing their ROS stamps on the Pi.
        age = (self.get_clock().now().nanoseconds -
               (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec))/1e9
        if -0.1 <= age <= 1.0:
            with self.lock:
                self.seen[topic] = time.monotonic()

    def ready(self, msg):
        with self.lock:
            self.imu_ready = msg.data

    def receive_map(self, msg):
        with self.lock:
            if not self.busy and msg.header.frame_id.lstrip('/') == 'map':
                self.map = msg

    def fresh(self, topic, seconds=1.0):
        return time.monotonic() - self.seen.get(topic, -math.inf) < seconds

    def drive_reason(self, include_inhibit=True):
        if self.busy: return 'Dang chuyen/luu map'
        if self.error: return self.error
        if not self.base_active: return 'Cho diff_cont va joint_broad active'
        if not self.imu_ready or not self.fresh('/imu/ekf', 0.5): return 'Cho IMU ready'
        if not self.fresh('/odom') or not self.fresh('/odometry/filtered'):
            return 'Thieu odometry moi'
        if not self.fresh('/scan'): return 'Thieu scan moi'
        if not self.slam_active: return 'Cho SLAM active'
        if include_inhibit and not self.motion_enabled:
            return 'Da dung/khoa chay; tha phim va bam Cho phep dieu khien'
        return ''

    def command(self, msg):
        # Legacy clients may stop, but cannot issue movement without a Pi lease.
        with self.lock:
            self.drive.trip()
            self.inhibit_motion()

    def inhibit_motion(self):
        self.motion_enabled = False
        self.drive.trip()

    def leased_command(self, msg):
        with self.lock:
            was_armed = self.drive.armed
            try:
                if len(msg.data) > 1024: raise ValueError()
                data = json.loads(msg.data)
                if not isinstance(data, dict): raise ValueError()
                self.drive.receive(data, time.monotonic(), not bool(self.drive_reason()))
            except (ValueError, TypeError):
                self.drive.trip()
            if was_armed and not self.drive.armed:
                self.inhibit_motion()

    def tick(self):
        with self.lock:
            was_armed = self.drive.armed
            lin, ang = self.drive.tick(time.monotonic(), not bool(self.drive_reason()))
            if was_armed and not self.drive.armed:
                self.inhibit_motion()
            out = TwistStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            # Keep the ROS boundary typed even if a command source uses JSON 0.
            out.twist.linear.x, out.twist.angular.z = float(lin), float(ang)
            self.cmd_pub.publish(out)

    def poll_nodes(self):
        for key, client, request in (
            ('base', self.controllers, ListControllers.Request()),
            ('slam', self.lifecycle, GetState.Request()),
        ):
            previous = self.query_futures.get(key)
            if previous is not None and not previous.done():
                if time.monotonic() - self.query_futures[key + '_time'] < 3.0: continue
                client.remove_pending_request(previous)
                with self.lock:
                    if key == 'base': self.base_active = False
                    else: self.slam_active = False
            if not client.service_is_ready():
                with self.lock:
                    if key == 'base': self.base_active = False
                    else: self.slam_active = False
                continue
            future = client.call_async(request)
            self.query_futures[key] = future
            self.query_futures[key + '_time'] = time.monotonic()
            generation = self.generation
            def done(future, key=key, generation=generation):
                try:
                    response = future.result()
                    with self.lock:
                        if key == 'base':
                            active = {c.name for c in response.controller if c.state == 'active'}
                            self.base_active = {'diff_cont', 'joint_broad'} <= active
                        elif generation == self.generation:
                            self.slam_active = response.current_state.id == 3
                except Exception as exc:
                    self.get_logger().warning(str(exc))
            future.add_done_callback(done)

    def state(self):
        with self.lock:
            names = sorted(p.stem for p in self.maps_dir.glob('*.posegraph')
                           if p.stat().st_size and (self.maps_dir/(p.stem+'.data')).is_file())
            return dict(mode=self.mode, generation=self.generation, map_name=self.selected_map,
                busy=self.busy, error=self.error,
                ready=not bool(self.drive_reason()) and self.drive.armed,
                reason=self.drive_reason() or ('' if self.drive.armed else 'Tha nut de mo khoa lai'),
                drive_protocol=2, drive_lease=self.drive.issue(time.monotonic()),
                drive_armed=self.drive.armed, motion_enabled=self.motion_enabled,
                release_version=5,
                imu_ready=self.imu_ready,
                base_active=self.base_active, slam_active=self.slam_active,
                scan=self.fresh('/scan'), odometry=self.fresh('/odometry/filtered'),
                ultrasonic=self.fresh('/ultrasonic/range'), maps=names,
                maps_dir=str(self.maps_dir), max_linear=self.drive.linear,
                max_angular=self.drive.angular)

    def report(self):
        with self.lock:
            if self.child is not None and self.child.poll() is not None and not self.busy:
                self.error = 'SLAM da dung; xem terminal Pi'
            self.status_pub.publish(String(data=json.dumps(self.state(), ensure_ascii=False)))
            if self.busy: return
            try:
                transform = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
                age = (self.get_clock().now().nanoseconds -
                    rclpy.time.Time.from_msg(transform.header.stamp).nanoseconds)/1e9
                if not -0.1 <= age <= 1.0: return
                pose = PoseStamped()
                pose.header = transform.header
                pose.pose.position.x = transform.transform.translation.x
                pose.pose.position.y = transform.transform.translation.y
                pose.pose.position.z = transform.transform.translation.z
                pose.pose.orientation = transform.transform.rotation
                self.pose_pub.publish(pose)
            except TransformException:
                pass

    def stop_slam(self):
        child, self.child = self.child, None
        if child is not None and child.poll() is None:
            for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                try:
                    os.killpg(child.pid, sig)
                    child.wait(timeout=wait)
                    break
                except ProcessLookupError: break
                except subprocess.TimeoutExpired: continue
        if self.param_path:
            Path(self.param_path).unlink(missing_ok=True)
            self.param_path = None

    def start_session(self, mode, prefix=None, pose=None):
        with self.lock:
            self.inhibit_motion()
            self.busy, self.target, self.last_command = True, (0.0, 0.0), 0.0
        self.tick()
        self.stop_slam()
        self.tf.clear()
        with self.lock:
            self.map, self.slam_active = None, False
            self.error = ''
            self.mode = mode
            self.selected_map = prefix.name if prefix else ''
            self.generation += 1
        package = Path(get_package_share_directory('hiorobot'))
        params = yaml.safe_load((package/'config'/('mapper_params_online_async.yaml'
            if mode == 'mapping' else 'mapper_params_localization.yaml')).read_text())
        values = params['slam_toolbox']['ros__parameters']
        if mode == 'localization':
            values.update(map_file_name=str(prefix), map_start_pose=pose)
        # Explicitly remove persisted startup hints when starting a fresh map.
        else:
            for key in ('map_file_name', 'map_start_pose', 'map_start_at_dock'):
                values.pop(key, None)
        with NamedTemporaryFile(mode='w', prefix='hiorobot-session-', suffix='.yaml',
                                delete=False) as stream:
            yaml.safe_dump(params, stream)
            self.param_path = stream.name
        executable = 'online_async_launch.py' if mode == 'mapping' else 'localization_launch.py'
        if self.get_parameter('start_slam').value:
            self.child = subprocess.Popen(['ros2', 'launch', 'slam_toolbox', executable,
                'use_sim_time:=false', 'autostart:=true', 'use_lifecycle_manager:=false',
                'slam_params_file:=' + self.param_path], start_new_session=True)
        deadline = time.monotonic() + 30
        while not self.closing.is_set() and time.monotonic() < deadline:
            if self.child is not None and self.child.poll() is not None:
                raise RuntimeError('SLAM khoi dong loi; xem log terminal Pi.')
            with self.lock:
                if self.slam_active:
                    self.busy = False
                    return
            self.closing.wait(0.1)
        raise RuntimeError('Chua thay SLAM active sau 30 s; xem log terminal Pi.')

    def initial_session(self):
        with self.operation:
            try:
                mode = self.get_parameter('mode').value
                if mode not in ('mapping', 'localization'): raise ValueError('mode invalid')
                raw = self.get_parameter('map_file').value
                prefix = Path(raw).expanduser().resolve() if raw else None
                pose = json.loads(self.get_parameter('initial_pose').value)
                if mode == 'localization': self.validate_graph(prefix, pose)
                self.start_session(mode, prefix, pose)
            except Exception as exc:
                with self.lock: self.error, self.busy = str(exc), False
                self.get_logger().error(str(exc))

    @staticmethod
    def validate_graph(prefix, pose):
        if prefix is None or not isinstance(pose, list) or len(pose) != 3 or not all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                for v in pose): raise ValueError('Can graph va vi tri ban dau [x,y,yaw].')
        for ext in ('.data', '.posegraph'):
            path = Path(str(prefix) + ext)
            if not path.is_file() or path.stat().st_size == 0:
                raise ValueError('Khong co file graph: ' + str(path))

    def await_service(self, client, request, timeout=30):
        if not client.wait_for_service(timeout_sec=2): raise RuntimeError('Dich vu SLAM chua san sang.')
        future = client.call_async(request)
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            client.remove_pending_request(future)
            raise RuntimeError('Dich vu SLAM het thoi gian cho; kiem tra file/log truoc khi thu lai.')
        return future.result()

    def request(self, req, resp):
        if not self.operation.acquire(blocking=False):
            resp.success, resp.message = False, 'Dang xu ly lenh truoc; vui long cho.'
            resp.state_json = json.dumps(self.state())
            return resp
        try:
            if req.action == 'drive_enable':
                with self.lock:
                    reason = self.drive_reason(include_inhibit=False)
                    if reason: raise ValueError(reason)
                    if self.drive.target != (0.0, 0.0):
                        raise ValueError('Tha phim/nut de xe dung truoc khi mo dieu khien.')
                    resp.message = 'Da cho phep dieu khien. Tha het phim/nut roi giu de chay.'
                    self.motion_enabled = True
                    self.drive.trip()
            elif req.action == 'list':
                resp.message = 'Da doc danh sach map tren Pi.'
            elif req.action == 'save':
                with self.lock:
                    grid = self.map
                    if self.busy or not self.slam_active or grid is None:
                        raise ValueError('Chua co map de luu.')
                    if self.mode != 'mapping': raise ValueError('Chi luu graph trong che do quet map.')
                    self.busy, self.target, self.last_command = True, (0.0, 0.0), 0.0
                self.tick()
                name = req.map_name or datetime.now().strftime('room_%Y%m%d_%H%M%S')
                prefix = map_prefix(self.maps_dir, name)
                if any(Path(str(prefix)+ext).exists() for ext in ('.data','.posegraph','.pgm','.yaml')):
                    raise ValueError('Ten map da ton tai; hay chon ten moi.')
                request = SerializePoseGraph.Request(filename=str(prefix))
                result = self.await_service(self.serialize, request)
                if result.result != 0: raise RuntimeError('SLAM khong ghi duoc pose graph.')
                self.validate_graph(prefix, [0, 0, 0])
                write_grid(prefix, grid)
                self.selected_map = name
                resp.message = 'Da luu 4 file: ' + str(prefix)
            elif req.action == 'mapping':
                self.start_session('mapping')
                resp.message = 'Da mo phien quet map moi.'
            elif req.action == 'localization':
                prefix = map_prefix(self.maps_dir, req.map_name)
                pose = [req.x, req.y, req.yaw]
                self.validate_graph(prefix, pose)
                self.start_session('localization', prefix, pose)
                resp.message = 'Da tai graph de dinh vi; can doi scan khop map.'
            else: raise ValueError('Lenh khong hop le.')
            resp.success = True
        except Exception as exc:
            resp.success, resp.message = False, str(exc)
            self.get_logger().warning(str(exc))
            # A failed switch must keep the drive gate closed.
            if req.action in ('mapping', 'localization') and self.busy:
                self.error = str(exc)
        finally:
            with self.lock:
                self.busy = False
                self.target, self.last_command = (0.0, 0.0), 0.0
                self.drive.trip()
            resp.state_json = json.dumps(self.state(), ensure_ascii=False)
            self.operation.release()
        return resp

    def close(self):
        self.closing.set()
        with self.lock:
            self.busy, self.target = True, (0.0, 0.0)
        if rclpy.ok(): self.tick()
        self.worker.join(timeout=2)
        with self.operation: self.stop_slam()


def main():
    rclpy.init()
    node = DashboardServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # ros2 launch may deliver SIGINT both to the process group and the node.
        # Finish reaping our SLAM child rather than interrupting cleanup twice.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
