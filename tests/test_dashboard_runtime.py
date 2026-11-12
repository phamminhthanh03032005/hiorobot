"""Real ROS/SLAM integration without hardware; never use this domain on the Pi.

Run after sourcing the isolated hiorobot build. Publishes synthetic sensors and
controller health; SLAM Toolbox itself is the installed Jazzy executable.
"""
import importlib.util
import math
from pathlib import Path
import sys
import json
import tempfile
import threading
import time
import unittest

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String
from rclpy.serialization import serialize_message, deserialize_message
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from hiorobot.srv import DashboardCommand

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
spec = importlib.util.spec_from_file_location('dashboard_server',
    Path(__file__).resolve().parents[1]/'scripts/dashboard_server.py')
runtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runtime)


class MathTests(unittest.TestCase):
    def test_csharp_zero_uses_ros_float64_conversion(self):
        guard=runtime.DriveLease(.05,.3)
        token=guard.issue(0.)
        for index,(lin,ang,held) in enumerate(((0,0,False),(.04,0,True),
                (0,.2,True),(0,-.2,True),(0,0,False))):
            packet=json.loads(json.dumps(dict(lease=token,client='csharp',
                linear=lin,angular=ang,held=held)))
            guard.receive(packet,.01*(index+1),True)
            message=TwistStamped()
            message.twist.linear.x,message.twist.angular.z=guard.target
            received=deserialize_message(serialize_message(message),TwistStamped)
            self.assertEqual(received.twist.linear.x,lin)
            self.assertEqual(received.twist.angular.z,ang)

    def test_path_and_export(self):
        with tempfile.TemporaryDirectory() as directory:
            prefix = runtime.map_prefix(directory, 'room_1')
            for invalid in ('../escape', '', '/tmp/out', 'a.pgm', 'x y', '$(x)'):
                with self.assertRaises(ValueError): runtime.map_prefix(directory, invalid)
            outside = Path(directory).parent/'outside-target.data'
            Path(str(prefix)+'.data').symlink_to(outside)
            with self.assertRaises(ValueError): runtime.map_prefix(directory, 'room_1')
            Path(str(prefix)+'.data').unlink()
            grid=OccupancyGrid()
            grid.info.width=2; grid.info.height=2; grid.info.resolution=.05
            grid.info.origin.position.x=-1.; grid.info.origin.orientation.w=1.
            grid.data=[0,100,-1,50]
            runtime.write_grid(prefix,grid)
            self.assertEqual(Path(str(prefix)+'.pgm').read_bytes(),b'P5\n2 2\n255\n'+bytes([205,127,254,0]))


class SyntheticBase(Node):
    def __init__(self):
        super().__init__('dashboard_test_base')
        self.live=True
        self.outputs=[]
        self.odom=self.create_publisher(Odometry,'/odom',qos_profile_sensor_data)
        self.filtered=self.create_publisher(Odometry,'/odometry/filtered',qos_profile_sensor_data)
        self.imu=self.create_publisher(Imu,'/imu/ekf',qos_profile_sensor_data)
        self.scan=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.ready=self.create_publisher(Bool,'/imu/ready',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd=self.create_publisher(Twist,'/dashboard/cmd_vel',1)
        self.drive=self.create_publisher(String,'/dashboard/drive',1)
        self.create_subscription(TwistStamped,'/cmd_vel',lambda m:self.outputs.append((time.monotonic(),m)),10)
        self.create_service(ListControllers,'/controller_manager/list_controllers',self.controllers)
        self.broadcaster=TransformBroadcaster(self)
        self.static=StaticTransformBroadcaster(self)
        laser=TransformStamped()
        laser.header.frame_id='base_link';laser.child_frame_id='laser_frame'
        laser.transform.rotation.w=1.;laser.transform.translation.x=-.08
        self.static.sendTransform(laser)
        self.create_timer(.05,self.publish)

    def controllers(self,request,response):
        response.controller=[ControllerState(name='diff_cont',state='active'),
                             ControllerState(name='joint_broad',state='active')]
        return response

    def publish(self):
        if not self.live:return
        stamp=self.get_clock().now().to_msg()
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom'
        odom.child_frame_id='base_link';odom.pose.pose.orientation.w=1.
        self.odom.publish(odom);self.filtered.publish(odom)
        imu=Imu();imu.header.stamp=stamp;imu.header.frame_id='base_link';self.imu.publish(imu)
        self.ready.publish(Bool(data=True))
        tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='odom'
        tf.child_frame_id='base_link';tf.transform.rotation.w=1.;self.broadcaster.sendTransform(tf)
        scan=LaserScan();scan.header.stamp=stamp;scan.header.frame_id='laser_frame'
        scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=2*math.pi/359
        scan.range_min=.15;scan.range_max=12.;scan.scan_time=.05
        scan.ranges=[min(3/max(abs(math.cos(-math.pi+i*scan.angle_increment)),1e-6),
                         2/max(abs(math.sin(-math.pi+i*scan.angle_increment)),1e-6)) for i in range(360)]
        self.scan.publish(scan)


class RuntimeTests(unittest.TestCase):
    def test_real_slam_and_watchdog(self):
        self.assertNotEqual(__import__('os').environ.get('ROS_DOMAIN_ID','0'),'0',
                            'Use an isolated ROS_DOMAIN_ID for this test')
        self.temp=tempfile.TemporaryDirectory(prefix='hiorobot-dashboard-test-')
        rclpy.init(args=['--ros-args','-p','maps_dir:='+self.temp.name])
        server=runtime.DashboardServer()
        base=SyntheticBase()
        executor=MultiThreadedExecutor(num_threads=6)
        executor.add_node(server);executor.add_node(base)
        thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
        def wait(predicate,timeout=35):
            end=time.monotonic()+timeout
            while time.monotonic()<end:
                if predicate():return
                time.sleep(.05)
            self.fail('Timed out. State: '+str(server.state()))
        client=base.create_client(DashboardCommand,'/dashboard/command')
        def call(action,name='',x=0.,y=0.,yaw=0.):
            future=client.call_async(DashboardCommand.Request(action=action,map_name=name,x=x,y=y,yaw=yaw))
            wait(future.done,45)
            return future.result()
        try:
            wait(lambda:server.state()['slam_active'] and server.map is not None
                 and not server.drive_reason(include_inhibit=False))
            print('PASS: real SLAM lifecycle active and /map received',flush=True)
            def send(lin=0,held=False,ang=0):
                base.drive.publish(String(data=json.dumps(dict(
                    lease=server.state()['drive_lease'],client='runtime-test',
                    linear=lin,angular=ang,held=held))))
            self.assertFalse(server.state()['ready'])
            self.assertEqual(server.state()['release_version'],5)
            self.assertTrue(call('drive_enable').success)
            send();wait(lambda:server.state()['ready'],2)
            self.assertEqual(server.state()['max_linear'],.35)
            self.assertEqual(server.state()['max_angular'],2.)
            for _ in range(3):send(.04,True);time.sleep(.1)
            self.assertFalse(call('drive_enable').success)
            send();wait(lambda:server.state()['ready'],2)
            self.assertTrue(call('drive_enable').success)
            send();wait(lambda:server.state()['ready'],2)
            for _ in range(3):send(.35,True,2.);time.sleep(.1)
            self.assertTrue(any(m.twist.linear.x==.35 and m.twist.angular.z==2. for _,m in base.outputs))
            send();time.sleep(.1)
            for _ in range(5):send(.04,True);time.sleep(.1)
            wait(lambda:any(m.twist.linear.x>.03 for _,m in base.outputs),2)
            for direction in (.2,-.2):
                for _ in range(3):send(0,True,direction);time.sleep(.1)
                self.assertTrue(any(m.twist.angular.z==direction for _,m in base.outputs),
                    (direction,server.state(),[(m.twist.linear.x,m.twist.angular.z) for _,m in base.outputs[-8:]]))
            send();time.sleep(.15)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            self.assertEqual(base.outputs[-1][1].twist.angular.z,0.)
            time.sleep(.5)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            self.assertFalse(server.motion_enabled)
            self.assertEqual(server.state()['max_linear'],.35)
            self.assertEqual(server.state()['max_angular'],2.)
            # Reconnect without a bench step: held movement cannot resume by itself.
            send(.35,True,2.);time.sleep(.2)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            self.assertTrue(call('drive_enable').success)
            send(.35,True,2.);time.sleep(.15)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            send();wait(lambda:server.state()['ready'],2)
            for _ in range(3):send(.35,True,2.);time.sleep(.1)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,.35)
            send();time.sleep(.1)
            self.assertLess(abs(time.time()-base.outputs[-1][1].header.stamp.sec),2)
            base.live=False
            time.sleep(1.2)
            send(.04,True);time.sleep(.2)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            base.live=True
            wait(lambda:not server.drive_reason(include_inhibit=False))
            self.assertTrue(call('drive_enable').success)
            send();wait(lambda:server.state()['ready'],2)
            send(float('nan'),True);time.sleep(.2)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            command=Twist();command.linear.x=.04
            base.cmd.publish(command);time.sleep(.2)
            self.assertEqual(base.outputs[-1][1].twist.linear.x,0.)
            self.assertFalse(server.motion_enabled)
            print('PASS: leased drive, Pi timestamps, stop timeout, stale-sensor/NaN/legacy rejection',flush=True)
            saved=call('save','integration_room')
            self.assertTrue(saved.success,saved.message)
            for ext in ('.data','.posegraph','.pgm','.yaml'):
                self.assertGreater((server.maps_dir/('integration_room'+ext)).stat().st_size,0)
            duplicate=call('save','integration_room');self.assertFalse(duplicate.success)
            self.assertFalse(call('localization','../outside').success)
            print('PASS: actual serialize_map and 4 exported files; no overwrite or path escape',flush=True)
            previous=server.generation
            result=call('mapping');self.assertTrue(result.success,result.message)
            self.assertGreater(server.generation,previous)
            wait(lambda:server.map is not None)
            result=call('localization','integration_room',.2,-.1,.1)
            self.assertTrue(result.success,result.message)
            self.assertEqual(server.mode,'localization')
            import yaml
            params=yaml.safe_load(Path(server.param_path).read_text())['slam_toolbox']['ros__parameters']
            self.assertEqual(params['map_start_pose'],[.2,-.1,.1])
            wait(lambda:server.map is not None)
            print('PASS: new mapping session, reload dedicated localization with explicit pose',flush=True)
            print('MAPS_DIR='+str(server.maps_dir),flush=True)
            # Optional live endpoint for the Windows C# protocol test; no hardware.
            import os, subprocess
            bridge = os.environ.get('HIOROBOT_ROSBRIDGE_EXEC')
            if bridge:
                process = subprocess.Popen(['python3', bridge, '--ros-args', '-p', 'port:=19090',
                    '-p', 'default_call_service_timeout:=60.0',
                    '-p', 'use_compression:=true'], start_new_session=True)
                print('E2E_READY=ws://localhost:19090',flush=True)
                try:
                    flag = Path('/tmp/hiorobot-csharp-test.done')
                    flag.unlink(missing_ok=True)
                    wait(flag.exists,60)
                finally:
                    import signal
                    os.killpg(process.pid,signal.SIGINT)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        # Mirror ROS launch teardown if rosbridge worker threads linger.
                        os.killpg(process.pid,signal.SIGTERM)
                        try: process.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            os.killpg(process.pid,signal.SIGKILL)
                            process.wait(timeout=3)
        finally:
            server.close();executor.shutdown();thread.join(timeout=3)
            server.destroy_node();base.destroy_node();rclpy.shutdown();self.temp.cleanup()


if __name__=='__main__':
    unittest.main(argv=[__import__('sys').argv[0]])
