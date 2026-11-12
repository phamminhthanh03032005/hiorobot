"""Stop-failure regression through real ROS driver/controllers/EKF, fake USB only.

Must use an isolated domain. The emulated Motion uses the same MotorGuard and
bounded writer as firmware. This is not electrical/hardware validation.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import pty
import re
import select
import shlex
import signal
import sys
import tempfile
import threading
import time
import tty

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from hiorobot.srv import DashboardCommand

ROOT=Path(__file__).resolve().parents[1]
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,ROOT/path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module
motor=load('motor_guard','firmware/motion2350/motor_guard.py')
session_module=load('robot_session','scripts/robot_session.py')


def main():
    assert os.environ.get('ROS_DOMAIN_ID','0')!='0','Use an isolated test domain'
    legacy=os.environ.get('HIOROBOT_TEST_LEGACY_FIRMWARE')=='1'
    limited=os.environ.get('HIOROBOT_TEST_SMALL_LIMIT')=='1'
    master,slave=pty.openpty();tty.setraw(slave);os.set_blocking(master,False)
    device=os.ttyname(slave)
    finished=threading.Event();target=[0.]*4;positions=[0.]*4
    guard=motor.MotorGuard(limit=2.0 if limited else 12.0);writer=motor.TelemetryWriter()
    class Serial:
        def write(self,data):
            try:return os.write(master,data)
            except BlockingIOError:return 0
    serial=Serial()
    def firmware():
        previous=time.monotonic();sequence=0
        while not finished.is_set():
            now=time.monotonic();guard.check(now,True)
            if select.select([master],[],[],.002)[0]:
                try:guard.receive(os.read(master,512),now)
                except BlockingIOError:pass
            if not writer.service(serial,now):guard.trip('usb_tx_timeout')
            target[:]=guard.check(now,True)
            if now-previous<.033:continue
            dt=now-previous;previous=now;sequence+=1
            positions[:]=[p+v*dt for p,v in zip(positions,target)]
            yaw=((target[1]+target[3])-(target[0]+target[2]))*.0325/(2*.243)
            packet=dict(p=positions[:],v=target[:],sensor_version=1,imu_ok=True,
                gyro=[-.3*yaw,-.047*yaw,.953*yaw],accel=[-2.69348,-.42617,8.55448],
                gz=yaw,d=75.,d_ok=True,d_seq=sequence,d_age=0.)
            if not legacy:packet.update(safety_version=2,hw_watchdog=True,cmd_armed=guard.armed,
                wheel_speed_limit=guard.limit)
            writer.queue((json.dumps(packet)+'\n').encode(),now)
    worker=threading.Thread(target=firmware,daemon=True);worker.start()
    rclpy.init();node=Node('full_stop_probe');status={};odom=[]
    node.create_subscription(String,'/dashboard/status',lambda m:status.update(json.loads(m.data)),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry,'/odometry/filtered',odom.append,qos_profile_sensor_data)
    scan_pub=node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    def scan():
        m=LaserScan();m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id='laser_frame'
        m.angle_min=-math.pi;m.angle_max=math.pi;m.angle_increment=2*math.pi/359
        m.range_min=.15;m.range_max=12.;m.scan_time=.1
        m.ranges=[min(3/max(abs(math.cos(-math.pi+i*m.angle_increment)),1e-6),
                         2/max(abs(math.sin(-math.pi+i*m.angle_increment)),1e-6)) for i in range(360)]
        scan_pub.publish(m)
    node.create_timer(.1,scan)
    cmd=node.create_publisher(String,'/dashboard/drive',1)
    rpc=node.create_client(DashboardCommand,'/dashboard/command')
    executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
    temp=tempfile.TemporaryDirectory(prefix='hiorobot-stop-test-')
    session=session_module.RobotSession(temp.name);session.runner.parent.mkdir(parents=True)
    launch=['ros2','launch','hiorobot','launch_real.launch.py','serial_port:='+device,
            'lidar:=false','foxglove:=false','rosbridge:=false','maps_dir:=/tmp/hiorobot-stop-test-maps']
    session.runner.write_text('#!/bin/bash\nexec '+shlex.join(launch)+'\n')
    record,_=session.start();frozen=None
    def wait(predicate,seconds=40,allow_exit=False):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if predicate():return
            if not allow_exit and not session.alive(record):raise RuntimeError(session.logs(35))
            time.sleep(.05)
        raise RuntimeError('Timeout; status='+str(status)+' log='+record['log'])
    def send(lin=0.,ang=0.,held=False,token=None):
        data=dict(lease=token or status.get('drive_lease',''),client='test',held=held,linear=lin,angular=ang)
        cmd.publish(String(data=json.dumps(data)))
    def arm():
        future=rpc.call_async(DashboardCommand.Request(action='drive_enable'))
        wait(future.done,5);assert future.result().success,future.result().message
        for _ in range(4):send();time.sleep(.1)
        wait(lambda:status.get('ready',False),3)
    def move():
        for _ in range(8):send(.04,held=True);time.sleep(.1)
        assert max(map(abs,target))>.8,('No motion',target,status)
    def process_pid(label):
        text=Path(record['log']).read_text()
        match=re.search(re.escape(label)+r'-\d+\]: process started with pid \[(\d+)\]',text)
        assert match,(label,text[-3000:])
        return int(match[1])
    try:
        if legacy or limited:
            wait(lambda:not session.alive(record),15,True)
            expected='Firmware wheel speed limit' if limited else 'requires safety firmware v2'
            assert expected in Path(record['log']).read_text()
            assert max(map(abs,target))==0.
            print('PASS: incompatible firmware rejected; no motion activation',flush=True)
            return
        wait(lambda:all(status.get(k,False) for k in ('base_active','imu_ready','scan','slam_active')))
        assert not status['ready'] and not status['motion_enabled'],'Motion was not inhibited at startup'
        client=node.create_client(GetParameters,'/diff_cont/get_parameters')
        query=client.call_async(GetParameters.Request(names=['enable_odom_tf']));wait(query.done,5)
        assert not query.result().values[0].bool_value
        print('PASS: full launch + firmware metadata; default inhibit; single odom TF',flush=True)
        arm();move();time.sleep(.6)
        assert max(map(abs,target))<.001,'Input loss did not stop serial outputs'
        for _ in range(5):send(.04,held=True);time.sleep(.1)
        assert max(map(abs,target))<.001,'Positive messages auto-resumed after a stop'
        print('PASS: client silence stops and latches; fresh positive cannot auto-resume',flush=True)
        arm();token=status['drive_lease']
        for _ in range(16):send(.04,held=True,token=token);time.sleep(.1)
        assert max(map(abs,target))<.001,'Old network commands renewed their own lease'
        print('PASS: continuously arriving expired commands stay stopped',flush=True)
        arm()
        assert status.get('max_linear')==.35 and status.get('max_angular')==2.
        for _ in range(6):send(.35,held=True);time.sleep(.1)
        assert all(10.5<v<=12. for v in target),('Straight speed still clamped',target)
        for _ in range(6):send(0.,2.,True);time.sleep(.1)
        assert target[0]<-7. and target[1]>7.,('Turn speed still clamped',target)
        for _ in range(6):send(.35,2.,True);time.sleep(.1)
        assert 11.9<=max(target)<=12.001,('Combined wheel limit failed',target)
        expected_ratio=(.35-.243)/(.35+.243)
        assert abs(target[0]/target[1]-expected_ratio)<.002,('Wheel scaling changed turn ratio',target)
        time.sleep(.6)
        assert max(map(abs,target))<.001
        wait(lambda:not status.get('motion_enabled'),3)
        assert status.get('max_linear')==.35 and status.get('max_angular')==2.
        print('PASS: 0.35 m/s straight, 2 rad/s turning; combined wheel scaling; reconnect keeps speed range',flush=True)
        arm();move();frozen=process_pid('dashboard_server.py');os.kill(frozen,signal.SIGSTOP)
        time.sleep(.85)
        assert max(map(abs,target))<.001,'Frozen gateway did not trigger controller timeout'
        os.kill(frozen,signal.SIGCONT);frozen=None;time.sleep(.7)
        print('PASS: frozen Pi gateway -> real diff controller timeout -> zero serial',flush=True)
        arm();move();frozen=process_pid('ros2_control_node');os.kill(frozen,signal.SIGSTOP)
        time.sleep(.8)
        assert max(map(abs,target))<.001,'Frozen host control left emulated Motion running'
        assert not guard.armed
        os.kill(frozen,signal.SIGCONT);frozen=None;time.sleep(.5)
        assert max(map(abs,target))<.001,'Control resumed without firmware guard recovery'
        print('PASS: frozen controller -> firmware command/TX guard; no automatic resume',flush=True)
    finally:
        if frozen is not None:
            try:os.kill(frozen,signal.SIGCONT)
            except ProcessLookupError:pass
        session.stop()
        Path('/tmp/hiorobot-full-stop.log').write_text(Path(record['log']).read_text())
        temp.cleanup();finished.set();worker.join(timeout=2);os.close(master);os.close(slave)
        executor.shutdown();spin.join(timeout=2);node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
