"""Test our real launch node's retry behavior using a fake Slamtec executable."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessStart
from launch.events import Shutdown


class LidarRetryTests(unittest.TestCase):
    def test_failed_start_retries_only_driver_and_shutdown_stops_retries(self):
        source=Path(__file__).resolve().parents[1]/'launch/launch_real.launch.py'
        spec=importlib.util.spec_from_file_location('real_launch',source)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory(prefix='hiorobot-lidar-retry-') as directory:
            root=Path(directory)
            marker=root/'share/ament_index/resource_index/packages/sllidar_ros2'
            marker.parent.mkdir(parents=True);marker.touch()
            binary=root/'lib/sllidar_ros2/sllidar_node'
            binary.parent.mkdir(parents=True)
            counter=root/'counter'
            captured=root/'parameters.json'
            binary.write_text('#!/usr/bin/env python3\n'+
                'import json,sys,time,yaml\nfrom pathlib import Path\n'+
                f'p=Path({str(counter)!r})\nn=int(p.read_text())+1 if p.exists() else 1\np.write_text(str(n))\n'+
                f'out=Path({str(captured)!r})\n'+
                'for i,arg in enumerate(sys.argv):\n'+
                ' if arg=="--params-file":out.write_text(json.dumps(yaml.safe_load(Path(sys.argv[i+1]).read_text())))\n'+
                'if n==1:sys.exit(255)\ntime.sleep(60)\n')
            binary.chmod(0o755)
            saved=os.environ.get('AMENT_PREFIX_PATH','')
            os.environ['AMENT_PREFIX_PATH']=str(root)+':'+saved
            try:
                node=module.lidar_driver('/dev/test-lidar-only')
                starts=[]
                def started(event,context):
                    starts.append(event.pid)
                    if len(starts)==2:
                        return [TimerAction(period=.4,actions=[EmitEvent(event=Shutdown(reason='test done'))])]
                    return []
                service=LaunchService()
                service.include_launch_description(LaunchDescription([
                    RegisterEventHandler(OnProcessStart(target_action=node,on_start=started)),node,
                    TimerAction(period=12.,actions=[EmitEvent(event=Shutdown(reason='test timeout'))]),
                ]))
                service.run()
                self.assertEqual(len(starts),2,'Failed driver did not respawn')
                self.assertEqual(counter.read_text(),'2','Driver restarted after parent shutdown')
                content=json.loads(captured.read_text())
                params=next(iter(content.values()))['ros__parameters']
                self.assertEqual(params['serial_port'],'/dev/test-lidar-only')
                self.assertEqual(params['serial_baudrate'],115200)
                self.assertEqual(params['frame_id'],'laser_frame')
                self.assertIs(params['angle_compensate'],True)
                self.assertIs(params['use_sim_time'],False)
            finally:os.environ['AMENT_PREFIX_PATH']=saved


if __name__=='__main__':unittest.main()
