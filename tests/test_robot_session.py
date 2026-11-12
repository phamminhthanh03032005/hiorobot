import importlib.util
import json
import os
from pathlib import Path
import subprocess
import signal
import tempfile
import time
import unittest
from unittest.mock import patch

source = Path(__file__).resolve().parents[1]/'scripts/robot_session.py'
spec=importlib.util.spec_from_file_location('robot_session',source)
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class SessionTests(unittest.TestCase):
    def test_ssh_style_hangup_does_not_kill_launch(self):
        with tempfile.TemporaryDirectory() as directory:
            runner=Path(directory)/'src/hiorobot/scripts/run_robot.sh'
            runner.parent.mkdir(parents=True)
            runner.write_text('#!/bin/bash\nexec sleep 120\n')
            snippet=('import runpy,time; ns=runpy.run_path('+repr(str(source))+'); '
                     'ns["RobotSession"]('+repr(directory)+').start(); time.sleep(30)')
            starter=subprocess.Popen(['python3','-c',snippet],start_new_session=True,
                                     stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            manager=module.RobotSession(directory)
            try:
                deadline=time.monotonic()+4
                while not manager.record_path.exists() and time.monotonic()<deadline:time.sleep(.05)
                record=manager.record();self.assertTrue(manager.alive(record))
                os.killpg(starter.pid,signal.SIGHUP);starter.wait(timeout=3)
                self.assertTrue(manager.alive(record),'SSH-style hangup killed the detached launch')
            finally:
                if starter.poll() is None:starter.terminate();starter.wait(timeout=3)
                manager.stop()

    def test_detach_idempotence_logs_and_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace=Path(directory)
            runner=workspace/'src/hiorobot/scripts/run_robot.sh'
            runner.parent.mkdir(parents=True)
            runner.write_text('#!/bin/bash\necho TEST_SESSION_READY\nexec sleep 120\n')
            # The starter process exits. The managed session must remain alive.
            result=subprocess.run(['python3',str(source),'start','--workspace',directory],
                                  capture_output=True,text=True,timeout=5)
            self.assertEqual(result.returncode,0,result.stderr)
            manager=module.RobotSession(directory)
            record=manager.record()
            try:
                self.assertTrue(manager.alive(record))
                duplicate,started=manager.start()
                self.assertFalse(started)
                self.assertEqual(record['pid'],duplicate['pid'])
                self.assertIn('TEST_SESSION_READY',manager.logs(10))
                self.assertTrue(manager.stop())
                self.assertFalse(manager.alive(record))
                self.assertFalse(manager.stop())
            finally:manager.stop()

    def test_pid_reuse_or_other_boot_never_signalled(self):
        with tempfile.TemporaryDirectory() as directory:
            manager=module.RobotSession(directory)
            for data in (dict(pid=os.getpid(),start='0',boot=manager.boot),
                         dict(pid=99999,start='1',boot='another-boot')):
                manager.record_path.write_text(json.dumps(data))
                with patch('os.killpg') as kill:
                    self.assertFalse(manager.stop());kill.assert_not_called()


if __name__=='__main__':unittest.main()
