import importlib.util
import json
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,ROOT/path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module
motor=load('motor_guard','firmware/motion2350/motor_guard.py')
drive=load('drive_lease','scripts/drive_lease.py')


class StopTests(unittest.TestCase):
    def test_csharp_integer_zero_and_axis_commands_keep_float_types(self):
        guard=drive.DriveLease(.05,.3)
        token=guard.issue(0.)
        for index,(lin,ang,held) in enumerate(((0,0,False),(.04,0,True),
                (0,.2,True),(0,-.2,True),(0,0,False))):
            packet=json.loads(json.dumps(dict(lease=token,client='csharp',
                linear=lin,angular=ang,held=held)))
            guard.receive(packet,.01*(index+1),True)
            self.assertTrue(guard.armed)
            self.assertTrue(all(type(v) is float for v in guard.target),guard.target)
            self.assertEqual(guard.target,(lin,ang))

    def test_motor_timeout_latches_and_needs_zero(self):
        guard=motor.MotorGuard()
        guard.accept('CMD,2,2,2,2',0)
        self.assertEqual(guard.target,[0]*4)
        guard.accept('CMD,0,0,0,0',.01)
        guard.accept('CMD,2,2,2,2',.1)
        self.assertEqual(guard.target,[2]*4)
        guard.check(.46,True)
        self.assertFalse(guard.armed)
        guard.accept('CMD,2,2,2,2',.47)
        self.assertEqual(guard.target,[0]*4)
        guard.accept('CMD,0,0,0,0',.48)
        guard.accept('CMD,1,1,1,1',.49)
        self.assertEqual(guard.target,[1]*4)
        guard.check(.5,False)
        self.assertEqual(guard.target,[0]*4)
        self.assertFalse(guard.armed)

    def test_motor_bad_packet_is_atomic_stop(self):
        for bad in ('CMD,1,nan,1,1','CMD,1,inf,1,1','CMD,2,2,no,2','CMD,7,0,0,0','CMD,2,2'):
            guard=motor.MotorGuard();guard.accept('CMD,0,0,0,0',0)
            guard.accept('CMD,2,2,2,2',.01);guard.accept(bad,.02)
            self.assertFalse(guard.armed,bad);self.assertEqual(guard.target,[0]*4)

    def test_partial_input_and_tx_backpressure(self):
        guard=motor.MotorGuard();guard.receive(b'CMD,0,0',0)
        guard.receive(b',0,0\nCMD,2,2,2,2\n',.01)
        self.assertEqual(guard.target,[2]*4)
        guard.receive(b'x'*200,.02);self.assertFalse(guard.armed)
        writer=motor.TelemetryWriter()
        class Blocked:
            def write(self,data):return 0
        writer.queue(b'{"example":1}\n',0)
        self.assertTrue(writer.service(Blocked(),.1))
        self.assertFalse(writer.service(Blocked(),.21))
        self.assertEqual(writer.pending,b'\n')

    def test_lease_expiry_no_replay_or_auto_resume(self):
        guard=drive.DriveLease()
        token=guard.issue(0)
        def message(held=True,lease=token):
            return dict(lease=lease,client='one',held=held,linear=.08 if held else 0.,angular=0.)
        guard.receive(message(),.01,True);self.assertFalse(guard.armed)
        guard.receive(message(False),.02,True)
        guard.receive(message(),.03,True);self.assertEqual(guard.tick(.04,True),(.08,0.))
        guard.tick(.34,True);self.assertFalse(guard.armed)
        guard.receive(message(),.35,True);self.assertEqual(guard.target,(0.,0.))
        fresh=guard.issue(.9)
        guard.receive(message(False,fresh),.91,True)
        guard.receive(message(True,fresh),.92,True)
        for now in (1.0,1.2,1.4,1.6):guard.receive(message(True,fresh),now,True)
        # Even continuously arriving messages cannot extend their old Pi-issued lease.
        guard.receive(message(True,fresh),1.71,True)
        self.assertFalse(guard.armed);self.assertEqual(guard.target,(0.,0.))
        newest=guard.issue(1.72)
        guard.receive(message(True,newest),1.73,True)
        self.assertEqual(guard.target,(0.,0.))
        guard.receive(message(False,newest),1.74,True)
        guard.receive(message(True,newest),1.75,True)
        self.assertEqual(guard.target,(.08,0.))
        guard.tick(1.76,False);self.assertEqual(guard.target,(0.,0.))


if __name__=='__main__':unittest.main()
