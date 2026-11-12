"""Execute the actual firmware with virtual time/USB/PWM; not a hardware proof."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('motor_guard',ROOT/'firmware/motion2350/motor_guard.py')
guard=importlib.util.module_from_spec(spec);spec.loader.exec_module(guard)


class EndRun(BaseException):pass
class HardwareReset(BaseException):pass


def simulate(scenario):
    trace=[];channels=[];resets=[]
    clock=types.SimpleNamespace(t=0.,wd=None)
    def advance(dt):
        clock.t+=dt
        if clock.wd and clock.wd.mode is not None and clock.t-clock.wd.fed>clock.wd.timeout:
            for channel in channels:channel.duty_cycle=0
            resets.append(clock.t)
            raise HardwareReset()
        if clock.t>1.7:raise EndRun()
    def monotonic():advance(.001);return clock.t
    class PWM:
        def __init__(self,pin,frequency,duty_cycle):self.pin=pin;self.value=0;channels.append(self)
        @property
        def duty_cycle(self):return self.value
        @duty_cycle.setter
        def duty_cycle(self,value):self.value=value;trace.append((clock.t,self.pin,value))
    class Encoder:
        def __init__(self,*args,**kwargs):self.position=0
    class I2C:
        def __init__(self,*args,**kwargs):pass
        def try_lock(self):return True
        def scan(self):return []
        def unlock(self):pass
        def deinit(self):pass
    class Pin:
        def __init__(self,*args,**kwargs):self.value=False
        def switch_to_output(self,value=False):self.value=value
        def deinit(self):pass
    class Pulse:
        def __init__(self,*args,**kwargs):pass
        def clear(self):pass
        def pause(self):pass
        def resume(self):pass
        def __len__(self):return 0
        def deinit(self):pass
    class Watchdog:
        def __init__(self):self.timeout=.8;self.mode=None;self.fed=0.
        def feed(self):self.fed=clock.t
    wdt=Watchdog();clock.wd=wdt
    class USB:
        def __init__(self):
            self.timeout=None;self.write_timeout=None
            self.sent_zero=False;self.last_positive=0.
        @property
        def connected(self):return scenario!='disconnect' or clock.t<.65
        @property
        def in_waiting(self):return 96 if clock.t>.04 and clock.t-self.last_positive>.06 else 0
        def read(self,size):
            self.last_positive=clock.t
            if not self.sent_zero:self.sent_zero=True;return b'CMD,0,0,0,0\n'
            if scenario=='timeout' and clock.t>.25:return None
            return b'CMD,2,2,2,2\n'
        def write(self,data):
            assert self.timeout==0 and self.write_timeout==0
            if scenario=='blocked_native_write' and clock.t>.4:advance(1.)
            if scenario=='host_not_reading' and clock.t>.4:return 0
            return len(data)
    usb=USB()
    mods={
        'time':types.SimpleNamespace(monotonic=monotonic,sleep=advance),
        'board':types.SimpleNamespace(**{f'GP{i}':i for i in range(30)}),
        'pwmio':types.SimpleNamespace(PWMOut=PWM),
        'rotaryio':types.SimpleNamespace(IncrementalEncoder=Encoder),
        'busio':types.SimpleNamespace(I2C=I2C),
        'digitalio':types.SimpleNamespace(DigitalInOut=Pin),
        'pulseio':types.SimpleNamespace(PulseIn=Pulse),
        'supervisor':types.SimpleNamespace(),
        'usb_cdc':types.SimpleNamespace(console=usb),
        'microcontroller':types.SimpleNamespace(watchdog=wdt),
        'watchdog':types.SimpleNamespace(WatchDogMode=types.SimpleNamespace(RESET='RESET')),
        'motor_guard':guard,
    }
    with patch.dict(sys.modules,mods):
        try:exec(compile((ROOT/'firmware/motion2350/code.py').read_text(),'code.py','exec'),{})
        except (EndRun,HardwareReset):pass
    return trace,channels,resets,wdt


class FirmwareTests(unittest.TestCase):
    def test_timeout_and_usb_disconnect_zero_actual_pwm(self):
        for scenario,deadline in (('timeout',.65),('disconnect',.7),('host_not_reading',.72)):
            trace,channels,resets,wdt=simulate(scenario)
            self.assertTrue(any(value>0 for t,pin,value in trace),scenario)
            self.assertFalse(any(value>0 and t>deadline for t,pin,value in trace),scenario)
            self.assertTrue(all(p.duty_cycle==0 for p in channels),scenario)
            self.assertEqual(wdt.mode,'RESET')

    def test_blocked_native_io_is_not_fed(self):
        trace,channels,resets,wdt=simulate('blocked_native_write')
        self.assertTrue(resets,'A blocked native call did not expire the virtual hardware watchdog')
        self.assertTrue(all(p.duty_cycle==0 for p in channels))


if __name__=='__main__':unittest.main()
