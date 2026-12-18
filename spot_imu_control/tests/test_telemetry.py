import socket
import time
import unittest
from spot_imu.telemetry import Telemetry
from spot_imu.viewer import Inbox

class TelemetryTests(unittest.TestCase):
    def test_loopback_monitor_receives_without_matlab(self):
        inbox=Inbox(0)
        sender=Telemetry(inbox.sock.getsockname()[1])
        try:
            sender.send('imu',seq=1,pitch_deg=12,roll_deg=3,yaw_deg=5)
            sender.send('adaptive',speed=.12,state='SPEED_UP')
            deadline=time.monotonic()+1
            while time.monotonic()<deadline:
                latest,samples=inbox.snapshot()
                if len(latest)==2:break
                time.sleep(.01)
            self.assertEqual(latest['imu']['pitch_deg'],12)
            self.assertEqual(latest['adaptive']['state'],'SPEED_UP')
            self.assertEqual(len(samples),1)
        finally:sender.close();inbox.close()
    def test_absent_viewer_and_nonfinite_are_nonblocking(self):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
            s.bind(('127.0.0.1',0));port=s.getsockname()[1]
        sender=Telemetry(port)
        try:
            for i in range(100):sender.send('control',actual_speed=.1)
            sender.send('control',actual_speed=float('nan'))
        finally:sender.close()

if __name__=='__main__':unittest.main()
