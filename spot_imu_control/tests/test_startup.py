import unittest
from types import SimpleNamespace
from unittest.mock import patch
from spot_imu.run import prepare_participant
from spot_imu.mobility import MotionConfig

class StartupTests(unittest.TestCase):
    def test_sound_follows_calibration_and_countdown(self):
        now=[0.];events=[];beeps=[]
        class Stream:
            def get(self):return SimpleNamespace(features=SimpleNamespace(attitude=SimpleNamespace(valid=now[0]>=.2)),clock_ready=now[0]>=.3,generation=1)
        console=SimpleNamespace(poll=lambda:None,eof=False)
        recorder=SimpleNamespace(check=lambda:None,event=lambda *e:events.append((now[0],e)))
        backend=SimpleNamespace(poll=lambda t:None)
        with patch('spot_imu.run.time.monotonic',side_effect=lambda:now[0]),patch('spot_imu.run.time.sleep',side_effect=lambda d:now.__setitem__(0,now[0]+d)),patch('spot_imu.run.calibration_sound',side_effect=lambda:beeps.append(now[0])):
            prepare_participant(Stream(),backend,MotionConfig(),recorder,console,.4)
        self.assertEqual(len(beeps),1);self.assertGreaterEqual(beeps[0],.3)
        self.assertGreaterEqual(now[0],beeps[0]+.4)
        self.assertIn('calibration_ready',[e[1][0] for e in events])
    def test_operator_can_cancel_before_calibration(self):
        with self.assertRaises(KeyboardInterrupt):
            prepare_participant(None,SimpleNamespace(poll=lambda t:None),MotionConfig(),
                SimpleNamespace(check=lambda:None,event=lambda *e:None),SimpleNamespace(poll=lambda:'q',eof=False),8)

if __name__=='__main__':unittest.main()
