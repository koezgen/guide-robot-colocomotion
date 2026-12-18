import math
import unittest
from types import SimpleNamespace
from spot_imu.contracts import Attitude,Features
from spot_imu.experiment import AdaptiveExperiment
from spot_imu.mobility import MotionConfig,Pose,Velocity,RobotObservation

class ExperimentTests(unittest.TestCase):
    # Adaptation is driven by the filtered pitch rate (Features.fast_rate) since the
    # Oct 2026 change in experiment.py, so samples carry that rate explicitly.
    def sample(self,n,pitch,rate_deg_s=0.):
        return Features(n,n*.05,Attitude(valid=True),math.radians(pitch),math.radians(rate_deg_s),0.,True,False,0)
    def observation(self,n,speed=.1,wz=0.):
        return RobotObservation(Pose(0,0,0),Velocity(speed,0,wz),n*.05)
    def test_up_down_and_constant_angle(self):
        cfg=MotionConfig(pitch_sign=1,max_reverse_mps=.15,max_forward_mps=.15)
        for slope,expected in ((4,'up'),(-4,'down'),(0,'hold')):
            a=AdaptiveExperiment(cfg,.1)
            for n in range(120): result,_=a.update(self.sample(n,20+slope*n*.05,slope),self.observation(n),.05)
            if expected=='up':self.assertGreater(result.speed,.1)
            elif expected=='down':self.assertLess(result.speed,.1)
            else:self.assertAlmostEqual(result.speed,.1)
    def test_sign_limits_slew_and_duplicates(self):
        cfg=MotionConfig(pitch_sign=-1,max_forward_mps=.15,max_reverse_mps=.15)
        a=AdaptiveExperiment(cfg,.1)
        before=a.speed
        for n in range(200):
            f=self.sample(n,-10*n*.05,-10)
            result,_=a.update(f,self.observation(n),.05)
            self.assertLessEqual(abs(result.speed-before),min(cfg.acceleration_mps2,cfg.experiment_acceleration_mps2)*.05+1e-10)
            self.assertLessEqual(result.speed,.15);self.assertGreaterEqual(result.speed,.04)
            before=result.speed
            repeat,_=a.update(f,self.observation(n),.05)
            self.assertEqual(repeat.speed,result.speed)
        self.assertAlmostEqual(a.speed,.15)
    def test_stable_windows_record_angle_not_target(self):
        a=AdaptiveExperiment(MotionConfig(),.1);windows=[]
        for n in range(200):
            result,window=a.update(self.sample(n,27+.15*math.sin(n*.6)),self.observation(n),.05)
            if window:windows.append(window)
        self.assertTrue(windows)
        self.assertAlmostEqual(windows[0]['pitch_mean_deg'],27,delta=.1)
        self.assertGreater(windows[0]['actual_speed_mean_mps'],.09)
    def test_stationary_or_high_sway_is_not_stable(self):
        for actual,sway in ((0,0),(.1,8)):
            a=AdaptiveExperiment(MotionConfig(),.1)
            windows=[]
            for n in range(150):
                result,window=a.update(self.sample(n,20+sway*math.sin(n*.9)),self.observation(n,actual),.05)
                if window:windows.append(window)
            self.assertEqual(windows,[])
    def test_turn_or_goal_gate_holds_speed_and_resets_window(self):
        a=AdaptiveExperiment(MotionConfig(),.08)
        for n in range(40):result,_=a.update(self.sample(n,n*.3),self.observation(n),.05)
        speed=a.speed
        result,window=a.update(self.sample(41,80),self.observation(41),.05,eligible=False)
        self.assertEqual(result.speed,speed);self.assertFalse(result.window_ready)
        self.assertEqual(result.state,'ROUTE_TRANSITION');self.assertIsNone(window)
        result,window=a.update(self.sample(42,80),self.observation(42),.05)
        # Evidence restarts from this single sample: no window, speed unchanged.
        # (experiment.py no longer reports a separate COLLECTING state.)
        self.assertEqual(len(a.points),1);self.assertIsNone(window)
        self.assertEqual(result.speed,speed)
    def test_reset_preserves_selected_speed_but_clears_evidence(self):
        a=AdaptiveExperiment(MotionConfig(),.08)
        for n in range(60):a.update(self.sample(n,20),self.observation(n),.05)
        a.reset()
        self.assertEqual(len(a.points),0);self.assertEqual(a.stable_points,[])
        self.assertEqual(a.speed,.08)
    def test_invalid_config(self):
        for kwargs in ({'experiment_min_speed_mps':.4},{'experiment_window_s':0},{'experiment_speed_gain_mps_per_rad':float('nan')}):
            with self.assertRaises(ValueError):MotionConfig(**kwargs).validate()

if __name__=='__main__':unittest.main()
