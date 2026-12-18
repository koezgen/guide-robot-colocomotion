import math
import tempfile
import unittest
from pathlib import Path
from spot_imu.mobility import *
from spot_imu.contracts import Features,Attitude

class MobilityTests(unittest.TestCase):
    def test_anchor_transform(self):
        p = Pose(2.,3.,math.pi/2).relative(1.,0.,.2)
        self.assertAlmostEqual(p.x,2.)
        self.assertAlmostEqual(p.y,4.)
        self.assertAlmostEqual(p.yaw,math.pi/2+.2)
    def test_policy_deadband_limits_slew(self):
        cfg = MotionConfig(pitch_sign=1)
        policy = FreeRoamPolicy(cfg,Neutral(0.,0.,0.))
        def f(p): return Features(1,1.,Attitude(valid=True),p,0.,0.,True,False,0)
        self.assertEqual(policy.update(f(.01),.05),Velocity())
        v = policy.update(f(.3),.05)
        self.assertAlmostEqual(v.vx,cfg.acceleration_mps2*.05)   # first step is slew-limited
        for _ in range(100): v = policy.update(f(.5),.05)
        self.assertLessEqual(v.vx,cfg.max_forward_mps)
        for _ in range(100): v = policy.update(f(-.5),.05)
        self.assertEqual(v.vx,0.)
        with self.assertRaises(RuntimeError): policy.update(f(1.),.05)
    def test_route_requires_pose_and_settle(self):
        cfg = MotionConfig()
        w = Waypoint('a',.5,0.,0.,.1,1.,20.)
        r = RouteRunner([w],Pose(0.,0.,0.),cfg,0.)
        obs = lambda p,v=Velocity():RobotObservation(Pose(p,0.,0.),v,1.)
        r.update(obs(0.),1.)
        self.assertEqual(r.phase,'MOVING')
        r.update(obs(.5,Velocity(.1)),2.)
        self.assertEqual(r.phase,'MOVING')
        r.update(obs(.5),3.)
        r.update(obs(.5),3.5)
        self.assertEqual(r.phase,'HOLD')
        r.update(obs(.5),4.6)
        self.assertTrue(r.done)
    def test_blocked_progress_abort(self):
        cfg = MotionConfig()
        r = RouteRunner([Waypoint('a',1.,0.,0.,.1,0.,20.)],Pose(0.,0.,0.),cfg,0.)
        o = RobotObservation(Pose(0.,0.,0.),Velocity(),0.)
        r.update(o,0.)
        with self.assertRaisesRegex(RuntimeError,'No measured progress'):r.update(o,9.)
    def test_invalid_config_route(self):
        c = MotionConfig(command_ttl_s=.01)
        with self.assertRaises(ValueError):c.validate()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'a.csv'
            p.write_text('name,x_m,y_m,yaw_deg,speed_mps,hold_s,timeout_s\na,100,0,0,.1,1,20\n')
            with self.assertRaises(ValueError):read_route(p,MotionConfig())

if __name__=='__main__':unittest.main()

class DriveFaultTests(unittest.TestCase):
    def test_freeroam_sends_motion_then_stops_on_imu_fault(self):
        import time
        from types import SimpleNamespace
        from spot_imu.run import drive
        from spot_imu.spot_backend import SimulatedBackend
        cfg=MotionConfig(pitch_sign=1)
        class Backend(SimulatedBackend):
            def __init__(self):super().__init__(cfg);self.sent=[];self.stops=0
            def send_velocity(self,v):self.sent.append(v);return super().send_velocity(v)
            def stop(self):self.stops+=1;super().stop()
        class Stream:
            n=0
            def get(self,**kw):
                self.n+=1
                if self.n==3:raise RuntimeError('lost IMU')
                f=Features(self.n,1.,Attitude(valid=True),.3,0.,0.,True,False,0)
                return SimpleNamespace(features=f,generation=1,clock_ready=True,broker_s=time.monotonic())
        class Recorder:
            def event(self,*a):pass
            def check(self):pass
            def control(self,*a):pass
        class Console:
            eof=False
            def poll(self):return None
        backend=Backend()
        with self.assertRaisesRegex(RuntimeError,'lost IMU'):
            drive('freeroam',Stream(),backend,Recorder(),cfg,Neutral(0.,0.,0.),1,[],1.,Console())
        self.assertTrue(any(v.vx>0 for v in backend.sent))
        self.assertEqual(backend.stops,1)
        self.assertEqual(backend.velocity,Velocity())
