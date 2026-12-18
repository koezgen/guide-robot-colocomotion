"""Regression tests for short gaps, independent trend validity and pause/re-arm."""
import csv
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from spot_imu.composition import build
from spot_imu.contracts import RAW_COLUMNS, RawSample
from spot_imu.controller import Freshness
from spot_imu.broker import synthetic_line
from spot_imu.live_stream import IMUUnavailable
from spot_imu.mobility import MotionConfig, Neutral, Pose, Velocity, RobotObservation
from spot_imu.run import drive

class GapTests(unittest.TestCase):
    def warm(self):
        p = build().pipeline
        clock = Freshness(.15,.1)
        for n in range(701):
            f = p.update(RawSample.parse(synthetic_line(n,stationary_s=100)))
            clock.observe(f,100+n*.01)
        return p,clock

    def test_100004_us_gap_keeps_bias_and_clock(self):
        p,c = self.warm()
        bias,rate = p.attitude.bias,c.clock_rate
        row = RawSample.parse(synthetic_line(710,stationary_s=100))
        from dataclasses import replace
        f = p.update(replace(row,sample_us=7100004))
        c.observe(f,107.100004)
        self.assertFalse(f.reset)
        self.assertTrue(f.gap)
        self.assertFalse(f.valid)
        self.assertEqual(f.missing,9)
        self.assertEqual(p.attitude.bias,bias)
        self.assertTrue(c.clock_ready)
        self.assertEqual(c.clock_rate,rate)
        for n in range(711,735):
            f = p.update(RawSample.parse(synthetic_line(n,stationary_s=100)))
        self.assertTrue(f.valid)

    def test_trend_not_ready_does_not_invalidate_attitude(self):
        p,c = self.warm()
        p.trend.reset()
        f = p.update(RawSample.parse(synthetic_line(701,stationary_s=100)))
        self.assertFalse(f.trend_valid)
        self.assertTrue(f.valid)

    def test_reboot_and_long_gap_still_require_recalibration(self):
        for n in (0,800):
            p,c = self.warm()
            f=p.update(RawSample.parse(synthetic_line(n,stationary_s=100)))
            self.assertTrue(f.reset)
            self.assertFalse(f.valid)
            c.observe(f,108.)
            self.assertFalse(c.clock_ready)

    def test_uploaded_failure_logs_do_not_reset_short_gaps(self):
        root=Path(__file__).resolve().parents[1]/'sessions'
        files=[root/n/'imu.csv' for n in ('20261004_185709_105653_P01_T01','20261004_185758_159067_P01_T01')]
        if not all(p.exists() for p in files): self.skipTest('Original captured sessions not installed')
        for path in files:
            p=build().pipeline;c=Freshness(.15,.1);resets=0;gaps=0
            with path.open() as source:
                rows = list(csv.DictReader(source))
            for row in rows:
                f=p.update(RawSample.parse(','.join(row[k] for k in RAW_COLUMNS)))
                if f is None: continue
                resets+=int(f.reset);gaps+=int(f.gap)
                c.observe(f,float(row['broker_monotonic_s']))
            self.assertEqual(resets,1,str(path))
            self.assertTrue(c.clock_ready)
            self.assertTrue(p.attitude.ready)
            if '185709' in str(path): self.assertTrue(f.valid)
            else: self.assertEqual(gaps,1)

class PauseTests(unittest.TestCase):
    def run_drive(self,resume=True,reset=False):
        now=[0.]
        events=[];commands=[];stops=[]
        f=SimpleNamespace(valid=True,filtered_pitch=.2,attitude=SimpleNamespace(pitch=.2,roll=0.,q=(1.,0.,0.,0.)))
        class Stream:
            def get(self):
                if .15<=now[0]<.3: raise IMUUnavailable('test dropout')
                return SimpleNamespace(features=f,clock_ready=True,generation=2 if reset and now[0]>=.3 else 1,broker_s=now[0])
        class Backend:
            command_id=0;feedback='test'
            def poll(self,t): return RobotObservation(Pose(0.,0.,0.),Velocity(),t)
            def send_velocity(self,v): commands.append((now[0],v.vx));return True
            def stop(self): stops.append(now[0])
        class Console:
            eof=False
            sent=False
            def poll(self):
                if resume and now[0]>=.9 and not self.sent:
                    self.sent=True;return 'r'
        recorder=SimpleNamespace(event=lambda *x:events.append(x),check=lambda:None,control=lambda *x:None)
        with patch('spot_imu.run.time.monotonic',side_effect=lambda:now[0]), patch('spot_imu.run.time.sleep',side_effect=lambda d:now.__setitem__(0,now[0]+max(d,.00001))):
            try: result=drive('freeroam',Stream(),Backend(),recorder,MotionConfig(pitch_sign=1),Neutral(0,0,0),1,[],1.2,Console())
            except (RuntimeError,TimeoutError) as exc: result=str(exc)
        return result,commands,stops,events

    def test_pause_zero_commands_until_manual_resume(self):
        result,commands,stops,events=self.run_drive()
        self.assertEqual(result,'completed')
        self.assertTrue(any(t<.15 and v>0 for t,v in commands))
        self.assertTrue(all(v==0 for t,v in commands if .15<=t<=.9))
        self.assertTrue(any(t>.9 and v>0 for t,v in commands))
        self.assertIn('imu_pause',[e[0] for e in events])
        self.assertIn('imu_resume',[e[0] for e in events])
        self.assertGreaterEqual(len(stops),2)

    def test_no_automatic_resume(self):
        result,commands,stops,events=self.run_drive(resume=False)
        self.assertIn('time limit',result)
        self.assertTrue(all(v==0 for t,v in commands if t>=.15))

    def test_real_reset_aborts_even_while_paused(self):
        result,commands,stops,events=self.run_drive(reset=True)
        self.assertIn('reset or long data gap',result)
        self.assertTrue(all(v==0 for t,v in commands if t>=.15))

if __name__=='__main__': unittest.main()
