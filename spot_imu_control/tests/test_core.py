import math
import unittest
from spot_imu.broker import synthetic_line
from spot_imu.contracts import RawSample, Attitude, Intent, Prediction
from spot_imu.pipeline import SensorClock, Pipeline
from spot_imu.strategies import QuaternionComplementary, OnePole, SlidingOLS, DifferenceRate, GyroPitchRate, prediction_fits
from spot_imu.controller import Freshness
from spot_imu.sinks import SpotCommandSink
from spot_imu.transport import LineFramer

def raw(seq=0,us=0):
    return RawSample.parse(f'{seq},{us},0,0,0,16384,0,0,0,0,0')

class CoreTests(unittest.TestCase):
    def test_parse_bounds(self):
        self.assertEqual(raw().accel,(0,0,16384))
        for line in ['1,2','0,0,0,32768,0,0,0,0,0,0,0','-1,0,0,0,0,0,0,0,0,0,0','0,0,0,nan,0,0,0,0,0,0,0']:
            with self.assertRaises(ValueError): RawSample.parse(line)

    def test_clock_rollover_duplicate_reset(self):
        clock = SensorClock()
        self.assertTrue(clock.update(raw(2**32-1,2**32-10000)).reset)
        tm = clock.update(raw(0,0))
        self.assertAlmostEqual(tm.dt,.01)
        self.assertFalse(tm.reset)
        self.assertTrue(clock.update(raw(0,100)).duplicate)
        self.assertAlmostEqual(clock.update(raw(1,10000)).dt,.01)
        self.assertTrue(clock.update(raw(2,300000)).gap)
        self.assertTrue(clock.update(raw(0,0)).reset)

    def test_regression_irregular_long_run(self):
        ols = SlidingOLS(.2)
        t = 0.
        for i in range(12000):
            t += .007 + (i%3)*.002
            r = ols.update(t,3*t-7)
            if r.valid: self.assertAlmostEqual(r.slope,3.,places=6)
        self.assertLessEqual(len(ols.points),512)

    def test_derivative_and_gyro_geometry(self):
        d = DifferenceRate(0.)
        self.assertEqual(d.update(Attitude(),0.,.01),0.)
        self.assertAlmostEqual(d.update(Attitude(),.03,.01),3.)
        g = GyroPitchRate(0.)
        self.assertAlmostEqual(g.update(Attitude(roll=math.pi/2,omega=(0.,2.,3.)),0.,.01),-3.)

    def test_fusion_synthetic_pitch(self):
        pipeline = Pipeline(QuaternionComplementary(),OnePole(0.),SlidingOLS(),GyroPitchRate(0.))
        errors = []
        for n in range(1400):
            f = pipeline.update(RawSample.parse(synthetic_line(n)))
            if n > 720:
                truth = .2*(1-math.cos(2*(n*.01-7)))
                errors.append((f.attitude.pitch-truth)**2)
                self.assertTrue(f.valid)
                self.assertAlmostEqual(sum(x*x for x in f.attitude.q),1.,places=10)
        rmse = math.sqrt(sum(errors)/len(errors))
        self.assertLess(rmse,.002)
        print(f'fusion synthetic RMSE = {math.degrees(rmse):.5f} deg')

    def test_freshness_duplicate_and_growth(self):
        p = Pipeline(QuaternionComplementary(),OnePole(),SlidingOLS(),GyroPitchRate())
        f = p.update(raw())
        fresh = Freshness()
        fresh.observe(f,10.)
        self.assertTrue(fresh.fresh(10.01))
        self.assertIsNone(p.update(raw()))
        self.assertFalse(fresh.fresh(10.2))
        fresh.observe(p.update(raw(1,10000)),10.09)
        self.assertFalse(fresh.fresh(10.095))

    def test_partial_line(self):
        framer = LineFramer(10)
        self.assertEqual(framer.feed(b'abc'),[])
        self.assertEqual(framer.feed(b'd\ne\n'),[b'abcd',b'e'])
        with self.assertRaises(ValueError): framer.feed(b'x'*11)

    def test_confidence_limits(self):
        self.assertTrue(prediction_fits(Prediction(0.,.001,True),-.1,.1))
        self.assertFalse(prediction_fits(Prediction(0.,1.,True),-.1,.1))
        self.assertFalse(prediction_fits(Prediction(float('nan'),0.,True),-.1,.1))

class Future:
    def __init__(self): self.ready = False
    def done(self): return self.ready
    def result(self,timeout=None): return 123

class FakeClient:
    def __init__(self): self.calls = []
    def robot_command_async(self,**kwargs):
        self.calls.append(kwargs)
        return Future()

class SinkTests(unittest.TestCase):
    def test_backpressure_and_stop(self):
        client = FakeClient()
        sink = SpotCommandSink(client,lambda i,t:'MOVE',lambda:'STOP',lambda:True)
        self.assertTrue(sink.submit(Intent(.1,True)))
        self.assertTrue(sink.submit(Intent(.2,True)))
        self.assertEqual(len(client.calls),1)
        sink.pending.ready = True
        self.assertTrue(sink.submit(Intent(.3,True)))
        self.assertEqual(len(client.calls),2)
        sink.stop()
        sink.stop()
        self.assertEqual(len(client.calls),3)
        self.assertEqual(client.calls[-1]['command'],'STOP')
        sink.stop_future.ready = True
        sink.close()

    def test_rpc_deadline_latches(self):
        sink = SpotCommandSink(FakeClient(),lambda i,t:'MOVE',lambda:'STOP',lambda:True)
        sink.submit(Intent(.1,True))
        sink.submitted -= 1.
        self.assertFalse(sink.healthy())
        self.assertIsInstance(sink.error,TimeoutError)
        self.assertFalse(sink.submit(Intent(.1,True)))

if __name__ == '__main__': unittest.main()
