import unittest
from types import SimpleNamespace
from spot_imu.controller import Freshness

class ClockTests(unittest.TestCase):
    def sample(self,t,reset=False):return SimpleNamespace(sensor_s=t,reset=reset)
    def warm(self):
        c=Freshness(.15,.1)
        for i in range(601):
            t=i*.01
            c.observe(self.sample(t,i==0),100+1.003*t+(i%3)*.0001)
        self.assertTrue(c.clock_ready)
        return c
    def test_skew_does_not_accumulate_as_backlog(self):
        c=self.warm()
        rate=c.clock_rate
        for i in range(601,42001):
            t=i*.01
            c.observe(self.sample(t),100+1.003*t+(i%3)*.0001)
            self.assertLess(c.lag_growth,.01)
        self.assertEqual(c.clock_rate,rate)
    def test_real_delay_step_still_rejected(self):
        c=self.warm()
        c.observe(self.sample(6.01),100+1.003*6.01+.15)
        self.assertFalse(c.fresh(c.broker_s+.001))
    def test_real_delay_ramp_not_absorbed(self):
        c=self.warm();rate=c.clock_rate
        for i in range(601,1601):
            t=i*.01
            c.observe(self.sample(t),100+1.003*t+.02*(t-6))
        self.assertEqual(rate,c.clock_rate)
        self.assertFalse(c.fresh(c.broker_s+.001))
    def test_duplicate_and_missing_data_still_stale(self):
        c=self.warm()
        self.assertFalse(c.fresh(c.broker_s+.2))
    def test_sensor_reset_requires_new_clock_fit(self):
        c=self.warm()
        c.observe(self.sample(0,True),200.)
        self.assertFalse(c.clock_ready)
        self.assertEqual(c.clock_rate,1.)

if __name__=='__main__':unittest.main()
