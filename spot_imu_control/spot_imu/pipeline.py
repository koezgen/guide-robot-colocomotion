from dataclasses import dataclass
from .contracts import (RawSample, Features, AttitudeEstimator, ScalarFilter, TrendEstimator,
                        RateEstimator, ControlPolicy, CommandSink)

@dataclass(frozen=True, slots=True)
class Timing:
    t: float
    dt: float
    reset: bool
    duplicate: bool = False
    missing: int = 0
    gap: bool = False

class SensorClock:
    def __init__(self, max_gap_s=.1):
        self.max_gap_s = max_gap_s
        self.reset()
    def reset(self):
        self.previous = None
        self.t = 0.
    def update(self, r: RawSample):
        if self.previous is None:
            self.previous = (r.seq,r.sample_us)
            return Timing(0.,0.,True)
        seq, us = self.previous
        ds, du = (r.seq-seq) % 2**32, (r.sample_us-us) % 2**32
        if ds == 0: return Timing(self.t,0.,False,True)
        self.previous = (r.seq,r.sample_us)
        dt = du/1e6
        if ds >= 2**31 or du == 0 or du >= 2**31:
            self.t = 0.
            return Timing(0.,0.,True)
        self.t += dt
        return Timing(self.t,dt,False,False,ds-1,dt > self.max_gap_s)

class Pipeline:
    def __init__(self, attitude: AttitudeEstimator, denoiser: ScalarFilter,
                 trend: TrendEstimator, rate: RateEstimator):
        self.attitude, self.denoiser, self.trend, self.rate = attitude, denoiser, trend, rate
        self.clock = SensorClock()
        self.recover_until = 0.
    def _reset_algorithms(self):
        for obj in (self.attitude,self.denoiser,self.trend,self.rate): obj.reset()
    def reset(self):
        self.clock.reset()
        self.recover_until = 0.
        self._reset_algorithms()
    def update(self, sample: RawSample):
        tm = self.clock.update(sample)
        if tm.duplicate: return None
        if tm.reset:
            self._reset_algorithms()
            self.recover_until = 0.
        # Missing samples are not a reboot. Keep time and gyro bias for short
        # outages, but never integrate one gyro reading across an unseen gap.
        reset = tm.reset
        if tm.gap:
            self.denoiser.reset()
            self.trend.reset()
            self.rate.reset()
            self.recover_until = tm.t + .2
            if tm.dt > .5:
                # Orientation after a long unseen motion needs fresh calibration.
                self._reset_algorithms()
                reset = True
        a = self.attitude.update(sample, 0. if tm.gap else tm.dt)
        if not a.valid:
            return Features(sample.seq,tm.t,a,0.,0.,0.,False,reset,tm.missing,False,tm.gap)
        pitch = self.denoiser.update(a.pitch,tm.dt)
        trend = self.trend.update(tm.t,pitch)
        rate = self.rate.update(a,pitch,tm.dt)
        return Features(sample.seq,tm.t,a,pitch,rate,trend.slope,tm.t >= self.recover_until,reset,tm.missing,trend.valid,tm.gap)

@dataclass
class Components:
    pipeline: Pipeline
    policy: ControlPolicy
    sink: CommandSink
