"""Continuous acquisition, independent of SDK/network/console latency."""
from dataclasses import dataclass
import math
import threading
import time
from .contracts import RawSample
from .composition import build
from .controller import Freshness
from .transport import TCPSource

class IMUUnavailable(RuntimeError):
    """Recoverable freshness/feature failure; motion must pause."""

@dataclass(frozen=True)
class Snapshot:
    features: object
    broker_s: float
    lag_growth_s: float
    generation: int
    clock_ready: bool = False
    clock_rate: float = 1.

class IMUStream:
    def __init__(self,port,cfg,recorder,pipeline=None):
        self.cfg,self.recorder = cfg,recorder
        self.pipeline = pipeline or build().pipeline
        self.source = TCPSource(port)
        self.lock = threading.Lock()
        self.latest = None
        self.error = None
        self.diagnostics = "waiting for first sample"
        self.done = threading.Event()
        self.recalibrate = threading.Event()
        self.thread = threading.Thread(target=self._run,daemon=True)
        self.thread.start()
    def _run(self):
        freshness = Freshness(self.cfg.max_imu_age_s,self.cfg.max_imu_lag_growth_s)
        generation = 0
        try:
            while not self.done.is_set():
                if self.recalibrate.is_set():
                    self.pipeline.reset()
                    self.recalibrate.clear()
                for line in self.source.drain():
                    tag,stamp,raw = line.split(',',2)
                    if tag != 'IMU1': raise ValueError('Unsupported IMU wire protocol')
                    sample = RawSample.parse(raw)
                    f = self.pipeline.update(sample)
                    if f is None: continue
                    if f.reset: generation += 1
                    if f.missing or f.gap:
                        self.recorder.event('imu_gap',f'seq={f.seq} missing={f.missing} gap={f.gap}')
                    freshness.observe(f,int(stamp)/1e6)
                    snap = Snapshot(f,freshness.broker_s,freshness.lag_growth,generation,freshness.clock_ready,freshness.clock_rate)
                    a = self.pipeline.attitude
                    self.diagnostics = (f"fusion_ready={f.attitude.valid} "
                        f"cal={getattr(a,'cal_time',0.):.1f}/5s "
                        f"reason={getattr(a,'calibration_reason','custom estimator')} "
                        f"clock_ready={freshness.clock_ready} rate={freshness.clock_rate:.7f} "
                        f"residual={freshness.lag_growth*1000:.1f}ms")
                    self.recorder.imu(snap,raw)
                    with self.lock: self.latest = snap
                time.sleep(.001)
        except Exception as exc: self.error = exc
    def get(self,now=None,require_valid=False):
        if self.error: raise RuntimeError(f'IMU worker failed: {self.error}') from self.error
        with self.lock: snap = self.latest
        if snap is None: return None
        now = time.monotonic() if now is None else now
        if not 0 <= now-snap.broker_s <= self.cfg.max_imu_age_s:
            raise IMUUnavailable('IMU stale or clock mismatch')
        if snap.lag_growth_s > self.cfg.max_imu_lag_growth_s:
            raise IMUUnavailable(f'IMU residual backlog {snap.lag_growth_s*1000:.1f} ms exceeds limit; '
                               f'clock_rate={snap.clock_rate:.7f}, calibrated={snap.clock_ready}')
        values = (snap.features.filtered_pitch,snap.features.fast_rate,snap.features.attitude.roll,*snap.features.attitude.q)
        if not all(map(math.isfinite,values)): raise RuntimeError('Nonfinite IMU features')
        if require_valid and not (snap.features.valid and snap.clock_ready): raise IMUUnavailable('IMU or clock calibration not ready')
        return snap
    def reset(self):
        with self.lock: self.latest = None
        self.recalibrate.set()
    def close(self):
        self.done.set()
        self.source.close()
        self.thread.join(timeout=2)
        if self.thread.is_alive(): raise RuntimeError('IMU worker did not stop')
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
