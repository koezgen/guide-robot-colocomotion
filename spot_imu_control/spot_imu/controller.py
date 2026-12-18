import argparse
import importlib
import math
import sys
import time
from dataclasses import dataclass
from contextlib import contextmanager
from datetime import datetime
from .composition import build
from .contracts import RawSample
from .pipeline import Components
from .transport import AsyncCSV, TCPSource

@dataclass
class Freshness:
    """Affine sensor/host clock fit during warmup, frozen until sensor reset.

    One-way timestamps cannot prove absolute transit latency. The fixed fit removes
    clock-rate skew; subsequent positive residual growth is treated as queueing.
    It never adapts its slope while controlling the robot.
    """
    max_age_s: float = .1
    max_growth_s: float = .05
    broker_s: float = -math.inf
    baseline: float | None = None
    lag_growth: float = 0.
    fit_seconds: float = 5.
    clock_ready: bool = False
    clock_rate: float = 1.

    def observe(self, features, broker_s):
        self.broker_s = broker_s
        if features.reset or self.baseline is None:
            self.baseline = broker_s-features.sensor_s
            self.origin_sensor = features.sensor_s
            self.origin_host = broker_s
            self.points = []
            self.clock_ready = False
            self.clock_rate = 1.
            self.residual_floor = 0.
        x = features.sensor_s-self.origin_sensor
        y = broker_s-self.origin_host
        if not self.clock_ready:
            self.points.append((x,y))
            offset = y-x
            self.residual_floor = min(self.residual_floor,offset)
            self.lag_growth = max(0.,offset-self.residual_floor)
            if x >= self.fit_seconds and len(self.points)>=50:
                n = len(self.points)
                mx = sum(p for p,q in self.points)/n
                my = sum(q for p,q in self.points)/n
                den = sum((p-mx)**2 for p,q in self.points)
                rate = sum((p-mx)*(q-my) for p,q in self.points)/den
                if not .99 <= rate <= 1.01:
                    raise RuntimeError(f'Clock rate {rate:.6f} outside +/-1%; inspect serial timestamps')
                residuals = sorted(q-rate*p for p,q in self.points)
                if residuals[int(.95*(n-1))]-residuals[int(.05*(n-1))] > .02:
                    raise RuntimeError('Clock calibration arrival jitter >20 ms; inspect acquisition')
                self.clock_rate = rate
                self.residual_floor = residuals[0]
                self.clock_ready = True
                self.points.clear()
            elif len(self.points)>10000:
                raise RuntimeError('Clock warmup not progressing')
        if self.clock_ready:
            residual = y-self.clock_rate*x
            self.residual_floor = min(self.residual_floor,residual)
            self.lag_growth = max(0.,residual-self.residual_floor)

    def fresh(self, now):
        age = now-self.broker_s
        return 0 <= age <= self.max_age_s and self.lag_growth <= self.max_growth_s

@contextmanager
def stop_guard(sink):
    try:
        yield
    finally:
        sink.stop()  # Before socket teardown or waiting for disk flush.

COLUMNS = ('kind host_monotonic_s seq sensor_s valid reset missing roll_rad pitch_rad filtered_pitch_rad '
           'fast_rate_rad_s trend_rad_s qw qx qy qz active intent_pitch_rate_rad_s '
           'broker_age_s lag_growth_s').split()

def run(components: Components, port=7102, log=None, duration=None, control_hz=50.):
    """Use directly inside your already-working Spot session/lease context."""
    if not math.isfinite(control_hz) or control_hz <= 0: raise ValueError('Invalid controller Hz')
    log = log or 'logs/features_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv'
    pipeline,policy,sink = components.pipeline,components.policy,components.sink
    latest = None
    fresh = Freshness()
    start = last_tick = last_print = time.monotonic()
    period = 1/control_hz
    was_active = False
    try:
        with AsyncCSV(log,COLUMNS) as logger, TCPSource(port) as source, stop_guard(sink):
            print('Controller ready; hold IMU STILL for 5 seconds. Default sink is dry-run.',flush=True)
            while duration is None or time.monotonic()-start < duration:
                logger.check()
                for line in source.drain():
                    tag,stamp,raw = line.split(',',2)
                    if tag != 'IMU1': raise ValueError('Unknown IPC protocol')
                    broker_s = int(stamp)/1e6
                    f = pipeline.update(RawSample.parse(raw))
                    if f is None: continue
                    latest = f
                    fresh.observe(f,broker_s)
                    if f.reset:
                        policy.reset()
                        sink.stop()
                        was_active = False
                    logger.write(['sample',time.monotonic(),f.seq,f.sensor_s,int(f.valid),int(f.reset),f.missing,
                        f.attitude.roll,f.attitude.pitch,f.filtered_pitch,f.fast_rate,f.trend,
                        *f.attitude.q,'','','',''])
                now = time.monotonic()
                if now-last_tick >= period:
                    dt,last_tick = now-last_tick,now
                    healthy = sink.healthy()
                    valid = latest is not None and latest.valid and fresh.clock_ready and fresh.fresh(now) and healthy
                    # A missed deadline must not create a large slew-limit step.
                    if dt > fresh.max_age_s: valid = False
                    if valid:
                        intent = policy.update(latest,min(dt,2*period))
                        if intent.active:
                            if not math.isfinite(intent.pitch_rate_rad_s): raise ValueError('Non-finite intent')
                            if not sink.submit(intent): raise RuntimeError('Command sink refused intent')
                            was_active = True
                        elif was_active:
                            sink.stop()
                            was_active = False
                    else:
                        policy.reset()
                        sink.stop()
                        was_active = False
                    # Once running, a stale stream latches off by exiting. No silent re-arm.
                    if latest is not None and (not fresh.fresh(now) or dt > fresh.max_age_s):
                        raise RuntimeError('Stale IMU or missed control deadline; restart to recalibrate')
                    if not healthy:
                        raise RuntimeError('Command sink/session unhealthy')
                    if latest:
                        logger.write(['control',now,latest.seq,latest.sensor_s,int(latest.valid),0,0,
                            latest.attitude.roll,latest.attitude.pitch,latest.filtered_pitch,
                            latest.fast_rate,latest.trend,*latest.attitude.q,int(was_active),
                            intent.pitch_rate_rad_s if valid and intent.active else 0.,
                            now-fresh.broker_s,fresh.lag_growth])
                    if now-last_print >= .5:
                        if latest:
                            print(f'{"ACTIVE" if was_active else "CALIBRATING"} '
                                f'seq={latest.seq} pitch={math.degrees(latest.filtered_pitch):.2f}deg '
                                f'rate={math.degrees(latest.fast_rate):.2f}deg/s '
                                f'trend={math.degrees(latest.trend):.2f}deg/s '
                                f'age={1000*(now-fresh.broker_s):.1f}ms',flush=True)
                        last_print = now
                time.sleep(.001)
    finally:
        sink.close()

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port',type=int,default=7102)
    p.add_argument('--rate',choices=['gyro','difference'],default='gyro')
    p.add_argument('--factory',help='Trusted Python module:function returning Components (no arguments)')
    p.add_argument('--log')
    p.add_argument('--duration',type=float)
    p.add_argument('--control-hz',type=float,default=50.)
    args = p.parse_args()
    try:
        if args.factory:
            module,name = args.factory.split(':',1)
            components = getattr(importlib.import_module(module),name)()
        else: components = build(args.rate)
        run(components,args.port,args.log,args.duration,args.control_hz)
    except KeyboardInterrupt: return 0
    except Exception as exc:
        print(f'CONTROLLER STOPPED: {exc}',file=sys.stderr)
        return 1
    return 0

if __name__ == '__main__': raise SystemExit(main())
