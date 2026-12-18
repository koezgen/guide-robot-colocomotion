"""Pure-Python small-state algorithms. No training, disk I/O or SDK calls here."""
import math
from collections import deque
from .contracts import Attitude, RawSample, Trend, Features, Intent, Prediction

def norm(v):
    return math.sqrt(sum(x*x for x in v))

def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])

def multiply(a, b):
    c = cross(a[1:], b[1:])
    return (a[0]*b[0]-sum(x*y for x,y in zip(a[1:],b[1:])),
            *(a[0]*b[i+1]+b[0]*a[i+1]+c[i] for i in range(3)))

class QuaternionComplementary:
    """Body -> Z-up world quaternion; yaw relative only. Stillness needed at start.

    accel_scale/gyro_scale must match MPU6050 register ranges. A norm gate alone
    cannot distinguish gravity from sustained linear acceleration.
    """
    def __init__(self, calibration_s=5., accel_scale=16384., gyro_scale=131., kp=1.):
        if calibration_s <= 0 or accel_scale <= 0 or gyro_scale <= 0 or kp < 0:
            raise ValueError('Invalid fusion settings')
        self.calibration_s, self.accel_scale, self.gyro_scale, self.kp = calibration_s, accel_scale, gyro_scale, kp
        self.reset()

    def reset(self):
        self.q = (1., 0., 0., 0.)
        self.bias = self.prev = (0., 0., 0.)
        self.n = 0
        self.cal_time = 0.
        self.means = [0.] * 6
        self.m2 = [0.] * 6
        self.ready = False
        self.calibration_reason = "collecting stationary samples"
        self.gref = 1.

    def _state(self, omega):
        w,x,y,z = self.q
        return Attitude(self.q, math.atan2(2*(y*z+w*x), 1-2*(x*x+y*y)),
                        math.asin(max(-1., min(1., 2*(w*y-x*z)))), tuple(omega), self.ready)

    def update(self, sample: RawSample, dt: float) -> Attitude:
        a = tuple(x/self.accel_scale for x in sample.accel)
        g = tuple(x/self.gyro_scale for x in sample.gyro)
        if not self.ready:
            if not .8 <= norm(a) <= 1.2 or norm(g) > 5:
                self.reset()
                self.calibration_reason = "accel magnitude or gyro rate outside stillness gate"
                return Attitude()
            self.n += 1
            self.cal_time += dt
            for i,x in enumerate(a+g):
                d = x-self.means[i]
                self.means[i] += d/self.n
                self.m2[i] += d*(x-self.means[i])
            if self.cal_time < self.calibration_s or self.n < 20:
                return Attitude()
            if any(self.m2[i]/(self.n-1) > (.025 if i < 3 else .5)**2 for i in range(6)):
                self.reset()
                self.calibration_reason = "variance too high over calibration window"
                return Attitude()
            ax,ay,az = self.means[:3]
            roll = math.atan2(ay,az)
            pitch = math.atan2(-ax, math.hypot(ay,az))
            cr,sr,cp,sp = math.cos(roll/2),math.sin(roll/2),math.cos(pitch/2),math.sin(pitch/2)
            self.q = (cr*cp,sr*cp,cr*sp,-sr*sp)
            self.bias = tuple(self.means[3:])
            self.gref = norm(self.means[:3])
            self.ready = True
            self.calibration_reason = "calibrated"
            self.prev = tuple(math.radians(x-b) for x,b in zip(g,self.bias))
            return self._state(self.prev)
        omega = tuple(math.radians(x-b) for x,b in zip(g,self.bias))
        w,x,y,z = self.q
        gravity = (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y))
        mag = norm(a)
        weight = max(0., 1-abs(mag/self.gref-1)/.15)
        error = cross(tuple(v/mag for v in a), gravity) if mag > 1e-12 else (0.,0.,0.)
        corrected = tuple((p+o)*.5+self.kp*weight*e for p,o,e in zip(self.prev,omega,error))
        rate = norm(corrected)
        angle = rate*dt
        factor = math.sin(angle/2)/rate if rate > 1e-12 else dt/2
        q = multiply(self.q, (math.cos(angle/2), *(v*factor for v in corrected)))
        qn = norm(q)
        self.q = tuple(v/qn for v in q)
        self.prev = omega
        return self._state(omega)

class OnePole:
    def __init__(self, tau=.02):
        if tau < 0: raise ValueError('tau must be nonnegative')
        self.tau = tau
        self.reset()

    def reset(self): self.y = None

    def update(self, value, dt):
        if self.y is None: self.y = value
        alpha = 1. if self.tau == 0 else -math.expm1(-max(0.,dt)/self.tau)
        self.y += alpha*(value-self.y)
        return self.y

class SlidingOLS:
    """Trailing OLS, irregular sample times; O(1) amortized, periodic rebase."""
    def __init__(self, window_s=.2, capacity=512):
        if window_s <= 0 or capacity < 3: raise ValueError('Invalid OLS window')
        self.window, self.capacity = window_s, capacity
        self.reset()

    def reset(self):
        self.points = deque()
        self.sx = self.sy = self.sxx = self.sxy = self.last = 0.
        self.updates = 0

    def update(self, t, value):
        if self.points and t <= self.last: self.reset()
        n = len(self.points)
        d = t-self.last if n else 0.
        old_sx = self.sx
        self.sx -= n*d
        self.sxx += -2*d*old_sx+n*d*d
        self.sxy -= d*self.sy
        self.last = t
        while self.points and (self.points[0][0] < t-self.window or len(self.points) >= self.capacity):
            old_t, y = self.points.popleft()
            x = old_t-t
            self.sx -= x
            self.sy -= y
            self.sxx -= x*x
            self.sxy -= x*y
        self.points.append((t,value))
        self.sy += value
        self.updates += 1
        if self.updates % 1024 == 0:
            self.sx = sum(p-t for p,y in self.points)
            self.sy = sum(y for p,y in self.points)
            self.sxx = sum((p-t)**2 for p,y in self.points)
            self.sxy = sum((p-t)*y for p,y in self.points)
        n = len(self.points)
        den = n*self.sxx-self.sx*self.sx
        valid = n >= 3 and t-self.points[0][0] >= .8*self.window and den > 1e-14
        return Trend((n*self.sxy-self.sx*self.sy)/den if valid else 0., valid)

class GyroPitchRate:
    def __init__(self, tau=.02): self.filter = OnePole(tau)
    def reset(self): self.filter.reset()
    def update(self, attitude, pitch, dt):
        _, wy, wz = attitude.omega
        return self.filter.update(wy*math.cos(attitude.roll)-wz*math.sin(attitude.roll), dt)

class DifferenceRate:
    def __init__(self, tau=.03):
        self.filter = OnePole(tau)
        self.reset()
    def reset(self):
        self.previous = None
        self.filter.reset()
    def update(self, attitude, pitch, dt):
        previous, self.previous = self.previous, pitch
        if previous is None or dt <= 0: return 0.
        return self.filter.update((pitch-previous)/dt, dt)

class PitchDampingPolicy:
    """Demo sensor-space intent; NOT a robot joint/hand-frame command."""
    def __init__(self, gain=.5, max_rate=.15, max_acceleration=.3):
        if gain < 0 or max_rate <= 0 or max_acceleration <= 0: raise ValueError('Invalid policy limits')
        self.gain, self.max_rate, self.max_acceleration = gain, max_rate, max_acceleration
        self.reset()
    def reset(self): self.previous = 0.
    def update(self, f: Features, dt: float):
        if not f.valid:
            self.reset()
            return Intent()
        target = max(-self.max_rate, min(self.max_rate, -self.gain*f.fast_rate))
        step = self.max_acceleration*max(0.,dt)
        self.previous += max(-step,min(step,target-self.previous))
        return Intent(self.previous, True)

class FixedReference:
    def __init__(self, angle_rad): self.angle = angle_rad
    def predict(self, context): return Prediction(self.angle,0.,True)

def prediction_fits(p: Prediction, lower: float, upper: float, z=1.96):
    if not p.in_domain or not all(map(math.isfinite,(p.mean_rad,p.variance_rad2,lower,upper,z))): return False
    if p.variance_rad2 < 0 or lower > upper or z < 0: return False
    radius = z*math.sqrt(p.variance_rad2)
    return lower <= p.mean_rad-radius and p.mean_rad+radius <= upper
