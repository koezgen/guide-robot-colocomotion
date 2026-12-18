from dataclasses import dataclass
from typing import Protocol

RAW_COLUMNS = "seq sample_us rx_us ax_raw ay_raw az_raw gx_raw gy_raw gz_raw temp_raw rx_queue_drops".split()

@dataclass(frozen=True, slots=True)
class RawSample:
    seq: int
    sample_us: int
    rx_us: int
    accel: tuple[float, float, float]
    gyro: tuple[float, float, float]
    temperature: int
    rx_queue_drops: int

    @classmethod
    def parse(cls, line: str) -> "RawSample":
        tokens = line.strip().split(',')
        if len(tokens) != 11:
            raise ValueError('Expected 11 receiver CSV columns')
        if any(not s or s.lstrip('-').isascii() is False or not s.lstrip('-').isdigit() for s in tokens):
            raise ValueError('Expected decimal integers')
        v = [int(s) for s in tokens]
        for i, x in enumerate(v):
            lo, hi = (0, 2**32-1) if i in (0, 1, 2, 10) else (-32768, 32767)
            if not lo <= x <= hi:
                raise ValueError(f'Column {i} out of range')
        return cls(v[0], v[1], v[2], tuple(v[3:6]), tuple(v[6:9]), v[9], v[10])

@dataclass(frozen=True, slots=True)
class Attitude:
    q: tuple[float, float, float, float] = (1., 0., 0., 0.)
    roll: float = 0.
    pitch: float = 0.
    omega: tuple[float, float, float] = (0., 0., 0.)
    valid: bool = False

@dataclass(frozen=True, slots=True)
class Trend:
    slope: float = 0.
    valid: bool = False

@dataclass(frozen=True, slots=True)
class Features:
    seq: int
    sensor_s: float
    attitude: Attitude
    filtered_pitch: float
    fast_rate: float
    trend: float
    valid: bool
    reset: bool
    missing: int
    trend_valid: bool = False
    gap: bool = False

@dataclass(frozen=True, slots=True)
class Intent:
    pitch_rate_rad_s: float = 0.
    active: bool = False

class AttitudeEstimator(Protocol):
    def reset(self) -> None: ...
    def update(self, sample: RawSample, dt: float) -> Attitude: ...

class ScalarFilter(Protocol):
    def reset(self) -> None: ...
    def update(self, value: float, dt: float) -> float: ...

class TrendEstimator(Protocol):
    def reset(self) -> None: ...
    def update(self, t: float, value: float) -> Trend: ...

class RateEstimator(Protocol):
    def reset(self) -> None: ...
    def update(self, attitude: Attitude, pitch: float, dt: float) -> float: ...

class ControlPolicy(Protocol):
    def reset(self) -> None: ...
    def update(self, features: Features, dt: float) -> Intent: ...

class CommandSink(Protocol):
    def healthy(self) -> bool: ...
    def submit(self, intent: Intent) -> bool: ...
    def stop(self) -> None: ...
    def close(self) -> None: ...

@dataclass(frozen=True, slots=True)
class Prediction:
    mean_rad: float
    variance_rad2: float
    in_domain: bool

class ReferenceModel(Protocol):
    def predict(self, context: tuple[float, ...]) -> Prediction: ...
