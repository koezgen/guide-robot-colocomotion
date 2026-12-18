"""Composition root: replace objects here, not acquisition or the controller loop."""
from .pipeline import Pipeline, Components
from .strategies import QuaternionComplementary, OnePole, SlidingOLS, GyroPitchRate, DifferenceRate, PitchDampingPolicy
from .sinks import DryRunSink

def build(rate='gyro') -> Components:
    return Components(
        pipeline=Pipeline(
            attitude=QuaternionComplementary(calibration_s=5.),
            denoiser=OnePole(tau=.02),
            trend=SlidingOLS(window_s=.2),
            rate=GyroPitchRate(tau=.02) if rate == 'gyro' else DifferenceRate(tau=.03),
        ),
        policy=PitchDampingPolicy(gain=.5,max_rate=.15,max_acceleration=.3),
        sink=DryRunSink(),
    )
