"""Run from project root: python -m spot_imu.controller --factory examples.custom_strategy:build
No inheritance or registration needed: implementing the Protocol methods is enough.
"""
from spot_imu.composition import build as defaults

class BypassFilter:
    def reset(self): pass
    def update(self,value,dt): return value

def build():
    components = defaults()
    components.pipeline.denoiser = BypassFilter()
    return components
