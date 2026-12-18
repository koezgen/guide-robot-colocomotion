"""Run with --policy-factory examples.intent_policy:build.
An example replacement policy: keep pitch-based forward control, disable reverse/turn.
"""
from dataclasses import replace
from spot_imu.mobility import FreeRoamPolicy

def build(cfg,neutral):
    local=replace(cfg,reverse_enabled=False,turn_axis='none')
    return FreeRoamPolicy(local,neutral)
