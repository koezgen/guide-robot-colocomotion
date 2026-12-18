"""Pitch-feedback speed adaptation and descriptive stable-window extraction.
No learned comfort model: low sway is a candidate proxy, not proof of comfort.
"""
from collections import deque
from dataclasses import dataclass
import math
import statistics
from .mobility import clamp, wrap, yaw_of

@dataclass(frozen=True)
class Adaptation:
    speed: float
    state: str
    slope_deg_s: float = 0.
    sway_deg: float = 0.
    stable: bool = False
    window_ready: bool = False

class AdaptiveExperiment:
    def __init__(self,cfg,initial_speed):
        self.cfg=cfg
        self.speed=max(cfg.experiment_min_speed_mps,min(self.maximum,initial_speed))
        self.reset()
    @property
    def maximum(self): return min(self.cfg.max_forward_mps,self.cfg.max_reverse_mps)
    def reset(self):
        # Keep the last selected speed across a pause; clear observations.
        self.points=deque()
        self.stable_points=[]
        self.last_seq=None
        self.last_sensor=None
        self.last_yaw=None
        self.unwrapped_yaw=0.
        self.last=Adaptation(self.speed,'COLLECTING')
    def update(self,f,observation,dt,eligible=True):
        c=self.cfg
        if not eligible:
            self.reset()
            self.last=Adaptation(self.speed,'ROUTE_TRANSITION')
            return self.last,None
        if f.seq==self.last_seq: return self.last,None
        t=f.sensor_s
        if self.last_sensor is not None and (t<=self.last_sensor or t-self.last_sensor>.1 or f.gap):
            self.reset()
        self.last_seq,self.last_sensor=f.seq,t
        yaw=yaw_of(f.attitude)
        if self.last_yaw is None: self.unwrapped_yaw=yaw
        else: self.unwrapped_yaw+=wrap(yaw-self.last_yaw)
        self.last_yaw=yaw
        actual=math.hypot(observation.velocity.vx,observation.velocity.vy)
        point=(t,math.degrees(f.filtered_pitch),math.degrees(f.attitude.roll),
               math.degrees(self.unwrapped_yaw),actual,self.speed)
        self.points.append(point)
        while self.points and self.points[0][0]<t-c.experiment_window_s: self.points.popleft()
        signed = c.pitch_sign * math.degrees(f.fast_rate)
        effective=math.copysign(max(0.,abs(signed)-c.experiment_slope_deadband_deg_s),signed)
        dv=c.experiment_speed_gain_mps_per_rad*math.radians(effective)*min(max(dt,0.),2/c.control_hz)
        dv=clamp(dv,min(c.acceleration_mps2,c.experiment_acceleration_mps2)*min(max(dt,0.),2/c.control_hz))
        before=self.speed
        self.speed=max(c.experiment_min_speed_mps,min(self.maximum,self.speed+dv))
        state=('SPEED_UP' if self.speed>before+1e-9 else 'SLOW_DOWN' if self.speed<before-1e-9
               else 'SPEED_LIMIT' if effective else 'HOLD_SPEED')
        span=t-self.points[0][0]
        if len(self.points)<5 or span<.8*c.experiment_window_s:
            self.last = Adaptation(
                self.speed, state,
                math.degrees(f.fast_rate),
                window_ready=False,
            )
        ts=[p[0]-t for p in self.points];ys=[p[1] for p in self.points]
        mx,my=statistics.mean(ts),statistics.mean(ys)
        den=sum((x-mx)**2 for x in ts)
        slope=sum((x-mx)*(y-my) for x,y in zip(ts,ys))/den if den>1e-12 else 0.
        sway=math.sqrt(sum((y-my-slope*(x-mx))**2 for x,y in zip(ts,ys))/len(ys))
        speeds=[p[4] for p in self.points]
        stable=(abs(slope)<=c.experiment_slope_deadband_deg_s and sway<=c.experiment_sway_deg
                and min(speeds)>=c.experiment_min_actual_speed_mps
                and max(speeds)-min(speeds)<=c.experiment_speed_spread_mps)
        result=None
        if stable:
            self.stable_points.append(point)
            if t-self.stable_points[0][0]>=c.experiment_stable_s:
                rows=self.stable_points
                result={'sensor_start_s':rows[0][0],'sensor_end_s':t,'samples':len(rows),
                    'pitch_mean_deg':statistics.mean(p[1] for p in rows),
                    'pitch_std_deg':statistics.pstdev(p[1] for p in rows),
                    'roll_mean_deg':statistics.mean(p[2] for p in rows),
                    'yaw_mean_deg':math.degrees(wrap(math.radians(statistics.mean(p[3] for p in rows)))),
                    'actual_speed_mean_mps':statistics.mean(p[4] for p in rows),
                    'command_speed_mean_mps':statistics.mean(p[5] for p in rows),
                    'slope_deg_s':slope,'sway_deg':sway}
                self.stable_points=[]
                state='STABLE_WINDOW'
            else: state='STABILIZING'
        else: self.stable_points=[]
        self.last=Adaptation(self.speed,state,slope,sway,stable,True)
        return self.last,result
