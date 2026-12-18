"""Robot-independent policies, SE2 geometry and CSV experiment routes."""
from dataclasses import dataclass
from typing import Protocol
import csv
import json
import math


def wrap(angle): return math.atan2(math.sin(angle), math.cos(angle))
def clamp(x, limit): return max(-limit, min(limit, x))
def deadband(x, width): return math.copysign(max(0.,abs(x)-width),x)

@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float
    def relative(self,x,y,yaw):
        c,s = math.cos(self.yaw),math.sin(self.yaw)
        return Pose(self.x+c*x-s*y,self.y+s*x+c*y,wrap(self.yaw+yaw))

@dataclass(frozen=True)
class Velocity:
    vx: float = 0.
    vy: float = 0.
    wz: float = 0.

@dataclass(frozen=True)
class RobotObservation:
    pose: Pose
    velocity: Velocity
    received_s: float
    battery_percent: float = math.nan
    acquisition_s: float = math.nan

@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float
    speed: float
    hold_s: float
    timeout_s: float

@dataclass
class MotionConfig:
    control_hz: float = 20.
    command_ttl_s: float = .4
    rpc_timeout_s: float = .25
    max_imu_age_s: float = .15
    max_imu_lag_growth_s: float = .1
    max_robot_age_s: float = .5
    max_tick_gap_s: float = .15
    max_forward_mps: float = .2
    max_reverse_mps: float = .1
    max_turn_rad_s: float = .25
    acceleration_mps2: float = 1.
    turn_acceleration_rad_s2: float = .4
    pitch_gain_mps_per_rad: float = .6
    turn_gain_per_rad: float = .6
    pitch_sign: float = -1
    turn_sign: float = 1.
    pitch_deadband_deg: float = 3.
    turn_deadband_deg: float = 5.
    max_pitch_delta_deg: float = 35.
    max_turn_delta_deg: float = 45.
    turn_axis: str = 'none'
    reverse_enabled: bool = False
    goal_position_tolerance_m: float = .08
    goal_yaw_tolerance_deg: float = 5.
    goal_settle_s: float = .4
    no_progress_timeout_s: float = 8.
    trial_max_seconds: float = 120.
    max_distance_from_start_m: float = 3.
    obstacle_padding_m: float = .2
    neutral_capture_s: float = 1.
    calibration_timeout_s: float = 90.

    experiment_min_speed_mps: float = .04
    experiment_window_s: float = 1.2
    experiment_slope_deadband_deg_s: float = 1.0
    experiment_sway_deg: float = 1.5
    experiment_speed_gain_mps_per_rad: float = 1.
    experiment_acceleration_mps2: float = 1.
    experiment_stable_s: float = 2.0
    experiment_min_actual_speed_mps: float = .03
    experiment_speed_spread_mps: float = .025
    experiment_turn_gate_rad_s: float = .12
    experiment_goal_gate_m: float = .20

    @classmethod
    def load(cls,path=None):
        data = {} if path is None else json.load(open(path,encoding='utf-8'))
        obj = cls(**data)
        obj.validate()
        return obj

    def validate(self):
        for k,v in vars(self).items():
            if isinstance(v,(int,float)) and not isinstance(v,bool) and not math.isfinite(v):
                raise ValueError(f'{k} must be finite')
        positive = ('control_hz','command_ttl_s','rpc_timeout_s','max_imu_age_s','max_imu_lag_growth_s',
                    'max_robot_age_s','max_tick_gap_s','max_forward_mps','max_reverse_mps','max_turn_rad_s',
                    'acceleration_mps2','turn_acceleration_rad_s2','goal_position_tolerance_m',
                    'goal_yaw_tolerance_deg','goal_settle_s','no_progress_timeout_s','trial_max_seconds',
                    'max_distance_from_start_m','neutral_capture_s','calibration_timeout_s')
        for k in positive:
            if getattr(self,k) <= 0: raise ValueError(f'{k} must be positive')
        for name,value in vars(self).items():
            if name.startswith('experiment_') and value <= 0:
                raise ValueError(f'{name} must be positive')
        if self.experiment_min_speed_mps > min(self.max_forward_mps,self.max_reverse_mps):
            raise ValueError('experiment minimum speed exceeds robot speed limits')
        if self.experiment_window_s < .2 or self.experiment_stable_s < .5:
            raise ValueError('Experiment windows too short')
        if not 5 <= self.control_hz <= 50: raise ValueError('control_hz must be 5..50')
        if not 2/self.control_hz < self.command_ttl_s <= 1: raise ValueError('ttl must exceed two ticks and be <=1s')
        if self.rpc_timeout_s >= self.command_ttl_s: raise ValueError('rpc timeout must be < command TTL')
        if self.turn_axis not in ('none','roll','yaw'): raise ValueError('turn_axis must be none, roll or yaw')
        if self.pitch_sign not in (-1.,1.) or self.turn_sign not in (-1.,1.): raise ValueError('axis sign must be +/-1')
        if not 0 <= self.pitch_deadband_deg < self.max_pitch_delta_deg < 85: raise ValueError('Invalid pitch range')
        if not 0 <= self.turn_deadband_deg < self.max_turn_delta_deg < 180: raise ValueError('Invalid turn range')
        if min(self.pitch_gain_mps_per_rad,self.turn_gain_per_rad,self.obstacle_padding_m) < 0: raise ValueError('Gains/padding must be nonnegative')
        # if max(self.max_forward_mps,self.max_reverse_mps) > .5 or self.max_turn_rad_s > .6:
            # raise ValueError('This human-study runner caps speed at 0.5 m/s and turning at 0.6 rad/s')


def read_route(path,cfg):
    result = []
    with open(path,newline='',encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        required = {'name','x_m','y_m','yaw_deg','speed_mps','hold_s','timeout_s'}
        if not required <= set(reader.fieldnames or []): raise ValueError(f'Route requires {sorted(required)}')
        for row in reader:
            values = [float(row[k]) for k in ('x_m','y_m','yaw_deg','speed_mps','hold_s','timeout_s')]
            if not all(map(math.isfinite,values)): raise ValueError('Nonfinite route value')
            x,y,yaw,speed,hold,timeout = values
            if not row['name'].strip(): raise ValueError('Waypoint needs name')
            if math.hypot(x,y) > cfg.max_distance_from_start_m: raise ValueError('Waypoint outside configured radius')
            #if not 0 < speed <= min(cfg.max_forward_mps,cfg.max_reverse_mps):
                #raise ValueError('Route speed must respect both forward/reverse limits')
            if hold < 0 or timeout <= 0 or timeout > cfg.trial_max_seconds: raise ValueError('Invalid waypoint duration')
            result.append(Waypoint(row['name'],x,y,math.radians(yaw),speed,hold,timeout))
    if not result: raise ValueError('Empty route')
    return result


def yaw_of(attitude):
    w,x,y,z = attitude.q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

@dataclass(frozen=True)
class Neutral:
    pitch: float
    roll: float
    yaw: float

class IntentPolicy(Protocol):
    def reset(self) -> None: ...
    def update(self, features, dt: float) -> Velocity: ...

class FreeRoamPolicy:
    """Calibrated tilt controller, not a trained intent recognizer."""
    def __init__(self,cfg,neutral):
        self.cfg,self.neutral = cfg,neutral
        self.reset()
    def reset(self): self.previous = Velocity()
    def update(self,features,dt):
        c = self.cfg
        pitch = features.filtered_pitch-self.neutral.pitch
        turn = 0. if c.turn_axis == 'none' else (features.attitude.roll-self.neutral.roll if c.turn_axis=='roll' else wrap(yaw_of(features.attitude)-self.neutral.yaw))
        if abs(pitch)>math.radians(c.max_pitch_delta_deg) or abs(turn)>math.radians(c.max_turn_delta_deg):
            raise RuntimeError('IMU outside configured intent range; trial stopped')
        vx = c.pitch_sign*c.pitch_gain_mps_per_rad*deadband(pitch,math.radians(c.pitch_deadband_deg))
        vx = max(-c.max_reverse_mps if c.reverse_enabled else 0.,min(c.max_forward_mps,vx))
        wz = clamp(c.turn_sign*c.turn_gain_per_rad*deadband(turn,math.radians(c.turn_deadband_deg)),c.max_turn_rad_s)
        dt = min(max(dt,0.),2/c.control_hz)
        self.previous = Velocity(self.previous.vx+clamp(vx-self.previous.vx,c.acceleration_mps2*dt),0.,
                                 self.previous.wz+clamp(wz-self.previous.wz,c.turn_acceleration_rad_s2*dt))
        return self.previous

class RouteRunner:
    """One fixed start-frame route. Progress from measured pose, never elapsed time alone."""
    def __init__(self,waypoints,anchor,cfg,now):
        self.waypoints,self.anchor,self.cfg = waypoints,anchor,cfg
        self.index = 0
        self.segment_start = self.last_progress = now
        self.best_error = math.inf
        self.settled_since = self.hold_until = None
        self.done = False
        self.phase = 'MOVING'
    @property
    def waypoint(self): return self.waypoints[self.index]
    @property
    def goal(self):
        w = self.waypoint
        return self.anchor.relative(w.x,w.y,w.yaw)
    def shift_after_pause(self,seconds):
        """Exclude stopped time from segment/progress timers, not trial limit."""
        self.segment_start += seconds
        self.last_progress += seconds
        self.settled_since = None
        if self.hold_until is not None: self.hold_until += seconds

    def update(self,observation,now):
        if self.done: return
        w,g,c = self.waypoint,self.goal,self.cfg
        p,v = observation.pose,observation.velocity
        distance,angle = math.hypot(g.x-p.x,g.y-p.y),abs(wrap(g.yaw-p.yaw))
        if self.hold_until is not None:
            if distance>2*c.goal_position_tolerance_m or angle>2*math.radians(c.goal_yaw_tolerance_deg):
                raise RuntimeError(f'Robot drifted away during hold: {w.name}')
            if now < self.hold_until: return
            if self.index+1 == len(self.waypoints):
                self.done = True
                self.phase = 'COMPLETE'
                return
            self.index += 1
            self.segment_start = self.last_progress = now
            self.best_error = math.inf
            self.settled_since = self.hold_until = None
            self.phase = 'MOVING'
            return
        if now-self.segment_start > w.timeout_s: raise RuntimeError(f'Waypoint timeout: {w.name}')
        error = distance+.3*angle
        if error < self.best_error-.015:
            self.best_error,self.last_progress = error,now
        at_goal = distance <= c.goal_position_tolerance_m and angle <= math.radians(c.goal_yaw_tolerance_deg)
        at_goal &= math.hypot(v.vx,v.vy) < .05 and abs(v.wz) < .08
        if at_goal:
            if self.settled_since is None: self.settled_since = now
            if now-self.settled_since >= c.goal_settle_s:
                self.hold_until = now+w.hold_s
                self.phase = 'HOLD'
        else:
            self.settled_since = None
            if now-self.last_progress > c.no_progress_timeout_s:
                raise RuntimeError(f'No measured progress: {w.name}; possible obstacle')
