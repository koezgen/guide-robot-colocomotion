import math
import json
import time
from contextlib import ExitStack
from .contracts import RAW_COLUMNS
from .mobility import yaw_of
from .telemetry import Telemetry
from .transport import AsyncCSV

class Recorder:
    def __init__(self,directory,metadata):
        self.directory,self.metadata = directory,metadata
        self.stack = ExitStack()
        self.stable_windows=[]
        self.telemetry=Telemetry(metadata['viewer_port']) if metadata.get('viewer','off')!='off' else None
        if self.telemetry: self.stack.callback(self.telemetry.close)
        directory.mkdir(parents=True,exist_ok=False)
        (directory/'metadata.json').write_text(json.dumps(metadata,indent=2,ensure_ascii=False),encoding='utf-8')
        try:
            self.raw = self.stack.enter_context(AsyncCSV(directory/'imu.csv',
                ['host_unix_s','host_monotonic_s','broker_monotonic_s',*RAW_COLUMNS,
                 'sensor_s','calibration_generation','valid','missing','roll_rad','pitch_rad','filtered_pitch_rad',
                 'pitch_rate_rad_s','trend_rad_s','qw','qx','qy','qz','omega_x_rad_s','omega_y_rad_s','omega_z_rad_s','lag_growth_s','clock_ready','clock_rate','trend_valid','gap','relative_yaw_rad']))
            self.controls = self.stack.enter_context(AsyncCSV(directory/'control.csv',
                ['host_unix_s','host_monotonic_s','mode','phase','waypoint','seq','condition_angle_deg',
                 'measured_pitch_deg','requested_vx','requested_vy','requested_wz','goal_odom_x','goal_odom_y','goal_odom_yaw',
                 'odom_x','odom_y','odom_yaw','actual_body_vx','actual_body_vy','actual_body_wz','battery_percent',
                 'robot_acquisition_s','robot_state_age_s','imu_age_s','command_submitted','last_ack_command_id','feedback']))
            self.adaptive_columns=['host_unix_s','host_monotonic_s','waypoint','seq','speed','state','slope_deg_s','sway_deg','stable','window_ready','actual_speed_mps']
            self.adaptive_log=self.stack.enter_context(AsyncCSV(directory/'adaptation.csv',self.adaptive_columns))
            self.window_columns=['sensor_start_s','sensor_end_s','samples','pitch_mean_deg','pitch_std_deg','roll_mean_deg','yaw_mean_deg','actual_speed_mean_mps','command_speed_mean_mps','slope_deg_s','sway_deg']
            self.window_log=self.stack.enter_context(AsyncCSV(directory/'stable_windows.csv',['participant_id','trial_id','waypoint',*self.window_columns]))
            self.events = self.stack.enter_context(AsyncCSV(directory/'events.csv',['host_unix_s','host_monotonic_s','event','detail']))
        except BaseException:
            self.stack.close()
            raise
    def imu(self,snap,raw):
        f = snap.features
        self.raw.write([time.time(),time.monotonic(),snap.broker_s,*raw.split(','),f.sensor_s,snap.generation,
            int(f.valid),f.missing,f.attitude.roll,f.attitude.pitch,f.filtered_pitch,f.fast_rate,f.trend,
            *f.attitude.q,*f.attitude.omega,snap.lag_growth_s,int(snap.clock_ready),snap.clock_rate,int(f.trend_valid),int(f.gap),yaw_of(f.attitude)])
        if self.telemetry: self.telemetry.send('imu',seq=f.seq,broker_s=snap.broker_s,pitch_deg=math.degrees(f.filtered_pitch),roll_deg=math.degrees(f.attitude.roll),yaw_deg=math.degrees(yaw_of(f.attitude)),calibrated=f.attitude.valid,clock_ready=snap.clock_ready,gyro_deg_s=[math.degrees(v) for v in f.attitude.omega],missing=f.missing,lag_ms=1000*snap.lag_growth_s)
    def event(self,name,detail=''):
        self.events.write([time.time(),time.monotonic(),name,detail])
        if self.telemetry and name!='imu_gap': self.telemetry.send('event',name=name,detail=detail)
    def adaptation(self,waypoint,snap,result,window,observation):
        from dataclasses import asdict
        d=asdict(result)
        actual=math.hypot(observation.velocity.vx,observation.velocity.vy)
        self.adaptive_log.write([time.time(),time.monotonic(),waypoint,snap.features.seq,
            *[d[k] for k in ('speed','state','slope_deg_s','sway_deg','stable','window_ready')],actual])
        if self.telemetry:self.telemetry.send('adaptive',**d)
        if window is not None:
            self.stable_windows.append(dict(window,waypoint=waypoint))
            self.window_log.write([self.metadata['participant_id'],self.metadata['trial_id'],waypoint,*[window[k] for k in self.window_columns]])
            self.event('stable_window',json.dumps(window))
    def control(self,mode,phase,waypoint,snap,velocity,goal,observation,sent,backend):
        import math
        now = time.monotonic()
        v,p = observation.velocity,observation.pose
        if self.telemetry:self.telemetry.send('control',phase=phase,waypoint=waypoint,actual_speed=math.hypot(v.vx,v.vy))
        self.controls.write([time.time(),now,mode,phase,waypoint,snap.features.seq,self.metadata.get('condition_angle_deg',''),
            math.degrees(snap.features.attitude.pitch),velocity.vx,velocity.vy,velocity.wz,
            goal.x if goal else '',goal.y if goal else '',goal.yaw if goal else '',p.x,p.y,p.yaw,v.vx,v.vy,v.wz,
            observation.battery_percent,observation.acquisition_s,now-observation.received_s,now-snap.broker_s,
            int(sent),backend.command_id if backend.command_id is not None else '',backend.feedback])
    def check(self):
        for writer in (self.raw,self.controls,self.events,self.adaptive_log,self.window_log): writer.check()
    def close(self):
        self.stack.close()
        summary={'participant_id':self.metadata['participant_id'],'trial_id':self.metadata['trial_id'],
            'kind':'candidate_low_sway_windows_not_validated_comfort','window_count':len(self.stable_windows),
            'windows':self.stable_windows}
        if self.stable_windows:
            total=sum(w['samples'] for w in self.stable_windows)
            summary['candidate_pitch_mean_deg']=sum(w['pitch_mean_deg']*w['samples'] for w in self.stable_windows)/total
            summary['candidate_pitch_range_deg']=[min(w['pitch_mean_deg'] for w in self.stable_windows),max(w['pitch_mean_deg'] for w in self.stable_windows)]
        (self.directory/'comfort_summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
