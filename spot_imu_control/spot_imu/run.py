"""Executable Spot mobility application. --freeroam OR --experiment-angle."""
import argparse
import csv
import importlib
import importlib.metadata
import json
import math
import queue
import re
import shutil
import socket
import statistics
import subprocess
import sys
import threading
import time
from contextlib import ExitStack
from dataclasses import asdict
from datetime import datetime,timezone
from pathlib import Path

from .mobility import MotionConfig,Neutral,Velocity,FreeRoamPolicy,RouteRunner,read_route,yaw_of
from .live_stream import IMUStream,IMUUnavailable
from .matlab_launch import MatlabViewer,find_matlab
from .recording import Recorder
from .experiment import AdaptiveExperiment
from .telemetry import OwnedViewer
from .spot_backend import SpotBackend,SimulatedBackend

ROOT = Path(__file__).resolve().parents[1]

class Console:
    def __init__(self):
        self.lines = queue.Queue()
        self.eof = False
        threading.Thread(target=self._read,daemon=True).start()
    def _read(self):
        for line in sys.stdin: self.lines.put(line.strip())
        self.eof = True
    def poll(self):
        try: return self.lines.get_nowait()
        except queue.Empty: return None

def load_callable(spec):
    module,name = spec.split(':',1)
    return getattr(importlib.import_module(module),name)

class OwnedBroker:
    def __init__(self,args,session):
        self.stop_file = session/'broker.stop'
        self.log = open(session/'broker_console.txt','w',encoding='utf-8')
        command = [sys.executable,'-m','spot_imu.broker','--baud',str(args.baud),
                   '--matlab-port',str(args.matlab_port),'--controller-port',str(args.imu_port),
                   '--log',str(session/'broker_raw.csv'),'--stop-file',str(self.stop_file)]
        if args.matlab=='off': command += ['--no-matlab']
        if args.simulate_imu: command += ['--simulate','--seconds',str(args.duration+300),'--stationary-seconds',str(args.duration+300)]
        else: command += ['--port',args.serial_port]
        try: self.process = subprocess.Popen(command,stdout=self.log,stderr=subprocess.STDOUT)
        except BaseException:
            self.log.close()
            raise
    def wait_ready(self,port):
        deadline = time.monotonic()+8
        while time.monotonic()<deadline:
            if self.process.poll() is not None: raise RuntimeError('Broker exited; see broker_console.txt')
            try:
                with socket.create_connection(('127.0.0.1',port),timeout=.2): pass
                # Catch startup port collisions before attaching to someone else's listener.
                time.sleep(.1)
                if self.process.poll() is not None: raise RuntimeError('Broker startup failed')
                return
            except OSError: time.sleep(.05)
        raise TimeoutError('Broker did not start')
    def close(self):
        if self.process.poll() is None:
            self.stop_file.touch()
            try: self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.log.close()
    def __enter__(self): return self
    def __exit__(self,*args): self.close()


def calibration_sound():
    """Nonblocking cue; no audio dependency in the control process."""
    def play():
        try:
            if sys.platform=='win32':
                import winsound
                winsound.Beep(880,180)
                winsound.Beep(1175,250)
            else: print('\a',end='',flush=True)
        except Exception: pass
    threading.Thread(target=play,daemon=True).start()

def prepare_participant(stream,backend,cfg,recorder,console,seconds):
    deadline=time.monotonic()+cfg.calibration_timeout_s
    print('CALIBRATING: leave the bar stationary. Wait for the sound before gripping it.',flush=True)
    recorder.event('calibrating','Keep the bar stationary; wait for the sound.')
    while True:
        now=time.monotonic()
        recorder.check();backend.poll(now)
        line=console.poll()
        if line is not None and line.lower() in ('q','quit','stop'):raise KeyboardInterrupt
        if console.eof:raise RuntimeError('Operator console closed')
        try:snap=stream.get()
        except IMUUnavailable:snap=None
        if snap is not None and snap.features.attitude.valid and snap.clock_ready:break
        if now>=deadline:raise TimeoutError('Gyro/clock calibration timed out')
        time.sleep(.02)
    generation=snap.generation
    calibration_sound()
    recorder.event('calibration_ready','Hold the bar and get ready to start the experiment.')
    print('CALIBRATION COMPLETE — hold the bar and get ready to start the experiment.',flush=True)
    until=time.monotonic()+seconds;last_number=None
    while time.monotonic()<until:
        now=time.monotonic();recorder.check();backend.poll(now)
        line=console.poll()
        if line is not None and line.lower() in ('q','quit','stop'):raise KeyboardInterrupt
        if console.eof:raise RuntimeError('Operator console closed')
        try:snap=stream.get()
        except IMUUnavailable:snap=None
        if snap is not None and snap.generation!=generation:raise RuntimeError('IMU reset during preparation; recalibrate before starting')
        remaining=math.ceil(until-now)
        if remaining!=last_number:
            last_number=remaining
            recorder.event('prepare_countdown',f'Hold the bar. Trajectory preparation in {remaining} seconds.')
            print(f'Hold the bar: {remaining}s remaining before start preparation.',flush=True)
        time.sleep(.02)


def capture_neutral(stream,backend,cfg,recorder,console=None):
    deadline = time.monotonic()+cfg.calibration_timeout_s
    values = []
    last_seq = None
    last_print = 0.
    while time.monotonic()<deadline:
        now = time.monotonic()
        if console is not None:
            line=console.poll()
            if line is not None and line.lower() in ('q','quit','stop'):raise KeyboardInterrupt
            if console.eof:raise RuntimeError('Operator console closed')
        recorder.check()
        backend.poll(now)
        try: snap = stream.get()
        except IMUUnavailable:
            values.clear()
            time.sleep(.01)
            continue
        if snap is not None and snap.features.valid and snap.clock_ready:
            f = snap.features
            if f.seq != last_seq:
                last_seq = f.seq
                if math.sqrt(sum(x*x for x in f.attitude.omega))>.12:
                    values.clear()
                else: values.append((now,f.filtered_pitch,f.attitude.roll,yaw_of(f.attitude),snap.generation))
                # Keep a contiguous window and verify pose stability as well as gyro.
                while len(values)>1 and values[1][0]<now-cfg.neutral_capture_s: values.pop(0)
                if len(values)>=10 and values[-1][0]-values[0][0]>=cfg.neutral_capture_s and len({v[4] for v in values})==1:
                    pitches,rolls = [v[1] for v in values],[v[2] for v in values]
                    if statistics.pstdev(pitches)<math.radians(1.5) and statistics.pstdev(rolls)<math.radians(2.):
                        yaw = math.atan2(sum(math.sin(v[3]) for v in values),sum(math.cos(v[3]) for v in values))
                        neutral = Neutral(statistics.mean(pitches),statistics.mean(rolls),yaw)
                        recorder.event('neutral_captured',json.dumps(asdict(neutral)))
                        return neutral,snap.generation
        else: values.clear()
        if now-last_print>2:
            print(f'Waiting for stable neutral: {stream.diagnostics}; neutral_samples={len(values)}',flush=True)
            last_print = now
        time.sleep(.01)
    raise TimeoutError('IMU could not calibrate/capture a stable neutral posture')

def wait_for_start(console,stream,backend,recorder):
    print('READY. Press Enter to start movement; q + Enter cancels. Ctrl+C always stops this app.',flush=True)
    while True:
        recorder.check()
        backend.poll(time.monotonic())
        try: stream.get()
        except IMUUnavailable: pass
        line = console.poll()
        if line is not None:
            if line.lower() in ('q','quit','stop'): raise KeyboardInterrupt
            if line == '': return
        if console.eof: raise RuntimeError('Console closed before START')
        time.sleep(.02)


def drive(mode,stream,backend,recorder,cfg,neutral,generation,waypoints,duration,console,policy_factory=None):
    now = time.monotonic()
    observation = backend.poll(now)
    anchor = observation.pose
    route = RouteRunner(waypoints,anchor,cfg,now) if mode=='experiment-angle' else None
    policy = policy_factory(cfg,neutral) if policy_factory else FreeRoamPolicy(cfg,neutral)
    adaptive = AdaptiveExperiment(cfg,waypoints[0].speed) if route else None
    recorder.event('trial_start',json.dumps({'anchor_odom':asdict(anchor),'neutral':asdict(neutral)}))
    start = last_tick = last_goal = last_print = now
    last_phase = None
    command_seq = 0
    paused_at = healthy_since = None
    period = 1/cfg.control_hz
    print('MOVING. q + Enter or Ctrl+C stops. External robot E-stop remains active.',flush=True)
    try:
        while True:
            now = time.monotonic()
            if now-last_tick<period:
                time.sleep(min(.005,period-(now-last_tick)))
                continue
            dt,last_tick = now-last_tick,now
            if dt>cfg.max_tick_gap_s: raise RuntimeError('Control-loop deadline missed')
            recorder.check()
            line = console.poll()
            if line is not None and line.lower() in ('q','quit','stop'): raise KeyboardInterrupt
            if console.eof: raise RuntimeError('Operator console closed')
            observation = backend.poll(now)
            unavailable = None
            try:
                snap = stream.get()
                if snap is None: raise IMUUnavailable('No IMU sample')
                if snap.generation != generation: raise RuntimeError('IMU reset or long data gap during movement')
                if not (snap.features.valid and snap.clock_ready):
                    raise IMUUnavailable('IMU features temporarily unavailable')
            except IMUUnavailable as exc:
                unavailable = str(exc)
            if unavailable is not None and paused_at is None:
                backend.stop()
                paused_at = now
                policy.reset()
                if adaptive: adaptive.reset()
                recorder.event('imu_pause',unavailable)
                print(f'PAUSED: {unavailable}. When stable, r + Enter resumes; q stops.',flush=True)
                # stop() may wait for the outstanding RPC: do not count this as
                # an unexpected movement-loop deadline miss on the next tick.
                last_tick = time.monotonic()
            if paused_at is not None:
                backend.send_velocity(Velocity())
                if now-start >= duration: raise TimeoutError('Trial time limit reached while paused')
                if unavailable is not None: healthy_since = None
                elif healthy_since is None: healthy_since = now
                if line is not None and line.lower() == 'r':
                    if healthy_since is not None and now-healthy_since >= .5:
                        if route is not None: route.shift_after_pause(now-paused_at)
                        recorder.event('imu_resume',f'paused_s={now-paused_at:.3f}')
                        paused_at = healthy_since = None
                        last_goal = -math.inf
                        last_tick = time.monotonic()
                        print('RESUMED by operator.',flush=True)
                    else: print('Still waiting for 0.5 s of healthy IMU data; press r again when stable.',flush=True)
                continue
            if math.hypot(observation.pose.x-anchor.x,observation.pose.y-anchor.y)>cfg.max_distance_from_start_m:
                raise RuntimeError('Robot exceeded configured distance from start')
            if now-start>=duration:
                if route is not None: raise TimeoutError('Trial ended before all waypoints completed')
                return 'completed'
            velocity,goal,sent = Velocity(),None,False
            if route is not None:
                route.update(observation,now)
                phase_key = (route.index,route.phase)
                if phase_key != last_phase:
                    recorder.event('route_phase',json.dumps({'index':route.index,'name':route.waypoint.name,'phase':route.phase}))
                    last_phase = phase_key
                    last_goal = -math.inf
                if route.done: return 'completed'
                phase,name = route.phase,route.waypoint.name
                if phase=='HOLD':
                    adaptive.reset()
                    sent = backend.send_velocity(Velocity())
                else:
                    goal = route.goal
                    distance=math.hypot(goal.x-observation.pose.x,goal.y-observation.pose.y)
                    eligible = distance > cfg.experiment_goal_gate_m
                    adjustment,window=adaptive.update(snap.features,observation,dt,eligible)
                    recorder.adaptation(name,snap,adjustment,window,observation)
                    sent = backend.send_goal(goal, adaptive.speed)
                    if sent: 
                        last_goal = now
            else:
                phase,name = 'FREEROAM',''
                velocity = policy.update(snap.features,dt)
                sent = backend.send_velocity(velocity)
            command_seq += int(sent)
            recorder.control(mode,phase,name,snap,velocity,goal,observation,sent,backend)
            if now-last_print>=1:
                print(f'{phase} {name} pitch={math.degrees(snap.features.filtered_pitch):.1f}deg '
                      f'pose=({observation.pose.x:.2f},{observation.pose.y:.2f}) '
                      f'imu_age={1000*(now-snap.broker_s):.0f}ms cmds={command_seq}'
                      +(f' speed={adaptive.speed:.3f}m/s {adaptive.last.state} trend={adaptive.last.slope_deg_s:+.2f}deg/s' if adaptive else ''),flush=True)
                last_print = now
    finally:
        backend.stop()  # Before CSV flushing, user rating or process cleanup.


def write_result(session,metadata,status,rating,note,error):
    with open(session/'trial.csv','x',newline='',encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['session_id','participant_id','trial_id','mode','condition_angle_deg','angle_setting_method',
                         'rating_1_to_7','status','simulated_robot','note','error'])
        writer.writerow([session.name,metadata['participant_id'],metadata['trial_id'],metadata['mode'],
            metadata.get('condition_angle_deg',''),'adaptive_speed_observed_pitch' if metadata.get('adaptive_experiment') else 'manual_fixture_or_existing_arm_pose',rating or '',status,
            int(metadata['simulated_robot']),note,error])


def parser():
    p = argparse.ArgumentParser(description='Spot + live IMU study runner')
    modes = p.add_mutually_exclusive_group(required=True)
    modes.add_argument('--freeroam',action='store_true')
    modes.add_argument('--experiment-angle','--experiment',dest='experiment_angle',action='store_true')
    p.add_argument('--hostname',help='Spot IP/hostname; required for real robot')
    p.add_argument('--username',help='Or BOSDYN_CLIENT_USERNAME; password prompted or env BOSDYN_CLIENT_PASSWORD')
    p.add_argument('--simulated-robot',action='store_true')
    p.add_argument('--power-on',action='store_true',help='Power on if needed; otherwise require motors already ON')
    sources = p.add_mutually_exclusive_group()
    sources.add_argument('--serial-port',help='Start/own broker on this COM; omit to attach to running broker')
    sources.add_argument('--simulate-imu',action='store_true',help='Only allowed with --simulated-robot')
    p.add_argument('--baud',type=int,default=230400)
    p.add_argument('--imu-port',type=int,default=7102)
    p.add_argument('--matlab-port',type=int,default=7101)
    p.add_argument('--matlab',choices=['auto','external','off'],default='off')
    p.add_argument('--matlab-exe')
    p.add_argument('--viewer',choices=['auto','external','off'],default='auto')
    p.add_argument('--viewer-port',type=int,default=7103)
    p.add_argument('--prepare-seconds',type=float,default=8.,help='After calibration cue, time to grip bar before neutral capture and automatic trajectory')
    p.add_argument('--manual-start',action='store_true',help='Require Enter after grip countdown')
    p.add_argument('--pitch-sign',type=float,choices=[-1.,1.],help='Use +1 when raising bar increases pitch; -1 when it decreases')
    p.add_argument('--config')
    p.add_argument('--route','--trajectory',dest='route',help='CSV fixed trial-start frame waypoints')
    p.add_argument('--participant',default='pilot')
    p.add_argument('--trial',default='T01')
    p.add_argument('--angle-deg',type=float,help='Experimental condition, NOT an arm command')
    p.add_argument('--duration',type=float)
    p.add_argument('--auto-start',action='store_true',help='Start after calibration/neutral without pressing Enter')
    p.add_argument('--rating',type=int,choices=range(1,8),help='Optional known rating; otherwise ask after trial')
    p.add_argument('--no-rating-prompt',action='store_true')
    p.add_argument('--note',default='')
    p.add_argument('--output',default='sessions')
    p.add_argument('--pipeline-factory',help='Trusted module:function, no args -> Pipeline')
    p.add_argument('--policy-factory',help='Trusted module:function(cfg,neutral) -> intent policy; freeroam only')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    mode = 'experiment-angle' if args.experiment_angle else 'freeroam'
    config_path = args.config or str(ROOT/'configs'/('experiment.json' if args.experiment_angle else 'freeroam.json'))
    cfg = MotionConfig.load(config_path)
    if args.pitch_sign is not None: cfg.pitch_sign=args.pitch_sign
    if not math.isfinite(args.prepare_seconds) or not 0<=args.prepare_seconds<=120:p.error('prepare-seconds must be 0..120')
    if args.auto_start and args.manual_start:p.error('Choose auto-start or manual-start')
    if not 1<=args.viewer_port<=65535:p.error('Invalid viewer port')
    args.duration = cfg.trial_max_seconds if args.duration is None else args.duration
    if not math.isfinite(args.duration) or not 0<args.duration<=cfg.trial_max_seconds: p.error('duration outside configured trial limit')
    if not args.simulated_robot and not args.hostname: p.error('--hostname required')
    if args.simulate_imu and not args.simulated_robot: p.error('Synthetic IMU cannot control real robot')
    for value in (args.participant,args.trial):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,48}',value): p.error('Participant/trial IDs: letters, digits, underscore, hyphen only')
    if args.angle_deg is not None and not math.isfinite(args.angle_deg): p.error('angle-deg must be finite when supplied')
    if args.experiment_angle and args.policy_factory: p.error('--policy-factory applies only to freeroam')
    route_path = args.route or str(ROOT/'configs/straight_return.csv')
    waypoints = read_route(route_path,cfg) if args.experiment_angle else []
    if args.matlab=='auto': find_matlab(args.matlab_exe)  # Fail before connecting/moving robot.
    pipeline_factory = load_callable(args.pipeline_factory) if args.pipeline_factory else None
    policy_factory = load_callable(args.policy_factory) if args.policy_factory else None
    session_id = datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.participant+'_'+args.trial
    session = (Path(args.output)/session_id).resolve()
    try: sdk_version = importlib.metadata.version('bosdyn-client')
    except importlib.metadata.PackageNotFoundError: sdk_version = 'not-installed'
    metadata = {'sdk_version':sdk_version,'schema_version':3,'created_utc':datetime.now(timezone.utc).isoformat(),'mode':mode,
                'participant_id':args.participant,'trial_id':args.trial,'condition_angle_deg':args.angle_deg,
                'simulated_robot':args.simulated_robot,'synthetic_imu':args.simulate_imu,'config':asdict(cfg),
                'route':[asdict(w) for w in waypoints],'baud':args.baud,'matlab':args.matlab,
                'viewer':args.viewer,'viewer_port':args.viewer_port,'prepare_seconds':args.prepare_seconds,'adaptive_experiment':args.experiment_angle,
                'pipeline_factory':args.pipeline_factory,'policy_factory':args.policy_factory,
                'note':args.note,'condition_angle_is_not_commanded_arm_angle':True}
    status,error,rating = 'aborted','',args.rating
    console = None
    print(f'Session: {session}\nMode: {mode}; MATLAB: {args.matlab}',flush=True)
    try:
        with ExitStack() as stack:
            recorder = stack.enter_context(Recorder(session,metadata))
            if args.viewer=='auto': stack.enter_context(OwnedViewer(session,args.viewer_port))
            if args.experiment_angle: shutil.copyfile(route_path,session/'route.csv')
            if args.serial_port or args.simulate_imu:
                owned = stack.enter_context(OwnedBroker(args,session))
                owned.wait_ready(args.imu_port)
            stream = stack.enter_context(IMUStream(args.imu_port,cfg,recorder,pipeline_factory() if pipeline_factory else None))
            if args.matlab=='auto':
                viewer = stack.enter_context(MatlabViewer(session,args.matlab_port,args.matlab_exe))
                print('Launching MATLAB live_imu; waiting for viewer connection...',flush=True)
                viewer.wait_ready(lambda:(recorder.check(),stream.get()))
                recorder.event('matlab_ready')
            elif args.matlab=='external':
                print(f"MATLAB: addpath('{ROOT/'matlab'}'); live_imu('127.0.0.1',{args.matlab_port});",flush=True)
            backend = stack.enter_context(SimulatedBackend(cfg,recorder.event) if args.simulated_robot else
                SpotBackend(args.hostname,args.username,cfg,args.power_on,recorder.event))
            # Start console reader AFTER authentication/password input has finished.
            console = Console()
            # Gyro calibration occurs with the bar stationary, before participant grip.
            prepare_participant(stream,backend,cfg,recorder,console,args.prepare_seconds)
            neutral,generation = capture_neutral(stream,backend,cfg,recorder,console)
            if args.manual_start or (not args.experiment_angle and not args.auto_start):
                recorder.event('waiting_start')
                wait_for_start(console,stream,backend,recorder)
                neutral,generation = capture_neutral(stream,backend,cfg,recorder,console)
            status = drive(mode,stream,backend,recorder,cfg,neutral,generation,waypoints,args.duration,console,policy_factory)
            recorder.event('trial_end',status)
    except KeyboardInterrupt:
        status = 'aborted'
        error = 'operator_stop'
        print('Stopped by operator.',flush=True)
    except Exception as exc:
        status = 'aborted'
        error = str(exc)
        print(f'TRIAL STOPPED: {exc}',file=sys.stderr,flush=True)
    if not session.exists(): return 1
    if args.experiment_angle and status=='completed' and rating is None and not args.no_rating_prompt:
        print('Robot movement stopped. Rate this angle 1..7 (higher=preferred), or Enter to leave blank:',flush=True)
        while True:
            line = console.poll() if console else None
            if line is not None:
                if line=='': break
                if line in ('1','2','3','4','5','6','7'):
                    rating = int(line)
                    break
                print('Enter 1..7 or blank:',flush=True)
            if console and console.eof: break
            time.sleep(.05)
    with open(session/'outcome.json','w',encoding='utf-8') as f:
        json.dump({'status':status,'error':error,'ended_utc':datetime.now(timezone.utc).isoformat()},f,indent=2)
    write_result(session,metadata,status,rating,args.note,error)
    print(f'{status.upper()}: {session}',flush=True)
    return 0 if status=='completed' else 1

if __name__=='__main__': raise SystemExit(main())
