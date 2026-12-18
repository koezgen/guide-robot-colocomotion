"""Concrete Boston Dynamics SDK backend; no application-supplied command builders."""
import math
import threading
import time
from contextlib import ExitStack
from .mobility import Pose, Velocity, RobotObservation


def mobility_params(cfg,speed=None):
    from bosdyn.api import geometry_pb2
    from bosdyn.api.spot import robot_command_pb2 as spot_pb
    limit = cfg.max_forward_mps if speed is None else speed
    reverse = cfg.max_reverse_mps if speed is None else speed
    return spot_pb.MobilityParams(
        locomotion_hint=spot_pb.HINT_AUTO,
        vel_limit=geometry_pb2.SE2VelocityLimit(
            max_vel=geometry_pb2.SE2Velocity(linear=geometry_pb2.Vec2(x=limit,y=limit),angular=cfg.max_turn_rad_s),
            min_vel=geometry_pb2.SE2Velocity(linear=geometry_pb2.Vec2(x=-reverse,y=-limit),angular=-cfg.max_turn_rad_s)),
        obstacle_params=spot_pb.ObstacleParams(
            disable_vision_foot_obstacle_avoidance=False,
            disable_vision_foot_constraint_avoidance=False,
            disable_vision_body_obstacle_avoidance=False,
            disable_vision_foot_obstacle_body_assist=False,
            disable_vision_negative_obstacles=False,
            obstacle_avoidance_padding=cfg.obstacle_padding_m))


def velocity_command(velocity,cfg):
    from bosdyn.client.robot_command import RobotCommandBuilder
    if not all(map(math.isfinite,(velocity.vx,velocity.vy,velocity.wz))): raise ValueError('Nonfinite velocity')
    if not -cfg.max_reverse_mps <= velocity.vx <= cfg.max_forward_mps: raise ValueError('vx outside limits')
    if abs(velocity.vy)>1e-9 or abs(velocity.wz)>cfg.max_turn_rad_s+1e-9: raise ValueError('Invalid vy/wz')
    return RobotCommandBuilder.synchro_velocity_command(velocity.vx,velocity.vy,velocity.wz,
                                                        params=mobility_params(cfg),frame_name='body')


def trajectory_command(goal,cfg,speed):
    from bosdyn.client.robot_command import RobotCommandBuilder
    if not all(map(math.isfinite,(goal.x,goal.y,goal.yaw,speed))) or not 0<speed<=min(cfg.max_forward_mps,cfg.max_reverse_mps):
        raise ValueError('Invalid goal/speed')
    return RobotCommandBuilder.synchro_se2_trajectory_point_command(goal.x,goal.y,goal.yaw,'odom',
                                                                   params=mobility_params(cfg,speed))

class SpotBackend:
    def __init__(self,hostname,username,cfg,power_on=False,event=lambda *args:None):
        self.hostname,self.username,self.cfg,self.power_on = hostname,username,cfg,power_on
        self.event = event
        self.stack = ExitStack()
        self.robot = self.client = self.keeper = None
        self.observation = None
        self.lease_failed = threading.Event()
        self.pending_command = self.pending_state = self.pending_feedback = None
        self.command_started = self.state_started = self.feedback_started = 0.
        self.last_state_request = self.last_feedback_request = -math.inf
        self.command_id = None
        self.feedback = ''
        self.last_poll = time.monotonic()
        self.monitoring = False
        self.moved = False
        self.last_acquisition = -math.inf

    def __enter__(self):
        try:
            import os
            import getpass
            import bosdyn.client
            from bosdyn.client.lease import LeaseClient, LeaseKeepAlive
            from bosdyn.client.robot_command import RobotCommandClient, blocking_stand
            from bosdyn.client.robot_state import RobotStateClient
            sdk = bosdyn.client.create_standard_sdk('imu-mobility-study')
            self.robot = sdk.create_robot(self.hostname)
            username = self.username or os.getenv('BOSDYN_CLIENT_USERNAME') or input('Spot username: ')
            password = os.getenv('BOSDYN_CLIENT_PASSWORD') or getpass.getpass('Spot password: ')
            self.robot.authenticate(username,password)
            self.robot.time_sync.wait_for_sync(timeout_sec=10)
            self.stack.callback(self.robot.time_sync.stop)
            if self.robot.is_estopped(timeout=3):
                raise RuntimeError('External E-stop is active. This app does not clear or reconfigure E-stop.')
            lease_client = self.robot.ensure_client(LeaseClient.default_service_name)
            self.keeper = self.stack.enter_context(LeaseKeepAlive(lease_client,must_acquire=True,return_at_exit=True,
                on_failure_callback=lambda exc:self.lease_failed.set(),
                keep_running_cb=lambda: not self.monitoring or time.monotonic()-self.last_poll<1.))
            self.client = self.robot.ensure_client(RobotCommandClient.default_service_name)
            self.state_client = self.robot.ensure_client(RobotStateClient.default_service_name)
            if not self.robot.is_powered_on(timeout=3):
                if not self.power_on: raise RuntimeError('Robot motors off. Use --power-on to authorize power-on/stand.')
                self.robot.power_on(timeout_sec=20)
            self.moved = True
            blocking_stand(self.client,timeout_sec=15)
            self._accept_state(self.state_client.get_robot_state(timeout=3),time.monotonic())
            self.event('sdk_connected','authenticated, lease acquired, time sync established, standing')
            return self
        except BaseException:
            self.close()
            raise

    def _accept_state(self,state,now):
        from bosdyn.api import robot_state_pb2
        from bosdyn.client.frame_helpers import get_se2_a_tform_b
        if state.power_state.motor_power_state != robot_state_pb2.PowerState.STATE_ON:
            raise RuntimeError('Motor power not ON')
        if any(e.state != robot_state_pb2.EStopState.STATE_NOT_ESTOPPED for e in state.estop_states):
            raise RuntimeError('Robot E-stop state not clear')
        if state.behavior_fault_state.faults:
            raise RuntimeError('Robot reported behavior fault')
        pose = get_se2_a_tform_b(state.kinematic_state.transforms_snapshot,'odom','body')
        if pose is None: raise RuntimeError('Missing odom/body transform')
        velocity = state.kinematic_state.velocity_of_body_in_odom
        c,s = math.cos(pose.angle),math.sin(pose.angle)
        vx = c*velocity.linear.x+s*velocity.linear.y
        vy = -s*velocity.linear.x+c*velocity.linear.y
        stamp = state.kinematic_state.acquisition_timestamp
        acquisition = stamp.seconds+stamp.nanos*1e-9
        if acquisition < self.last_acquisition: raise RuntimeError('Robot state timestamp moved backwards')
        received = now if acquisition > self.last_acquisition or self.observation is None else self.observation.received_s
        self.last_acquisition = acquisition
        values = (pose.x,pose.y,pose.angle,vx,vy,velocity.angular.z)
        if not all(map(math.isfinite,values)): raise RuntimeError('Nonfinite robot state')
        self.observation = RobotObservation(Pose(pose.x,pose.y,pose.angle),Velocity(vx,vy,velocity.angular.z),received,
                                            state.power_state.locomotion_charge_percentage.value,acquisition)

    def poll(self,now):
        self.last_poll = now
        self.monitoring = True
        if self.lease_failed.is_set() or not self.keeper.is_alive(): raise RuntimeError('Lease keepalive failed')
        if not self.robot.time_sync.has_established_time_sync: raise RuntimeError('Time sync lost')
        if self.pending_command is not None:
            if self.pending_command.done():
                self.command_id = self.pending_command.result()
                self.pending_command = None
            elif now-self.command_started > self.cfg.rpc_timeout_s:
                raise TimeoutError('Movement command RPC timed out')
        if self.pending_state is not None:
            if self.pending_state.done():
                self._accept_state(self.pending_state.result(),now)
                self.pending_state = None
            elif now-self.state_started > self.cfg.rpc_timeout_s: raise TimeoutError('Robot-state RPC timed out')
        if self.pending_state is None and now-self.last_state_request >= .1:
            self.pending_state = self.state_client.get_robot_state_async(timeout=self.cfg.rpc_timeout_s)
            self.state_started = self.last_state_request = now
        if self.pending_feedback is not None:
            if self.pending_feedback.done():
                response = self.pending_feedback.result()
                self.pending_feedback = None
                self._accept_feedback(response,self.feedback_for_id)
            elif now-self.feedback_started > self.cfg.rpc_timeout_s: raise TimeoutError('Command feedback RPC timed out')
        if self.command_id is not None and self.pending_feedback is None and now-self.last_feedback_request >= .1:
            self.feedback_for_id = self.command_id
            self.pending_feedback = self.client.robot_command_feedback_async(self.command_id,timeout=self.cfg.rpc_timeout_s)
            self.feedback_started = self.last_feedback_request = now
        if self.observation is None or now-self.observation.received_s > self.cfg.max_robot_age_s:
            raise RuntimeError('Robot state stale')
        return self.observation

    def _accept_feedback(self,response,command_id):
        from bosdyn.api import basic_command_pb2 as pb
        m = response.feedback.synchronized_feedback.mobility_command_feedback
        self.feedback = f'{command_id}:{pb.RobotCommandFeedbackStatus.Status.Name(m.status)}'
        # Feedback for an already superseded command is expected to say overridden.
        if command_id != self.command_id: return
        if m.status == pb.RobotCommandFeedbackStatus.STATUS_COMMAND_OVERRIDDEN and self.pending_command is not None: return
        if m.status not in (pb.RobotCommandFeedbackStatus.STATUS_PROCESSING,pb.RobotCommandFeedbackStatus.STATUS_UNKNOWN):
            raise RuntimeError(f'Mobility feedback: {self.feedback}')
        if m.HasField('se2_trajectory_feedback'):
            f = m.se2_trajectory_feedback
            self.feedback += ':'+pb.SE2TrajectoryCommand.Feedback.Status.Name(f.status)
            if f.final_goal_status == pb.SE2TrajectoryCommand.Feedback.FINAL_GOAL_STATUS_BLOCKED:
                raise RuntimeError('SDK reports trajectory final goal blocked')

    def _send(self,command):
        if self.pending_command is not None: return False
        self.command_started = time.monotonic()
        self.moved = True
        self.pending_command = self.client.robot_command_async(command=command,
            end_time_secs=time.time()+self.cfg.command_ttl_s,timeout=self.cfg.rpc_timeout_s)
        return True
    def send_velocity(self,velocity): return self._send(velocity_command(velocity,self.cfg))
    def send_goal(self,goal,speed): return self._send(trajectory_command(goal,self.cfg,speed))

    def stop(self):
        if self.client is None or not self.moved: return
        # Let an already-sent movement RPC finish or reach its RPC deadline first.
        if self.pending_command is not None:
            try: self.pending_command.result(timeout=self.cfg.rpc_timeout_s)
            except Exception: pass
            self.pending_command = None
        self.command_id = self.client.robot_command(command=velocity_command(Velocity(),self.cfg),
            end_time_secs=time.time()+self.cfg.command_ttl_s,timeout=self.cfg.rpc_timeout_s)
        self.moved = False
        self.event('stop_requested','zero velocity acknowledged; motors remain on')
    def close(self):
        try:
            try: self.stop()
            except Exception as exc: self.event('stop_rpc_failed',str(exc))
        finally:
            self.monitoring = False
            self.stack.close()
    def __exit__(self,*args): self.close()

class SimulatedBackend:
    """Kinematic software test double, NOT Spot physics or obstacle simulation."""
    def __init__(self,cfg,event=lambda *args:None):
        self.cfg,self.event = cfg,event
        self.pose = Pose(0.,0.,0.)
        self.velocity = Velocity()
        self.goal = None
        self.speed = .1
        self.until = 0.
        self.last = time.monotonic()
        self.command_id = 0
        self.feedback = 'SIMULATED'
        self.observation = RobotObservation(self.pose,self.velocity,self.last,100.)
    def __enter__(self): return self
    def poll(self,now):
        dt = min(now-self.last,.1)
        self.last = now
        if now > self.until: self.velocity = Velocity()
        elif self.goal:
            dx,dy = self.goal.x-self.pose.x,self.goal.y-self.pose.y
            distance = math.hypot(dx,dy)
            wx,wy = (dx/distance*self.speed,dy/distance*self.speed) if distance>.02 else (0.,0.)
            c,s = math.cos(self.pose.yaw),math.sin(self.pose.yaw)
            from .mobility import clamp,wrap
            self.velocity = Velocity(c*wx+s*wy,-s*wx+c*wy,clamp(2*wrap(self.goal.yaw-self.pose.yaw),self.cfg.max_turn_rad_s))
        c,s = math.cos(self.pose.yaw),math.sin(self.pose.yaw)
        v = self.velocity
        self.pose = Pose(self.pose.x+(c*v.vx-s*v.vy)*dt,self.pose.y+(s*v.vx+c*v.vy)*dt,self.pose.yaw+v.wz*dt)
        self.observation = RobotObservation(self.pose,v,now,100.,now)
        return self.observation
    def send_velocity(self,velocity):
        self.goal,self.velocity = None,velocity
        self.until = time.monotonic()+self.cfg.command_ttl_s
        self.command_id += 1
        return True
    def send_goal(self,goal,speed):
        self.goal,self.speed = goal,speed
        self.until = time.monotonic()+self.cfg.command_ttl_s
        self.command_id += 1
        return True
    def stop(self):
        self.goal,self.velocity = None,Velocity()
        self.until = 0.
    def close(self): self.stop()
    def __exit__(self,*args): self.close()
