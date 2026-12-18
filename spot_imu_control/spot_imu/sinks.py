"""Output adapters. SDK imports are optional; the existing SDK install is reused."""
import math
import time
from .contracts import Intent

class DryRunSink:
    def __init__(self): self.latest = Intent()
    def healthy(self): return True
    def submit(self,intent):
        self.latest = intent
        return True
    def stop(self): self.latest = Intent()
    def close(self): self.stop()

class SpotCommandSink:
    """Inject an authenticated RobotCommandClient and application-owned mapping.

    build_command(intent, ttl_s) -> RobotCommand protobuf. The mapper MUST encode
    expiry for its command family; end_time_secs alone is not universal (e.g. arm
    trajectories). validate/limits/frame calibration belong to that mapper.
    stop_command() -> RobotCommand protobuf appropriate for the controlled part.
    session_healthy() -> bool: lease, E-stop, time sync and robot feedback checks.

    One in-flight RPC; no command queue. A timeout/error latches a fault until
    restart. RPC completion is acknowledgement, not proof of executed motion.
    Existing application owns power, stand, lease, E-stop and session lifecycle.
    """
    def __init__(self, client, build_command, stop_command, session_healthy,
                 ttl_s=.15,rpc_timeout_s=.1):
        if ttl_s <= 0 or rpc_timeout_s <= 0: raise ValueError('Positive deadlines required')
        self.client,self.build_command,self.stop_command,self.session_healthy = client,build_command,stop_command,session_healthy
        self.ttl,self.timeout = ttl_s,rpc_timeout_s
        self.pending = None
        self.submitted = 0.
        self.error = None
        self.armed = False
        self.stop_future = None

    def healthy(self):
        if self.error: return False
        try:
            if not self.session_healthy(): return False
            if self.stop_future is not None:
                if not self.stop_future.done(): return False
                self.stop_future.result()
                self.stop_future = None
            if self.pending is not None:
                if self.pending.done():
                    self.pending.result()
                    self.pending = None
                elif time.monotonic()-self.submitted > self.timeout:
                    raise TimeoutError('Spot command RPC exceeded deadline')
            return True
        except Exception as exc:
            self.error = exc
            return False

    def submit(self,intent):
        if not intent.active or not math.isfinite(intent.pitch_rate_rad_s): return False
        if not self.healthy(): return False
        if self.pending is not None: return True  # Busy: skip, never enqueue stale intent.
        try:
            cmd = self.build_command(intent,self.ttl)
            self.armed = True  # A failing RPC can still have reached robot.
            self.submitted = time.monotonic()
            self.pending = self.client.robot_command_async(command=cmd,
                end_time_secs=time.time()+self.ttl,timeout=self.timeout)
            return True
        except Exception as exc:
            self.error = exc
            return False

    def stop(self):
        if not self.armed: return
        self.armed = False
        try:
            # Best effort. RPCs may race; mapper-provided expiry is still mandatory.
            self.stop_future = self.client.robot_command_async(
                command=self.stop_command(), timeout=self.timeout)
        except Exception as exc: self.error = exc

    def close(self):
        self.stop()
        if self.stop_future is not None:
            try: self.stop_future.result(timeout=self.timeout)
            except Exception as exc: self.error = exc
        if self.error: raise RuntimeError('Spot output fault') from self.error
