"""IMU recording + Tkinter display during independent tablet teleoperation.

No SDK connection, lease, E-stop registration, stand or motion commands.
python -m spot_imu.record_only --participant P1 --serial-port COM3
"""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time
from .live_stream import IMUStream, IMUUnavailable
from .mobility import MotionConfig
from .recording import Recorder
from .run import Console, OwnedBroker, calibration_sound


class Recording(Recorder):
    def __init__(self, *args):
        self.samples = self.missing = 0
        super().__init__(*args)

    def imu(self, snap, raw):
        super().imu(snap, raw)
        self.samples += 1
        self.missing += snap.features.missing


class Monitor:
    def __init__(self, session, args):
        self.log = (session/'viewer_console.txt').open('w', encoding='utf-8')
        ready = session/'record_viewer.ready'
        self.process = None
        try:
            self.process = subprocess.Popen([sys.executable, '-m', 'spot_imu.record_viewer',
                '--port', str(args.viewer_port), '--participant', args.participant, '--trial', args.trial,
                '--stop-file', str(session/'recording.stop'), '--ready-file', str(ready)],
                stdout=self.log, stderr=subprocess.STDOUT)
            deadline = time.monotonic()+8
            while not ready.exists():
                if self.process.poll() is not None:
                    raise RuntimeError('Tkinter viewer failed; see viewer_console.txt (or use --viewer off)')
                if time.monotonic() > deadline:
                    raise TimeoutError('Tkinter viewer startup timed out')
                time.sleep(.03)
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try: self.process.wait(timeout=2)
            except subprocess.TimeoutExpired: self.process.kill(); self.process.wait(timeout=2)
        self.log.close()

    def __enter__(self): return self
    def __exit__(self, *args): self.close()


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--participant', default='P1')
    p.add_argument('--trial', default='T1')
    source = p.add_mutually_exclusive_group()
    source.add_argument('--serial-port', help='Default: COM3')
    source.add_argument('--external-broker', action='store_true', help='Attach to existing IMU broker')
    source.add_argument('--simulate-imu', action='store_true', help='Synthetic sensor only; no robot')
    p.add_argument('--baud', type=int, default=230400)
    p.add_argument('--imu-port', type=int, default=7102)
    p.add_argument('--viewer-port', type=int, default=7103)
    p.add_argument('--viewer', choices=['auto', 'external', 'off'], default='auto')
    p.add_argument('--duration', type=float, help='Seconds from acquisition startup; omit for manual stop')
    p.add_argument('--output', default='sessions/record_only')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    for value in (args.participant, args.trial):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,48}', value): p.error('Invalid participant/trial ID')
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        p.error('--duration must be positive and finite')
    if args.baud <= 0: p.error('--baud must be positive')
    if not all(1 <= port <= 65535 for port in (args.imu_port, args.viewer_port)): p.error('Invalid port')
    if not (args.external_broker or args.simulate_imu): args.serial_port = args.serial_port or 'COM3'
    session = (Path(args.output)/(datetime.now().strftime('%Y%m%d_%H%M%S_%f') +
                                f'_{args.participant}_{args.trial}')).resolve()
    metadata = {'schema_version': 1, 'mode': 'record-only', 'participant_id': args.participant,
                'trial_id': args.trial, 'viewer': args.viewer, 'viewer_port': args.viewer_port,
                'created_utc': datetime.now(timezone.utc).isoformat(), 'serial_port': args.serial_port,
                'baud': args.baud, 'synthetic_imu': args.simulate_imu, 'external_broker': args.external_broker,
                'robot_control': 'independent_tablet', 'robot_telemetry_recorded': False,
                'duration_s': args.duration, 'yaw_reference': 'relative_imu_yaw_not_absolute_heading'}
    status, error, recorder = 'stopped', '', None
    print(f'IMU RECORD ONLY — {args.participant}/{args.trial}\nSession: {session}\n'
          'Keep IMU stationary for gyro calibration, then drive Spot with the tablet.\n'
          'Stop recording: viewer button, q + Enter, or Ctrl+C. This does NOT stop the robot.', flush=True)
    try:
        with ExitStack() as stack:
            recorder = stack.enter_context(Recording(session, metadata))
            if args.viewer == 'auto': stack.enter_context(Monitor(session, args))
            if not args.external_broker:
                # OwnedBroker needs these launcher fields; MATLAB output remains disabled.
                from types import SimpleNamespace
                broker_args = SimpleNamespace(**{**vars(args), 'matlab': 'off', 'matlab_port': 7101,
                                                  'duration': args.duration if args.duration is not None else 86400.})
                broker = stack.enter_context(OwnedBroker(broker_args, session))
                broker.wait_ready(args.imu_port)
            stream = stack.enter_context(IMUStream(args.imu_port, MotionConfig(), recorder))
            console = Console()
            start = time.monotonic()
            last_print = 0.
            last_stage = None
            calibrated_generation = None
            recorder.event('recording_start', 'IMU only; tablet owns robot motion')
            while True:
                now = time.monotonic()
                line = console.poll()
                if line is not None and line.lower() in ('q', 'quit', 'stop'): break
                if (session/'recording.stop').exists(): break
                if args.duration is not None and now-start >= args.duration:
                    status = 'completed'; break
                # A bounded unattended recording may have no interactive stdin.
                if console.eof and args.viewer == 'off' and args.duration is None:
                    break
                recorder.check()
                try:
                    snap = stream.get()
                    stage = 'WAITING' if snap is None else 'RECORDING' if snap.features.attitude.valid else 'CALIBRATING'
                except IMUUnavailable:
                    snap = None
                    stage = 'STALE — recording will continue when data returns'
                if stage != last_stage:
                    recorder.event('recording_status', stage)
                    last_stage = stage
                if snap is not None and snap.features.attitude.valid and calibrated_generation != snap.generation:
                    calibrated_generation = snap.generation
                    calibration_sound()
                    recorder.event('calibration_ready', 'Ready for tablet teleoperation')
                if now-last_print >= .5:
                    angles = '' if snap is None else f' pitch={math.degrees(snap.features.filtered_pitch):+.2f}deg'
                    print(f'{stage}{angles} packets={recorder.samples} missing={recorder.missing} elapsed={now-start:.1f}s', flush=True)
                    last_print = now
                time.sleep(.02)
            recorder.event('recording_end', status)
    except KeyboardInterrupt:
        status = 'stopped'
    except Exception as exc:
        status, error = 'failed', str(exc)
        print(f'RECORDING FAILED: {error}', file=sys.stderr, flush=True)
    if session.exists():
        outcome = {'mode': 'record-only', 'status': status, 'error': error,
                   'participant_id': args.participant, 'trial_id': args.trial,
                   'samples': recorder.samples if recorder else 0,
                   'missing_packets': recorder.missing if recorder else 0,
                   'ended_utc': datetime.now(timezone.utc).isoformat(), 'robot_telemetry_recorded': False}
        (session/'outcome.json').write_text(json.dumps(outcome, indent=2), encoding='utf-8')
        print(f'{status.upper()}: {session}', flush=True)
    return 1 if status == 'failed' else 0


if __name__ == '__main__':
    raise SystemExit(main())
