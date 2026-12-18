"""Executable app tests with real broker/TCP/CSV and a kinematic robot double."""
import csv
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def port():
    with socket.socket() as s:
        s.bind(('127.0.0.1',0))
        return s.getsockname()[1]

class RunnerTests(unittest.TestCase):
    def test_csv_route_end_to_end(self):
        with tempfile.TemporaryDirectory() as directory:
            d=Path(directory)
            route=d/'route.csv'
            route.write_text('name,x_m,y_m,yaw_deg,speed_mps,hold_s,timeout_s\nforward,.18,0,0,.1,.1,8\nback,0,0,0,.1,.1,8\n')
            cfg=d/'config.json'
            cfg.write_text(json.dumps({'goal_position_tolerance_m':.03,'neutral_capture_s':.25,'goal_settle_s':.1}))
            p1,p2=port(),port()
            while p2==p1:p2=port()
            with open(d/'console.txt','w') as output:
                child=subprocess.Popen([sys.executable,'-m','spot_imu.run','--experiment-angle',
                    '--simulated-robot','--simulate-imu','--matlab','off','--viewer','off','--prepare-seconds','0','--auto-start','--no-rating-prompt',
                    '--participant','P01','--trial','T01','--angle-deg','30','--duration','20',
                    '--route',str(route),'--config',str(cfg),'--output',str(d/'sessions'),
                    '--imu-port',str(p2),'--matlab-port',str(p1)],cwd=ROOT,stdin=subprocess.PIPE,stdout=output,stderr=output)
                try:code=child.wait(timeout=28)
                finally:
                    if child.poll() is None:child.kill();child.wait()
                    child.stdin.close()
            self.assertEqual(code,0,(d/'console.txt').read_text())
            session=next((d/'sessions').iterdir())
            with open(session/'trial.csv',newline='') as f:trial=next(csv.DictReader(f))
            self.assertEqual(trial['status'],'completed')
            self.assertEqual(trial['condition_angle_deg'],'30.0')
            with open(session/'control.csv',newline='') as f:rows=list(csv.DictReader(f))
            self.assertTrue(any(float(r['odom_x'])>.1 for r in rows))
            self.assertLess(abs(float(rows[-1]['odom_x'])),.04)
            self.assertTrue((session/'broker.stop').exists())
            self.assertTrue((session/'broker_raw.csv').stat().st_size>100)

    def test_adaptive_auto_start_and_stable_angle_record(self):
        with tempfile.TemporaryDirectory() as directory:
            d=Path(directory)
            route=d/'route.csv'
            route.write_text('name,x_m,y_m,yaw_deg,speed_mps,hold_s,timeout_s\nforward,.7,0,0,.1,.1,15\n')
            cfg=d/'config.json'
            cfg.write_text(json.dumps({'goal_position_tolerance_m':.03,'neutral_capture_s':.25,'goal_settle_s':.1,'experiment_goal_gate_m':.1}))
            p1,p2=port(),port()
            while p2==p1:p2=port()
            with open(d/'console.txt','w') as output:
                child=subprocess.Popen([sys.executable,'-m','spot_imu.run','--experiment',
                    '--simulated-robot','--simulate-imu','--matlab','off','--viewer','off',
                    '--prepare-seconds','.1','--no-rating-prompt','--duration','20',
                    '--trajectory',str(route),'--config',str(cfg),'--output',str(d/'sessions'),
                    '--imu-port',str(p2),'--matlab-port',str(p1)],cwd=ROOT,stdin=subprocess.PIPE,stdout=output,stderr=output)
                try:code=child.wait(timeout=28)
                finally:
                    if child.poll() is None:child.kill();child.wait()
                    child.stdin.close()
            self.assertEqual(code,0,(d/'console.txt').read_text())
            session=next((d/'sessions').iterdir())
            summary=json.loads((session/'comfort_summary.json').read_text())
            self.assertGreater(summary['window_count'],0)
            self.assertAlmostEqual(summary['candidate_pitch_mean_deg'],0,delta=.1)
            with open(session/'events.csv') as source:events=[r['event'] for r in csv.DictReader(source)]
            self.assertLess(events.index('calibration_ready'),events.index('trial_start'))
            with open(session/'adaptation.csv') as source:rows=list(csv.DictReader(source))
            self.assertTrue(any(r['state']=='STABLE_WINDOW' for r in rows))
            self.assertTrue(all(.04<=float(r['speed'])<=.1 for r in rows))
            self.assertIn('MATLAB=off',(session/'broker_console.txt').read_text())
            with open(session/'imu.csv') as source:self.assertIn('relative_yaw_rad',next(csv.reader(source)))

    def test_reject_synthetic_imu_for_real_robot(self):
        child=subprocess.run([sys.executable,'-m','spot_imu.run','--freeroam','--hostname','unused',
                              '--simulate-imu','--matlab','off','--viewer','off','--prepare-seconds','0'],cwd=ROOT,capture_output=True,text=True)
        self.assertEqual(child.returncode,2)
        self.assertIn('Synthetic IMU cannot control real robot',child.stderr)

if __name__=='__main__':unittest.main()
