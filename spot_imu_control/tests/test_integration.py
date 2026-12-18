"""Real subprocesses + local TCP, no robot or serial hardware required."""
import csv
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1',0))
        return s.getsockname()[1]

def connect_when_ready(port):
    end = time.monotonic()+5
    while time.monotonic() < end:
        try: return socket.create_connection(('127.0.0.1',port),timeout=.2)
        except OSError: time.sleep(.02)
    raise TimeoutError('Broker never bound port')

class IntegrationTests(unittest.TestCase):
    def test_fanout_processing_and_disconnect(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            p1,p2 = free_port(),free_port()
            while p2 == p1: p2 = free_port()
            with open(root/'broker.txt','w') as bo, open(root/'controller.txt','w') as co:
                broker = subprocess.Popen([sys.executable,'-m','spot_imu.broker','--simulate','--seconds','30',
                    '--matlab-port',str(p1),'--controller-port',str(p2),'--log',str(root/'raw.csv')],cwd=ROOT,stdout=bo,stderr=bo)
                controller = None
                slow = None
                try:
                    slow = connect_when_ready(p1)
                    controller = subprocess.Popen([sys.executable,'-m','spot_imu.controller','--port',str(p2),
                        '--log',str(root/'features.csv')],cwd=ROOT,stdout=co,stderr=co)
                    deadline = time.monotonic()+13
                    active = False
                    while time.monotonic() < deadline:
                        time.sleep(.2)
                        output = (root/'controller.txt').read_text()
                        if 'ACTIVE seq=' in output:
                            active = True
                            break
                        if controller.poll() is not None: self.fail(output)
                    self.assertTrue(active,(root/'controller.txt').read_text())
                    slow.settimeout(1)
                    self.assertEqual(len(slow.recv(4096).split(b'\n')[0].split(b',')),11)
                    broker.terminate()
                    broker.wait(timeout=3)
                    self.assertEqual(controller.wait(timeout=3),1)
                    output = (root/'controller.txt').read_text()
                    self.assertIn('CONTROLLER STOPPED',output)
                    with open(root/'features.csv',newline='') as f: rows = list(csv.DictReader(f))
                    self.assertTrue(any(r['kind']=='control' and r['active']=='1' for r in rows))
                    self.assertGreater(sum(r['kind']=='sample' for r in rows),400)
                finally:
                    if slow: slow.close()
                    for child in (controller,broker):
                        if child and child.poll() is None:
                            child.terminate()
                            child.wait(timeout=3)

if __name__ == '__main__': unittest.main()
