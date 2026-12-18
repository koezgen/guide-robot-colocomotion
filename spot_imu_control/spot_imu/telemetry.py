"""Best-effort loopback telemetry. Display failures never block robot control."""
import json
import socket
import subprocess
import sys
import time
from pathlib import Path

class Telemetry:
    def __init__(self,port):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.address=('127.0.0.1',port)
        self.last_imu=0.
    def send(self,kind,**data):
        now=time.monotonic()
        if kind=='imu':
            if now-self.last_imu<1/60: return
            self.last_imu=now
        try:
            payload=json.dumps({'kind':kind,'t':now,**data},allow_nan=False).encode()
            self.sock.sendto(payload,self.address)
        except (OSError,ValueError): pass
    def close(self): self.sock.close()

class OwnedViewer:
    def __init__(self,session,port):
        self.log=open(session/'viewer_console.txt','w',encoding='utf-8')
        self.ready=session/'viewer.ready'
        try:
            self.process=subprocess.Popen([sys.executable,'-m','spot_imu.viewer','--port',str(port),
                '--ready-file',str(self.ready)],stdout=self.log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+8
            while not self.ready.exists():
                if self.process.poll() is not None: raise RuntimeError('Viewer could not start; see viewer_console.txt or use --viewer off')
                if time.monotonic()>deadline: raise TimeoutError('Viewer startup timed out')
                time.sleep(.03)
        except BaseException:
            self.close()
            raise
    def close(self):
        if hasattr(self,'process') and self.process.poll() is None:
            self.process.terminate()
            try: self.process.wait(timeout=2)
            except subprocess.TimeoutExpired: self.process.kill();self.process.wait(timeout=2)
        self.log.close()
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
