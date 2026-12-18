"""Actual pyserial backend through a Linux pseudo-terminal, not a physical UART."""
import os
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
try:
    import serial
    import pty
    SUPPORTED=os.name=='posix'
except ImportError:SUPPORTED=False
ROOT=Path(__file__).resolve().parents[1]

def port():
    with socket.socket() as s:
        s.bind(('127.0.0.1',0))
        return s.getsockname()[1]

@unittest.skipUnless(SUPPORTED,'Requires pyserial and POSIX pty')
class SerialTests(unittest.TestCase):
    def test_fragmented_uart_and_graceful_shutdown(self):
        master,slave=pty.openpty()
        with tempfile.TemporaryDirectory() as directory:
            d=Path(directory)
            p1,p2=port(),port()
            while p2==p1:p2=port()
            with open(d/'console.txt','w') as out:
                child=subprocess.Popen([sys.executable,'-m','spot_imu.broker','--port',os.ttyname(slave),
                    '--matlab-port',str(p1),'--controller-port',str(p2),'--log',str(d/'raw.csv'),
                    '--stop-file',str(d/'stop')],cwd=ROOT,stdout=out,stderr=out)
                sock=None
                try:
                    deadline=time.monotonic()+5
                    while time.monotonic()<deadline:
                        try:sock=socket.create_connection(('127.0.0.1',p2),timeout=.1);break
                        except OSError:time.sleep(.03)
                    self.assertIsNotNone(sock,(d/'console.txt').read_text())
                    time.sleep(.1)
                    os.write(master,b'0,0,0,0,0,16')
                    time.sleep(.03) # Fragment spans serial timeout.
                    os.write(master,b'384,0,0,0,0,0\n')
                    sock.settimeout(2)
                    received=b''
                    while b'\n' not in received:received+=sock.recv(4096)
                    self.assertTrue(received.startswith(b'IMU1,'))
                    self.assertIn(b',0,0,0,0,0,16384,0,0,0,0,0\n',received)
                    (d/'stop').touch()
                    self.assertEqual(child.wait(timeout=3),0)
                    self.assertIn('16384',(d/'raw.csv').read_text())
                finally:
                    if sock:sock.close()
                    if child.poll() is None:child.kill();child.wait()
        os.close(master);os.close(slave)
if __name__=='__main__':unittest.main()
