import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def find_matlab(explicit=None):
    if explicit:
        found = shutil.which(explicit)
        if found: return found
        if Path(explicit).is_file(): return str(Path(explicit).resolve())
        raise FileNotFoundError(f'MATLAB executable not found: {explicit}')
    found = shutil.which('matlab')
    if found: return found
    if sys.platform == 'win32':
        for base in (os.getenv('ProgramFiles','C:/Program Files'),os.getenv('ProgramFiles(x86)','C:/Program Files (x86)')):
            matches = sorted(Path(base,'MATLAB').glob('R*/bin/matlab.exe'),reverse=True)
            if matches: return str(matches[0])
    if sys.platform == 'darwin':
        matches = sorted(Path('/Applications').glob('MATLAB_R*.app/bin/matlab'),reverse=True)
        if matches: return str(matches[0])
    raise FileNotFoundError('MATLAB not found. Pass --matlab-exe full/path/to/matlab or --matlab external.')

def mq(path): return "'"+str(path).replace('\\','/').replace("'","''")+"'"

class MatlabViewer:
    def __init__(self,session,port,exe=None):
        self.ready = session/'matlab.ready'
        self.stop = session/'matlab.stop'
        self.error = session/'matlab.error.txt'
        self.log = open(session/'matlab_console.txt','w',encoding='utf-8')
        expression = (f"addpath({mq(ROOT/'matlab')}); try; live_imu('127.0.0.1',{port},"
                      f"{mq(session/'matlab')},{mq(self.ready)},{mq(self.stop)}); "
                      f"catch err; fid=fopen({mq(self.error)},'w'); fprintf(fid,'%s',getReport(err)); fclose(fid); end;")
        try:
            self.process = subprocess.Popen([find_matlab(exe),'-desktop','-r',expression],stdout=self.log,stderr=subprocess.STDOUT)
        except BaseException:
            self.log.close()
            raise
    def wait_ready(self,pump,timeout=180):
        deadline = time.monotonic()+timeout
        while not self.ready.exists():
            if self.error.exists(): raise RuntimeError(self.error.read_text(errors='replace'))
            # On Windows launcher process may exit before the desktop process; marker is authoritative.
            if time.monotonic()>deadline: raise TimeoutError('MATLAB viewer not ready; see matlab_console.txt')
            pump()
            time.sleep(.05)
    def close(self):
        self.stop.touch()
        self.log.close()
        # Leave MATLAB desktop open. Viewer notices stop file and saves its session.
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
