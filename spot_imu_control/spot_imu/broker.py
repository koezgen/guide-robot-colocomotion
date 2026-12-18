import argparse
import csv
import math
import sys
import time
from pathlib import Path
from contextlib import ExitStack
from datetime import datetime
from .contracts import RawSample, RAW_COLUMNS
from .transport import AsyncCSV, Fanout, LineFramer

def synthetic_line(n,hz=100.,stationary_s=7.):
    t = n/hz
    angle = 0. if t < stationary_s else .2*(1-math.cos(2*(t-stationary_s)))
    rate = 0. if t < stationary_s else .4*math.sin(2*(t-stationary_s))
    v = [n%(2**32),round(t*1e6)%(2**32),round(t*1e6)%(2**32),
         round(-16384*math.sin(angle)),0,round(16384*math.cos(angle)),
         0,round(math.degrees(rate)*131),0,0,0]
    return ','.join(map(str,v))

def simulated(seconds,stationary_s=7.):
    # First client may connect after broker launch. Calibration remains 5 seconds.
    time.sleep(2)
    deadline = time.monotonic()
    for n in range(round(seconds*100)):
        time.sleep(max(0.,deadline-time.monotonic()))
        yield synthetic_line(n,stationary_s=stationary_s)
        deadline += .01

def replay(path):
    time.sleep(2)
    with open(path,newline='',encoding='utf-8-sig') as f:
        previous = None
        deadline = time.monotonic()
        for row in csv.DictReader(f):
            stamp = int(row['sample_us'])
            if previous is not None:
                deadline += min((stamp-previous)%(2**32)/1e6,.1)
                time.sleep(max(0.,deadline-time.monotonic()))
            previous = stamp
            yield ','.join(row[c] for c in RAW_COLUMNS)

def serial_lines(port,baud):
    import serial
    framer = LineFramer(1024)
    with serial.Serial(port,baudrate=baud,timeout=.02) as ser:
        ser.reset_input_buffer()
        while True:
            data = ser.read(min(max(ser.in_waiting,1),4096))
            if not data:
                yield None
                continue
            try: lines = framer.feed(data)
            except ValueError:
                # Fail instead of accepting a truncated tail as a new sample.
                raise RuntimeError('Oversized serial line: check firmware/baud') from None
            for line in lines:
                try: yield line.decode('ascii')
                except UnicodeDecodeError: yield ''

def main():
    p = argparse.ArgumentParser(description='Single COM owner -> MATLAB + Python')
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--port',help='e.g. COM5')
    source.add_argument('--simulate',action='store_true')
    source.add_argument('--replay',help='Receiver/MATLAB/broker raw CSV with header')
    p.add_argument('--baud',type=int,default=230400)
    p.add_argument('--seconds',type=float,default=60.)
    p.add_argument('--stationary-seconds',type=float,default=7.)
    p.add_argument('--stop-file',help='Optional graceful shutdown marker')
    p.add_argument('--matlab-port',type=int,default=7101)
    p.add_argument('--no-matlab',action='store_true',help='Do not open MATLAB fanout port')
    p.add_argument('--controller-port',type=int,default=7102)
    p.add_argument('--log',default='logs/raw_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    args = p.parse_args()
    lines = simulated(args.seconds,args.stationary_seconds) if args.simulate else replay(args.replay) if args.replay else serial_lines(args.port,args.baud)
    good = bad = 0
    try:
        with ExitStack() as stack:
            logger = stack.enter_context(AsyncCSV(args.log,['broker_monotonic_us',*RAW_COLUMNS]))
            viewer = None if args.no_matlab else stack.enter_context(Fanout(args.matlab_port))
            controller = stack.enter_context(Fanout(args.controller_port))
            print(f'Broker ready: MATLAB={args.matlab_port if viewer else "off"}, controller={args.controller_port}; baud={args.baud}',flush=True)
            last_status = time.monotonic()
            for line in lines:
                if args.stop_file and Path(args.stop_file).exists(): break
                logger.check()
                if line is None: continue
                try: RawSample.parse(line)
                except ValueError:
                    bad += 1
                    continue
                stamp = time.monotonic_ns()//1000
                line = line.strip()
                logger.write([stamp,*line.split(',')])
                if viewer: viewer.publish((line+'\n').encode('ascii'))
                controller.publish((f'IMU1,{stamp},'+line+'\n').encode('ascii'))
                good += 1
                if time.monotonic()-last_status > 2:
                    print(f'valid={good} rejected={bad}',flush=True)
                    last_status = time.monotonic()
    except KeyboardInterrupt: pass
    except Exception as exc:
        print(f'BROKER ERROR: {exc}',file=sys.stderr)
        return 1
    finally:
        close = getattr(lines,'close',None)
        if close: close()
    print(f'Broker closed: valid={good}, rejected={bad}',flush=True)
    return 0

if __name__ == '__main__': raise SystemExit(main())
