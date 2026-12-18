"""Independent Tkinter monitor: bounded UDP history, 60 Hz target rendering.
No robot credentials or motion-control capability. Close it without stopping logging.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import socket
import threading
import time

LABELS={'COLLECTING':'Collecting pitch trend', 'SPEED_UP':'Bar rising — increasing speed',
        'SLOW_DOWN':'Bar falling — reducing speed', 'HOLD_SPEED':'Small pitch trend — holding speed',
        'SPEED_LIMIT':'Speed limit reached', 'STABILIZING':'Low sway — measuring stable angle',
        'STABLE_WINDOW':'Stable angle window recorded', 'ROUTE_TRANSITION':'Turn / goal approach — holding selected speed'}

class Inbox:
    def __init__(self,port):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',port));self.sock.settimeout(.2)
        self.lock=threading.Lock();self.latest={};self.samples=deque(maxlen=720)
        self.done=threading.Event()
        self.thread=threading.Thread(target=self.receive,daemon=True);self.thread.start()
    def receive(self):
        while not self.done.is_set():
            try: payload,_=self.sock.recvfrom(16384)
            except socket.timeout: continue
            except OSError: break
            try:
                d=json.loads(payload);kind=d['kind']
                if kind not in ('imu','control','event','adaptive'): continue
                with self.lock:
                    self.latest[kind]=d
                    if kind=='imu': self.samples.append(d)
            except (ValueError,KeyError,TypeError): continue
    def snapshot(self):
        with self.lock: return dict(self.latest),list(self.samples)
    def close(self): self.done.set();self.sock.close();self.thread.join(timeout=.4)

class Viewer:
    def __init__(self,root,inbox):
        import tkinter as tk
        self.root,self.inbox=root,inbox
        root.title('Spot — live experiment');root.geometry('1100x760');root.configure(bg='#101827')
        self.banner=tk.Label(root,text='Waiting for telemetry',font=('Arial',23,'bold'),fg='#75e2c0',bg='#101827',wraplength=1050)
        self.banner.pack(pady=(18,5))
        self.instruction=tk.Label(root,text='Keep IMU stationary for gyro calibration.',font=('Arial',14),fg='white',bg='#101827')
        self.instruction.pack()
        self.metrics=tk.Label(root,text='',font=('Consolas',13),fg='#d2def3',bg='#101827');self.metrics.pack(pady=10)
        self.canvas=tk.Canvas(root,bg='#182235',highlightthickness=0);self.canvas.pack(fill='both',expand=True,padx=20)
        self.footer=tk.Label(root,text='Read-only monitor | q + Enter in controller stops | External E-stop remains independent',fg='#a8b8cf',bg='#101827',font=('Arial',11));self.footer.pack(pady=10)
        self.event_t=-1.;self.stage='calibrating';self.frames=0;self.fps=0.;self.last_fps=time.monotonic()
        self.tick()
    def tick(self):
        now=time.monotonic();latest,samples=self.inbox.snapshot()
        imu=latest.get('imu',{});adapt=latest.get('adaptive',{});ctl=latest.get('control',{});evt=latest.get('event',{})
        if evt.get('t',-1)>self.event_t:
            self.event_t=evt['t'];name=evt.get('name')
            if name=='calibration_ready': self.stage='grip';self.instruction.config(text='Calibration complete. Hold the bar and get ready.')
            elif name=='prepare_countdown': self.stage='grip';self.instruction.config(text=evt.get('detail',''))
            elif name=='waiting_start': self.stage='ready';self.instruction.config(text='Hold the bar. Press Enter in the controller to start.')
            elif name=='trial_start': self.stage='moving';self.instruction.config(text='Walk with the robot; keep a natural grip.')
            elif name=='imu_pause': self.stage='paused';self.instruction.config(text='Paused. After healthy data returns: r + Enter in controller.')
            elif name=='imu_resume': self.stage='moving'
            elif name=='trial_end': self.stage='ended';self.instruction.config(text='Movement finished.')
        stale=not imu or now-imu.get('t',0)>.3
        state=adapt.get('state','COLLECTING')
        title=('Telemetry stale / disconnected' if stale else 'PAUSED — robot stopped' if self.stage=='paused'
               else LABELS.get(state,state) if self.stage=='moving' else 'Hold the bar — preparing trajectory' if self.stage=='grip'
               else 'Experiment finished' if self.stage=='ended' else 'Ready' if self.stage=='ready'
               else 'Calibrating gyro — keep sensor stationary')
        self.banner.config(text=title,fg='#ffb77b' if stale or self.stage=='paused' else '#75e2c0')
        self.frames+=1
        if now-self.last_fps>=1: self.fps=self.frames/(now-self.last_fps);self.frames=0;self.last_fps=now
        self.metrics.config(text=(f"Pitch {imu.get('pitch_deg',0):7.2f}°   Roll {imu.get('roll_deg',0):7.2f}°   Relative yaw {imu.get('yaw_deg',0):7.2f}°\n"
            f"Speed limit {adapt.get('speed',0):.3f} m/s   Actual {ctl.get('actual_speed',0):.3f} m/s   Trend {adapt.get('slope_deg_s',0):+.2f}°/s   Sway {adapt.get('sway_deg',0):.2f}°\n"
            f"Gyro xyz {[round(v,1) for v in imu.get('gyro_deg_s',[0,0,0])]} °/s   Lag {imu.get('lag_ms',0):.1f} ms\n"
            f"Gyro {'READY' if imu.get('calibrated') else 'WAIT'}   Clock {'READY' if imu.get('clock_ready') else 'WAIT'}   Data age {max(0,now-imu.get('broker_s',now))*1000:.0f} ms   Display {self.fps:.0f} FPS"))
        self.draw(samples)
        self.root.after(16,self.tick)
    def draw(self,samples):
        c=self.canvas;c.delete('all');w,h=c.winfo_width(),c.winfo_height()
        if w<20 or h<20:return
        end=samples[-1]['t'] if samples else time.monotonic();begin=end-10
        rows=[p for p in samples if p['t']>=begin]
        for k,(key,color,title) in enumerate((('pitch_deg','#75e2c0','Pitch'),('roll_deg','#82adff','Roll'),('yaw_deg','#ffc77e','Relative yaw (wraps at ±180°)'))):
            top=k*h/3+24;bottom=(k+1)*h/3-18;left=65;right=w-15
            vals=[p[key] for p in rows];lo=min(vals,default=-1);hi=max(vals,default=1)
            mid=(lo+hi)/2;half=max(2,(hi-lo)*.6);lo,hi=mid-half,mid+half
            c.create_text(10,top-12,text=title,fill=color,anchor='w',font=('Arial',11,'bold'))
            for frac in (0,.5,1):
                y=bottom-frac*(bottom-top);value=lo+frac*(hi-lo)
                c.create_line(left,y,right,y,fill='#2c3d58');c.create_text(left-7,y,text=f'{value:.1f}°',fill='#a8b8cf',anchor='e')
            coords=[]
            for p in rows: coords.extend((left+(p['t']-begin)/10*(right-left),bottom-(p[key]-lo)/(hi-lo)*(bottom-top)))
            if len(coords)>=4:c.create_line(*coords,fill=color,width=2)

def main():
    import tkinter as tk
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=7103);p.add_argument('--ready-file')
    a=p.parse_args();inbox=Inbox(a.port)
    try:
        root=tk.Tk();Viewer(root,inbox)
        if a.ready_file:Path(a.ready_file).write_text('ready',encoding='utf-8')
        root.mainloop()
    finally:inbox.close()
if __name__=='__main__':main()
