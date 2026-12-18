"""Tkinter CoSpar study launcher; existing runner/viewer own live robot telemetry.

python -m spot_imu.cospar_gui --participant P1 --config configs/experiment.json \
    --route configs/straight_return.csv -- --hostname ROBOT_IP --serial-port COM3
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
from .cospar_study import Study
from .mobility import MotionConfig, read_route


class App:
    def __init__(self, root, args, robot_args):
        self.root, self.args, self.robot_args = root, args, robot_args
        self.study = self.process = None
        self.trial = None
        self.closing = False
        root.title('Spot IMU — CoSpar participant study')
        root.geometry('900x740')
        frame = ttk.Frame(root, padding=16)
        frame.pack(fill='both', expand=True)
        self.frame = frame
        ttk.Label(frame, text='CoSpar: trial → preference → next trial', font=('', 16, 'bold')).pack(anchor='w')
        ttk.Label(frame, text='Live pitch feedback stays in run.py. IMU/control/adaptation CSV recording stays enabled.').pack(anchor='w', pady=6)
        self.participant = tk.StringVar(value=args.participant)
        self.trial_id = tk.StringVar(value=args.trial)
        self.speeds = tk.StringVar()
        self.gains = tk.StringVar()
        cfg = MotionConfig.load(args.config)
        waypoints = read_route(args.route, cfg)
        base_speed = waypoints[0].speed
        # Candidate choices, not new motion limits; all checked against existing config.
        self.speeds.set(', '.join(f'{x:.6g}' for x in sorted(set(
            max(cfg.experiment_min_speed_mps, min(min(cfg.max_forward_mps, cfg.max_reverse_mps), base_speed*f))
            for f in (.8, 1., 1.2)))))
        self.gains.set(', '.join(f'{cfg.experiment_speed_gain_mps_per_rad*f:.6g}' for f in (.8, 1., 1.2)))
        mode = 'simulation' if '--simulated-robot' in robot_args else 'real'
        path = Path(args.study_dir)/mode/args.participant/'cospar_state.json'
        if path.exists():
            saved = json.loads(path.read_text(encoding='utf-8'))
            candidates = saved['protocol']['candidates']
            self.speeds.set(', '.join(str(x) for x in sorted({p[0] for p in candidates})))
            self.gains.set(', '.join(str(x) for x in sorted({p[1] for p in candidates})))
        form = ttk.Frame(frame); form.pack(fill='x', pady=8)
        self.entries = []
        for i, (label, var) in enumerate((('Participant', self.participant), ('Trial ID', self.trial_id),
                                       ('Candidate initial speeds (m/s)', self.speeds),
                                       ('Candidate pitch gains (m/s/rad)', self.gains))):
            ttk.Label(form, text=label).grid(row=i, column=0, sticky='w', pady=3)
            entry = ttk.Entry(form, textvariable=var, width=55)
            entry.grid(row=i, column=1, sticky='ew', padx=10)
            self.entries.append(entry)
        form.columnconfigure(1, weight=1)
        controls = ttk.Frame(frame); controls.pack(fill='x', pady=8)
        self.open_button = ttk.Button(controls, text='Open participant', command=self.open_study)
        self.open_button.pack(side='left')
        self.choose_button = ttk.Button(controls, text='Select next trial', command=self.choose, state='disabled')
        self.choose_button.pack(side='left', padx=5)
        self.start_button = ttk.Button(controls, text='Start selected trial', command=self.start, state='disabled')
        self.start_button.pack(side='left')
        self.stop_button = ttk.Button(controls, text='Stop trial (q)', command=lambda: self.send('q'), state='disabled')
        self.stop_button.pack(side='left', padx=5)
        self.resume_button = ttk.Button(controls, text='Resume paused trial (r)', command=lambda: self.send('r'), state='disabled')
        self.resume_button.pack(side='left')
        self.status = tk.StringVar(value='Review candidate values, then open participant. No robot connects until Start.')
        ttk.Label(frame, textvariable=self.status, wraplength=850, foreground='#24527a').pack(anchor='w', pady=10)
        self.feedback_frame = ttk.LabelFrame(frame, text='After completed trial', padding=10)
        self.feedback_frame.pack(fill='both', expand=True)
        ttk.Label(self.feedback_frame, text='The questionnaire appears after movement and runner cleanup finish.').pack(anchor='w')
        root.protocol('WM_DELETE_WINDOW', self.close)

    def guard(self, fn):
        try: return fn()
        except (Exception, SystemExit) as exc:
            messagebox.showerror('CoSpar', str(exc), parent=self.root)

    def open_study(self):
        def action():
            self.study = Study(self.args.study_dir, self.participant.get(), self.args.config, self.args.route,
                               [float(x.strip()) for x in self.speeds.get().split(',')],
                               [float(x.strip()) for x in self.gains.get().split(',')],
                               simulated='--simulated-robot' in self.robot_args, robot_options=self.robot_args)
            for entry in (self.entries[0], *self.entries[2:]): entry.configure(state='disabled')
            self.open_button.configure(state='disabled')
            pending = self.study.pending
            if pending and pending['status'] == 'running':
                pid = pending.get('pid')
                if pid:
                    try: os.kill(pid, 0)
                    except OSError: pass
                    else:
                        self.study.close(); self.study = None
                        raise RuntimeError('Previous runner PID is still alive. Close this window and finish that runner first.')
                self.study.finish(pending)
            if self.study.pending and self.study.pending['status'] == 'awaiting_feedback':
                self.trial = self.study.pending
                self.show_feedback()
            elif self.study.pending:
                self.trial = self.study.pending
                self.selected()
            else:
                self.ready()
        self.guard(action)

    def ready(self):
        self.choose_button.configure(state='normal')
        self.start_button.configure(state='disabled')
        used = {t['trial_id'] for t in self.study.state['trials']}
        if self.trial_id.get() in used:
            n = 1
            while f'T{n}' in used: n += 1
            self.trial_id.set(f'T{n}')
        count = len(self.study.state['preferences'])
        best = self.study.model.summary()['best_candidate']
        best_p = self.study.state['protocol']['candidates'][best]
        self.status.set(f'{self.participant.get()} — {count} preference observations saved. '
                        + (f'Current model best: speed={best_p[0]:.3g}, gain={best_p[1]:.3g}. ' if count else 'No learned preference yet. ')
                        + 'Select next trial when ready.')

    def choose(self):
        def action():
            self.trial = self.study.prepare(self.trial_id.get())
            self.selected()
        self.guard(action)

    def selected(self):
        self.trial_id.set(self.trial['trial_id'])
        self.choose_button.configure(state='disabled')
        self.start_button.configure(state='normal')
        speed, gain = self.trial['parameters']
        self.status.set(f"{self.trial['trial_id']} selected: initial speed {speed:.3g} m/s; pitch gain {gain:.3g}. "
                        'Acceleration and other control settings come from your existing config. Press Start to run.')

    def start(self):
        def action():
            command = self.study.command(self.trial, self.robot_args)
            env = dict(os.environ)
            if '--simulated-robot' not in self.robot_args:
                from .run import parser
                parsed = parser().parse_args(['--experiment', *self.robot_args])
                if not parsed.username and not env.get('BOSDYN_CLIENT_USERNAME'):
                    username = simpledialog.askstring('Robot authentication', 'Spot username:', parent=self.root)
                    if not username: return
                    env['BOSDYN_CLIENT_USERNAME'] = username
            if '--simulated-robot' not in self.robot_args and not env.get('BOSDYN_CLIENT_PASSWORD'):
                password = simpledialog.askstring('Robot authentication', 'Spot password (not saved):', show='*', parent=self.root)
                if password is None: return
                env['BOSDYN_CLIENT_PASSWORD'] = password
            self.process = subprocess.Popen(command, stdin=subprocess.PIPE, text=True, env=env)
            self.trial['pid'] = self.process.pid
            self.study.mark_running(self.trial)
            self.start_button.configure(state='disabled')
            self.stop_button.configure(state='normal')
            self.resume_button.configure(state='normal')
            for child in self.feedback_frame.winfo_children(): child.destroy()
            self.status.set('Running. Calibration/grip countdown and telemetry appear in the existing terminal/viewer. '
                            'Stop uses the runner’s normal q command. External E-stop remains separate.')
            self.root.after(150, self.poll)
        self.guard(action)

    def send(self, text):
        if self.process and self.process.poll() is None:
            try:
                self.process.stdin.write(text+'\n'); self.process.stdin.flush()
            except (OSError, ValueError): pass

    def poll(self):
        code = self.process.poll()
        if code is None:
            self.root.after(150, self.poll); return
        self.process.stdin.close()
        self.process = None
        self.stop_button.configure(state='disabled')
        self.resume_button.configure(state='disabled')
        try:
            status = self.study.finish(self.trial, code)
            if self.closing:
                self.study.close(); self.root.destroy(); return
            if status == 'awaiting_feedback': self.show_feedback()
            else:
                self.ready()
                messagebox.showinfo('Trial stopped', 'Trial did not complete. Telemetry is retained; no preference is inferred.', parent=self.root)
        except Exception as exc:
            self.status.set('Could not finalize trial; restart to recover recorded outcome.')
            messagebox.showerror('Trial result', str(exc), parent=self.root)

    def show_feedback(self):
        for child in self.feedback_frame.winfo_children(): child.destroy()
        panel = self.feedback_frame
        self.status.set(f"{self.trial['trial_id']} completed; telemetry saved. Feedback is pending and survives restart.")
        self.ratings = {}
        questions = [('speed', 'Speed: 1=too slow, 4=appropriate, 7=too fast'),
                     ('safety', 'I reached my goal safely'), ('comfort', 'I reached my goal comfortably'),
                     ('adaptation', 'The robot adapted to my needs'),
                     ('overreaction', 'The robot sometimes reacted more than necessary')]
        ttk.Label(panel, text='For questions 2–5: 1=strongly disagree, 7=strongly agree.').grid(row=0, column=0, columnspan=8, sticky='w', pady=5)
        for row, (key, label) in enumerate(questions, 1):
            ttk.Label(panel, text=label).grid(row=row, column=0, sticky='w', pady=5)
            var = tk.IntVar(value=0); self.ratings[key] = var
            for value in range(1, 8):
                ttk.Radiobutton(panel, text=str(value), variable=var, value=value).grid(row=row, column=value)
        previous = self.study.previous
        self.preference = tk.StringVar(value='first' if previous is None else '')
        row = 6
        if previous:
            ttk.Label(panel, text=f"Overall preference vs {previous['trial_id']}:").grid(row=row, column=0, sticky='w', pady=8)
            box = ttk.Frame(panel); box.grid(row=row, column=1, columnspan=7, sticky='w')
            for label, value in [('This trial', 'current'), ('Previous', 'previous'), ('No preference', 'none')]:
                ttk.Radiobutton(box, text=label, variable=self.preference, value=value).pack(side='left')
        else:
            ttk.Label(panel, text='First rated trial: no pairwise comparison yet.').grid(row=row, column=0, columnspan=8, sticky='w')
        ttk.Label(panel, text='Optional suggested better setting (untested):').grid(row=7, column=0, sticky='w', pady=8)
        self.suggestions = [None] + [i for i in range(len(self.study.model.x)) if i != self.trial['candidate']]
        labels = ['No suggestion'] + [f'speed={self.study.model.x[i,0]:.3g}, gain={self.study.model.x[i,1]:.3g}' for i in self.suggestions[1:]]
        self.suggestion = ttk.Combobox(panel, values=labels, state='readonly', width=31)
        self.suggestion.current(0); self.suggestion.grid(row=7, column=1, columnspan=7)
        buttons = ttk.Frame(panel); buttons.grid(row=8, column=0, columnspan=8, sticky='w', pady=15)
        ttk.Button(buttons, text='Save feedback and update model', command=self.save_feedback).pack(side='left')
        ttk.Button(buttons, text='Skip feedback (do not learn)', command=self.skip).pack(side='left', padx=12)

    def save_feedback(self):
        def action():
            self.study.feedback({k: v.get() for k, v in self.ratings.items()}, self.preference.get(),
                                self.suggestions[self.suggestion.current()])
            for child in self.feedback_frame.winfo_children(): child.destroy()
            ttk.Label(self.feedback_frame, text='Feedback saved. Select the next trial above.').pack(anchor='w')
            self.ready()
        self.guard(action)

    def skip(self):
        def action():
            self.study.skip_feedback()
            for child in self.feedback_frame.winfo_children(): child.destroy()
            self.ready()
        self.guard(action)

    def close(self):
        if self.process and self.process.poll() is None:
            self.closing = True
            self.send('q')
            self.status.set('Waiting for runner to stop and finish telemetry writes before closing…')
            return
        if self.study: self.study.close()
        self.root.destroy()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    split = argv.index('--') if '--' in argv else len(argv)
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--participant', required=True)
    p.add_argument('--trial', default='T1')
    p.add_argument('--config', required=True)
    p.add_argument('--route', '--trajectory', required=True, dest='route')
    p.add_argument('--study-dir', default='sessions/cospar')
    args = p.parse_args(argv[:split])
    robot_args = argv[split+1:]
    from .run import parser
    try:
        runner_parser = parser()
        runner_parser.allow_abbrev = False
        parsed = runner_parser.parse_args(['--experiment', *robot_args])
        owned = ('--participant', '--trial', '--config', '--route', '--trajectory', '--output',
                 '--rating', '--no-rating-prompt', '--freeroam', '--experiment', '--experiment-angle')
        if any(a.split('=')[0] in owned for a in robot_args):
            p.error('After -- only pass robot/IMU/viewer options; participant/config/route belong before --')
        if parsed.simulate_imu and not parsed.simulated_robot:
            p.error('Synthetic IMU requires --simulated-robot')
        if parsed.manual_start:
            p.error('Use automatic calibration/countdown startup; --manual-start is not supported by this GUI')
        if not parsed.simulated_robot and not parsed.hostname:
            p.error('After -- provide --hostname ROBOT_IP, or --simulated-robot')
        root = tk.Tk()
        App(root, args, robot_args)
        root.mainloop()
    except (ValueError, OSError) as exc:
        p.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
