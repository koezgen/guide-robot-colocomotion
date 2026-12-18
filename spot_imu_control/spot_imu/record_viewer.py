"""Read-only Tkinter IMU plots for tablet-teleoperated sessions. No robot API."""
import argparse
from pathlib import Path
import time
from .viewer import Inbox, Viewer


class RecordViewer(Viewer):
    def __init__(self, root, inbox, participant, trial, stop_file):
        self.participant, self.trial, self.stop_file = participant, trial, Path(stop_file)
        super().__init__(root, inbox)
        root.title(f'IMU recording — {participant} / {trial}')
        self.footer.config(text='IMU recording only | Robot driven by tablet | Closing this monitor keeps recording')
        import tkinter as tk
        tk.Button(root, text='Stop recording and save', command=self.stop).pack(pady=(0, 10))

    def stop(self):
        self.stop_file.touch()
        self.instruction.config(text='Finishing recording and saving files…')

    def tick(self):
        now = time.monotonic()
        latest, samples = self.inbox.snapshot()
        imu = latest.get('imu', {})
        stale = not imu or now-imu.get('t', 0) > .3
        calibrated = imu.get('calibrated', False)
        self.banner.config(text=f'{self.participant} / {self.trial} — ' + (
            'Waiting for IMU data' if stale else 'RECORDING' if calibrated else 'RECORDING — gyro calibration'),
            fg='#ffb77b' if stale else '#75e2c0')
        if not self.stop_file.exists():
            self.instruction.config(text='Keep sensor stationary until gyro calibration completes.' if not calibrated
                                    else 'Drive Spot with the tablet. IMU data is being recorded.')
        self.frames += 1
        if now-self.last_fps >= 1:
            self.fps = self.frames/(now-self.last_fps)
            self.frames = 0
            self.last_fps = now
        self.metrics.config(text=(
            f"Pitch {imu.get('pitch_deg', 0):7.2f}°   Roll {imu.get('roll_deg', 0):7.2f}°   Relative yaw {imu.get('yaw_deg', 0):7.2f}°\n"
            f"Gyro xyz {[round(v, 1) for v in imu.get('gyro_deg_s', [0,0,0])]} °/s   Lag {imu.get('lag_ms', 0):.1f} ms\n"
            f"Gyro {'READY' if calibrated else 'WAIT'}   Clock {'READY' if imu.get('clock_ready') else 'WAIT'}   "
            f"Data age {max(0, now-imu.get('broker_s', now))*1000:.0f} ms   Display {self.fps:.0f} FPS\n"
            'Robot speed/pose: not measured in IMU-only mode'))
        self.draw(samples)
        self.root.after(16, self.tick)


def main():
    import tkinter as tk
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--participant', required=True)
    p.add_argument('--trial', required=True)
    p.add_argument('--stop-file', required=True)
    p.add_argument('--ready-file', required=True)
    args = p.parse_args()
    inbox = Inbox(args.port)
    try:
        root = tk.Tk()
        RecordViewer(root, inbox, args.participant, args.trial, args.stop_file)
        Path(args.ready_file).touch()
        root.mainloop()
    finally:
        inbox.close()


if __name__ == '__main__':
    main()
