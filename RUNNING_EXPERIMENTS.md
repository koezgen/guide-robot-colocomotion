# Running the experiments

A trial uses **four terminals at once**. Open them as a 2×2 split in Windows Terminal: `Alt+Shift+=` splits side by side and `Alt+Shift+-` splits top and bottom.

```
┌──────────────────────────────┬──────────────────────────────┐
│ 1. E-STOP  (estop_nogui.py)  │ 2. IMU MONITOR (spot_imu.tui)│
│    start FIRST, never close  │    live pitch / speed / stage│
├──────────────────────────────┼──────────────────────────────┤
│ 3. EXPERIMENT (spot_imu.run) │ 4. TELEOP  (wasd.py)         │
│    runs one trial            │    drive Spot back to start  │
└──────────────────────────────┴──────────────────────────────┘
```

Defaults used below: robot `192.168.80.3`, IMU receiver on `COM5`. Change these for your setup.

---

## 0. One-time setup

### 0.1 Python environment

Python 3.13 (tested with 3.13.9 from Miniconda). From the repo root:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

`requirements.txt` (pinned from the environment the trials were run with):

```text
bosdyn-api==5.2.0
bosdyn-choreography-client==5.2.0
bosdyn-client==5.2.0
bosdyn-core==5.2.0
bosdyn-mission==5.2.0
bosdyn-orbit==5.2.0
certifi==2026.7.22
charset-normalizer==3.5.2
Deprecated==1.2.18
grpcio==1.84.0
idna==3.20
linkify-it-py==2.2.0
markdown-it-py==4.2.0
mdit-py-plugins==0.6.1
mdurl==0.1.2
numpy==2.5.3
packaging==26.3
pillow==12.3.0
platformdirs==4.13.0
protobuf==7.36.2
Pygments==2.21.0
PyJWT==2.15.1
pynmea2==1.19.0
PyQt6==6.11.0
PyQt6-Qt6==6.11.2
PyQt6_sip==13.13.0
pyserial==3.5
QtPy==2.4.3
requests==2.34.2
rich==15.0.0
textual==8.2.8
typing_extensions==4.16.0
urllib3==2.8.0
windows-curses==2.4.2; sys_platform == "win32"
wrapt==1.17.3
```

The Boston Dynamics **Python packages** (`bosdyn-*`) install from PyPI above. The **SDK repository** is not part of this repo. You need it only for two example scripts: the E-stop and WASD teleop (see 0.2).

### 0.2 Spot SDK example scripts (E-stop + teleop)

```powershell
# anywhere outside this repo
git clone --branch v5.2.0 --depth 1 https://github.com/boston-dynamics/spot-sdk.git
```

**One local edit is needed for the split-pane layout.** In `spot-sdk/python/examples/wasd/wasd.py`, comment out both calls to `stdscr.resize(26, 140)`: one in the curses setup, one at the top of `_drive_draw`. Change each to `# stdscr.resize(26, 140)`. Without this, WASD tries to resize the console and breaks inside a split pane.

The scripts used are:

| Script | Path in spot-sdk |
|---|---|
| E-stop | `python/examples/estop/estop_nogui.py` |
| Teleop | `python/examples/wasd/wasd.py` |

Both run in the same `.venv` (it already has `PyQt6`, `QtPy`, `windows-curses`, `Pillow`).

### 0.3 Robot credentials

Each Spot script reads these, or prompts for them:

```powershell
$env:BOSDYN_CLIENT_USERNAME = "<spot user>"
$env:BOSDYN_CLIENT_PASSWORD = "<spot password>"   # or leave unset and type it at the prompt
```

Set them in **every** pane that talks to the robot (1, 3, 4), or set them once in your PowerShell profile.

### 0.4 Hardware

- The handle IMU capsule (`hardware/handle_imu_capsule/`) is mounted on the handle, and its transmitter is powered.
- The nRF24 receiver (Arduino Nano, `firmware/imu_nrf24_rx_stream/`) is plugged in over USB. Check its COM port in Device Manager (it was `COM5`). Serial runs at 230400 baud.
- The laptop is on Spot's network, and `192.168.80.3` answers ping.

---

## 1. Every pane: activate the venv

```powershell
cd <path-to-this-repo>
.\.venv\Scripts\Activate.ps1
```

---

## 2. Start order

### Pane 1 — E-stop (start first, keep running the whole session)

```powershell
cd <spot-sdk>\python\examples\estop
python estop_nogui.py 192.168.80.3
```

Keys: `SPACE` = trigger E-stop · `r` = release · `s` = settle then cut · `q` = quit.
Press `r` to release before powering on. **Spot cannot run while no E-stop endpoint is active.** If this pane dies, the robot stops. Leave it up the whole time.

### Pane 2 — IMU monitor

```powershell
cd spot_imu_control
python -m spot_imu.tui
```

A Textual terminal dashboard that listens on UDP `7103`. It shows the trial stage (GRIP / READY / MOVING / PAUSED), pitch, chosen and actual speed, and data health. It never opens the serial port or the Spot SDK, so closing it does not stop the robot.

### Pane 3 — Experiment runner

```powershell
cd spot_imu_control
python -m spot_imu.run --experiment `
  --hostname 192.168.80.3 --serial-port COM5 `
  --trajectory configs/forward_8.csv `
  --config configs/experiment.json `
  --participant P01 --trial T01 --viewer external `
  --prepare-seconds 8 --pitch-sign -1 --power-on
```

- `--viewer external` sends live telemetry to the monitor in pane 2 instead of opening a Tk window.
- `--pitch-sign -1` matches how the capsule was mounted for the trials (raising the bar *decreases* measured pitch). Check this physically before the robot moves.
- `--power-on` lets the runner power on and stand Spot if the motors are off.
- Change `--participant` / `--trial` for each run. The U-turn route is `--trajectory configs/forward_5_uturn_3_forward_8.csv --config configs/experiment_uturn.json`.

What happens: broker starts → Spot connects, takes the lease and stands → keep the handle still for calibration (two tones) → participant grips the bar for `--prepare-seconds` → neutral pitch is captured → the route starts automatically.

During the trial: `q` + Enter or `Ctrl+C` stops. If IMU data drops, the trial goes to **PAUSED**, and `r` + Enter resumes once data is healthy again. A 1–7 comfort rating is asked at the end.

Each session is written to `spot_imu_control/sessions/<timestamp>_<participant>_<trial>/`. That includes `imu.csv`, `control.csv`, `adaptation.csv`, `stable_windows.csv`, `events.csv` and `trial.csv`.

### Pane 4 — Teleop back to the start position

```powershell
cd <spot-sdk>\python\examples\wasd
python wasd.py 192.168.80.3
```

Keys: `w/s` forward/back · `a/d` strafe · `q/e` turn · `f` stand · `v` sit · `p` power · `l` toggle lease · `Tab` quit.

> **Lease rule:** the experiment runner must *acquire* the lease (`must_acquire=True`). WASD and the runner cannot both hold it.
> Use WASD **only after** the trial has ended. Then **press `Tab` (quit) or `l` (release lease) before starting the next trial in pane 3.**

---

## 3. Trial loop

1. Pane 1 running, E-stop released.
2. Pane 2 open.
3. Pane 3: run the trial with a new `--trial` ID → enter the rating.
4. Pane 4: drive Spot back to the start mark → `Tab` to quit WASD.
5. Repeat from 3.

---

## 4. Without the robot (dry run)

```powershell
cd spot_imu_control
python -m spot_imu.run --experiment --simulated-robot --simulate-imu `
  --trajectory configs/straight_return.csv --prepare-seconds 2 --no-rating-prompt
```

Unit tests: `python -m unittest discover -s tests -v`
Known state (2026-12-17): 52 tests, 6 fail in `test_experiment`, `test_mobility` and `test_packet_recovery`. They fail the same way in the original `spot_env`, so the failures predate this repo.

Check a recorded session: `python tools/check_session.py sessions/<SESSION>/imu.csv`

---

## 5. Optional — IMU only, no robot

```powershell
cd spot_imu_control
python -m spot_imu.record_only --serial-port COM5 --participant P1 --trial T1
```
