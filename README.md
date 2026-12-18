# Spot guide robot: IMU handle and speed adaptation (M.Sc. thesis)

M.Sc. thesis project, GOLD Lab, Tufts University (advisor: Reuth Mirsky).
A Boston Dynamics Spot guides blind and low-vision walkers through a rigid handle. An IMU capsule on the handle streams orientation, and Spot adapts its walking speed to the walker's handle pitch. The longer-term goal is a preference-learning model (CoSpar) for human–robot co-locomotion.

![Replay of a recorded trial in the MuJoCo twin: handle angle from the IMU drives the speed limit](docs/replay.gif)

*A real trial (2026-10-11) replayed in the MuJoCo twin. Spot's pose comes from odometry and the handle angle from the IMU; below are the synced handle elevation and speed. Made with `spot-twin/replay_trial.py`.*

**To run a trial, see [RUNNING_EXPERIMENTS.md](RUNNING_EXPERIMENTS.md)** (4-pane terminal: E-stop · IMU monitor · experiment · teleop).

## Layout

| Path | What it is |
|---|---|
| `spot_imu_control/` | Main Python package `spot_imu` (v0.3.0): serial broker, complementary filter, pitch-rate speed adaptation (`experiment.py`), Spot backend, experiment runner, Textual monitor, CoSpar preference learning (`cospar.py`, `cospar_study.py`), configs/routes, tests. |
| `spot_imu_control/sessions/` | Trial recordings (local only, git-ignored, see below). |
| `spot-twin/` | MuJoCo digital twin of Spot with the handle (`spot_handle.py`, `walk.py`, generated handle models). Deps in `spot-twin/requirements-twin.txt` (Python 3.11, separate env). Spot meshes in `spot-twin/assets/` are from MuJoCo Menagerie (BSD-3-Clause, see `assets/NOTICE.md`). |
| `spot-twin/replay_trial.py` | Renders a recorded trial as an MP4: Spot pose from odometry, handle angle from the IMU, synced pitch/speed plots. Setup: `python -m venv spot-twin\.venv` and `pip install -r spot-twin\requirements-replay.txt`. Run: `spot-twin\.venv\Scripts\python.exe spot-twin\replay_trial.py spot_imu_control\sessions\<SESSION>` (writes `spot-twin\replays\<SESSION>.mp4`; `--still 12` renders one frame). |
| `hardware/handle_imu_capsule/` | Latest 3D design of the handle-mounted IMU/RF capsule: Fusion 360 source (`RF Capsule For SPOT.f3d`, 2026-09-28) and STL export (2026-09-29). |
| `firmware/imu_nrf24_rx_stream/` | Arduino Nano nRF24 receiver sketch that streams raw IMU packets as CSV over USB at 230400 baud. |
| `legacy/spot_imu_starter_cpp/` | Earlier C++ broker/controller prototype. |
| `legacy/matlab_prototype/` | Early MATLAB live IMU viewer / recorder scripts. |
| `requirements.txt` | Pinned Python deps for running experiments. |

## Not included

- **Spot SDK repository**: install `bosdyn-*` from PyPI (in `requirements.txt`). Clone the SDK separately for the E-stop and WASD examples (instructions in RUNNING_EXPERIMENTS.md).
- **`.venv/`**: create locally with `python -m venv .venv` and `pip install -r requirements.txt`.
- **MuJoCo Menagerie** (2.6 GB): the twin ships its own Spot meshes in `spot-twin/assets/`. Clone [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) into `spot-twin/mujoco_menagerie/` only if you want to pass `--spot mujoco_menagerie/boston_dynamics_spot/spot.xml`.
- **Trial data** (`spot_imu_control/sessions/`, about 164 MB): present on disk but git-ignored, because it is human-subject data.

## License

MIT, see [LICENSE](LICENSE). Exception: the Spot meshes in `spot-twin/assets/` are from MuJoCo Menagerie and keep their BSD-3-Clause license (`spot-twin/assets/NOTICE.md`).
