"""Numeric terminal monitor for the existing loopback JSON telemetry protocol.

Run in a separate terminal with the runner's --viewer external option. This
module never imports the Spot SDK and never opens the serial port. The receiver
thread owns network IO; Textual reads short, locked snapshots at 10 Hz.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
from pathlib import Path
import socket
import threading
import time

from rich.table import Table
from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import VerticalScroll
from textual.widgets import Button, Footer, Header, RichLog, Static

STAGES = {
    "calibration_ready": "GRIP",
    "prepare_countdown": "GRIP",
    "waiting_start": "READY",
    "trial_start": "MOVING",
    "imu_pause": "PAUSED",
    "imu_resume": "MOVING",
    "trial_end": "ENDED",
    "recording_start": "RECORDING",
    "recording_end": "ENDED",
}


def number(data: dict, key: str, precision: int = 2, unit: str = "") -> str:
    """Missing, malformed and non-finite values are unavailable, never zero."""
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return "—"
    if not math.isfinite(value):
        return "—"
    return f"{value:.{precision}f}{unit}"


def age_ms(data: dict, now: float, key: str = "t") -> str:
    value = data.get(key)
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return "—"
    return f"{max(0., now - value) * 1000:.0f} ms"


def ready(data: dict, key: str) -> str:
    return "—" if key not in data else "READY" if data[key] else "WAIT"


class Inbox:
    """Bounded UDP receiver; malformed packets cannot kill the display thread."""

    def __init__(self, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(.2)
        self.lock = threading.Lock()
        self.latest: dict[str, dict] = {}
        self.events: deque[dict] = deque(maxlen=100)
        self.arrivals: dict[str, float] = {}
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.receive, daemon=True)
        self.thread.start()

    def receive(self):
        while not self.done.is_set():
            try:
                payload, _ = self.sock.recvfrom(16384)
            except socket.timeout:
                continue
            except OSError:
                break
            self.accept(payload)

    def accept(self, payload: bytes):
        try:
            data = json.loads(payload)
            if not isinstance(data, dict):
                return
            kind = data.get("kind")
            if not isinstance(kind, str) or kind not in ("imu", "control", "adaptive", "event"):
                return
            timestamp = data.get("t")
            if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
                return
        except (ValueError, TypeError, UnicodeError):
            return
        with self.lock:
            self.latest[kind] = data
            self.arrivals[kind] = time.monotonic()
            if kind == "event":
                self.events.append(data)

    def snapshot(self):
        with self.lock:
            result = dict(self.latest), dict(self.arrivals), list(self.events)
            self.events.clear()
            return result

    def close(self):
        self.done.set()
        self.sock.close()
        self.thread.join(timeout=.5)


class Monitor(App):
    """Read-only experiment view, plus the existing record-only stop-file action."""

    TITLE = "SPOT / IMU"
    CSS = """
    Screen { background: #101827; color: #d2def3; }
    Header { background: #182235; }
    #body { padding: 0 1; }
    #status { height: auto; min-height: 2; color: #75e2c0; text-style: bold; }
    #status.stale { color: #ffb77b; }
    #instruction { height: auto; color: #a8b8cf; margin-bottom: 1; }
    #metrics { height: auto; border: round #30455e; padding: 0 1; }
    #events { height: 1fr; min-height: 4; border: round #30455e; }
    #stop-recording { height: 3; width: 100%; }
    #notice { height: auto; color: #a8b8cf; }
    Footer { background: #182235; }
    """
    BINDINGS = [
        Binding("q", "quit", "Close monitor"),
        Binding("s", "stop_recording", "Stop recording"),
        Binding("c", "clear_log", "Clear events"),
    ]

    def __init__(self, inbox, *, participant="", trial="", record_only=False,
                 session: Path | None = None, ready_file: Path | None = None):
        super().__init__()
        self.inbox = inbox
        self.participant, self.trial = participant, trial
        self.record_only = record_only
        self.session, self.ready_file = session, ready_file
        self.stage = "WAITING"
        self.instruction = "Waiting for telemetry. Keep IMU stationary during calibration."
        self.stopping = False

    def compose(self) -> ComposeResult:
        yield Header()
        with VerticalScroll(id="body"):
            yield Static("WAITING", id="status", markup=False)
            yield Static(self.instruction, id="instruction", markup=False)
            yield Static(id="metrics")
            yield RichLog(id="events", max_lines=100, wrap=True, markup=False, highlight=False)
            yield Button("Stop recording and save [S]", id="stop-recording", variant="warning")
            yield Static(
                "Q closes this monitor only. Start / resume / stop motion in the controller terminal.",
                id="notice", markup=False,
            )
        yield Footer()

    def on_mount(self):
        self.sub_title = " / ".join(x for x in (self.participant, self.trial) if x) or "Live telemetry / 10 Hz"
        self.query_one("#stop-recording").display = self.record_only and self.session is not None
        if self.record_only:
            self.query_one("#notice", Static).update(
                "Tablet controls Spot. S stops recording only. Q closes this monitor; recording continues."
                if self.session else
                "Tablet controls Spot. Stop recording in its terminal. Q closes this monitor only."
            )
        self.query_one("#metrics").border_title = "TELEMETRY"
        self.query_one("#events").border_title = "EVENTS"
        self.refresh_data()
        self.set_interval(.1, self.refresh_data)
        if self.ready_file:
            self.ready_file.write_text("ready", encoding="utf-8")

    def check_action(self, action: str, parameters: tuple) -> bool | None:
        if action == "stop_recording":
            return self.record_only and self.session is not None and not self.stopping and self.stage != "ENDED"
        return True

    def refresh_data(self):
        latest, arrivals, events = self.inbox.snapshot()
        now = time.monotonic()
        imu = latest.get("imu", {})
        for event in events:
            name = str(event.get("name", "event"))
            detail = str(event.get("detail", ""))
            self.query_one("#events", RichLog).write(f"{name}  {detail}")
            self.stage = STAGES.get(name, self.stage)
            if detail:
                self.instruction = detail
            instructions = {
                "calibration_ready": "Calibration complete. Hold the bar.",
                "waiting_start": "Press Enter in the controller terminal to start.",
                "trial_start": "Walk naturally with the robot.",
                "imu_pause": "Paused. After healthy data returns: r + Enter in the controller.",
                "imu_resume": "Trial resumed.",
                "trial_end": "Movement finished.",
                "recording_end": "Recording ended. See the recorder terminal for save status.",
            }
            self.instruction = instructions.get(name, self.instruction)
        if self.record_only and self.session and (self.session / "outcome.json").is_file():
            self.stage = "ENDED"
            self.instruction = "Recording finished; outcome.json is available."
        stale = not imu or now - arrivals.get("imu", 0.) > .3
        adaptive = latest.get("adaptive", {})
        control = latest.get("control", {})
        # Other telemetry streams must expire independently: never show an old speed as current.
        adaptive_live = now - arrivals.get("adaptive", 0.) <= .5
        control_live = now - arrivals.get("control", 0.) <= .5
        if self.stage == "ENDED":
            status = "ENDED"
        elif stale:
            status = "NO RECENT IMU DATA"
        elif self.record_only:
            status = "RECORDING" if imu.get("calibrated") else "CALIBRATING"
        elif self.stage == "WAITING":
            status = "TELEMETRY LIVE / waiting for trial event"
        else:
            status = self.stage
        if self.stopping and self.stage != "ENDED":
            status = "STOP REQUESTED / awaiting recorder"
        if not self.record_only and adaptive_live and self.stage not in ("ENDED", "PAUSED"):
            status += " / " + str(adaptive.get("state", "—"))
        banner = self.query_one("#status", Static)
        banner.update(status)
        banner.set_class(stale or self.stage == "PAUSED", "stale")
        self.query_one("#instruction", Static).update(self.instruction)

        table = Table.grid(expand=True, padding=(0, 1))
        table.add_column(style="#a8b8cf", ratio=1)
        table.add_column(ratio=2)
        table.add_column(style="#a8b8cf", ratio=1)
        table.add_column(ratio=2)
        values = {} if stale else imu
        ad = adaptive if adaptive_live and not stale and self.stage != "ENDED" else {}
        ct = control if control_live and not stale and self.stage != "ENDED" else {}
        table.add_row("Pitch", number(values, "pitch_deg", 2, "°"), "Roll", number(values, "roll_deg", 2, "°"))
        table.add_row("Rel. yaw", number(values, "yaw_deg", 2, "°"), "Seq", number(values, "seq", 0))
        if not self.record_only:
            table.add_row("Speed limit", number(ad, "speed", 3, " m/s"), "Actual", number(ct, "actual_speed", 3, " m/s"))
            table.add_row("Trend", number(ad, "slope_deg_s", 2, " °/s"), "Sway", number(ad, "sway_deg", 2, "°"))
            table.add_row("Phase", str(ct.get("phase", "—")), "Waypoint", str(ct.get("waypoint", "—")))
        gyro = values.get("gyro_deg_s")
        gyro_text = " / ".join(number({"x": v}, "x", 1) for v in gyro) if isinstance(gyro, list) and len(gyro) == 3 else "—"
        table.add_row("Gyro xyz", gyro_text, "Unit", "°/s")
        table.add_row("Gyro cal.", ready(values, "calibrated"), "Clock", ready(values, "clock_ready"))
        table.add_row("Data age", age_ms(imu, now, "broker_s"), "Lag growth", number(values, "lag_ms", 1, " ms"))
        table.add_row("Packet age", age_ms(imu, now), "Missing", number(values, "missing", 0))
        self.query_one("#metrics", Static).update(table)
        self.query_one("#stop-recording", Button).disabled = self.stopping or self.stage == "ENDED"
        self.refresh_bindings()

    def action_clear_log(self):
        self.query_one("#events", RichLog).clear()

    def action_stop_recording(self):
        if not self.check_action("stop_recording", ()):
            return
        try:
            # Same sentinel consumed by record_only.py. Does not issue a robot command.
            (self.session / "recording.stop").touch()
        except OSError as exc:
            self.notify(f"Could not request stop: {exc}", severity="error")
            return
        self.stopping = True
        self.instruction = "Stop requested. Waiting for the recorder to finish writing files."
        self.refresh_data()

    def on_button_pressed(self, event: Button.Pressed):
        if event.button.id == "stop-recording":
            self.action_stop_recording()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=7103)
    parser.add_argument("--participant", default="")
    parser.add_argument("--trial", default="")
    parser.add_argument("--record-only", action="store_true")
    parser.add_argument("--session", type=Path, help="Exact recorder session directory; enables record-only stop")
    parser.add_argument("--ready-file", type=Path)
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.session:
        try:
            metadata = json.loads((args.session / "metadata.json").read_text(encoding="utf-8"))
            if metadata.get("mode") != "record-only":
                parser.error("--session must be a record-only session")
            if metadata.get("viewer_port") != args.port:
                parser.error("--port must match the session's viewer_port")
            if (args.session / "outcome.json").exists():
                parser.error("This recording session has already finished")
            args.record_only = True
            args.participant = metadata.get("participant_id", args.participant)
            args.trial = metadata.get("trial_id", args.trial)
        except (OSError, ValueError, AttributeError) as exc:
            parser.error(f"Cannot read session metadata: {exc}")
    try:
        inbox = Inbox(args.port)
    except OSError as exc:
        parser.exit(1, f"Cannot listen on 127.0.0.1:{args.port}: {exc}\nClose any other viewer using this port.\n")
    try:
        Monitor(inbox, participant=args.participant, trial=args.trial,
                record_only=args.record_only, session=args.session, ready_file=args.ready_file).run()
    finally:
        inbox.close()
        if args.ready_file:
            args.ready_file.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
