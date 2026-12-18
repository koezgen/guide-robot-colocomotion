"""Run with: python -m unittest discover -s tests -p test_tui.py -v."""
import json
from pathlib import Path
import socket
import tempfile
import time
import unittest
from textual.widgets import Static
from spot_imu.tui import Inbox, Monitor, number


class TerminalTests(unittest.IsolatedAsyncioTestCase):
    async def test_udp_stale_values_and_layout(self):
        inbox = Inbox(0)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        app = Monitor(inbox)
        try:
            async with app.run_test(size=(80, 24)) as pilot:
                now = time.monotonic()
                for payload in (b"bad", b"[]", b'{"kind":[]}', json.dumps({
                    "kind": "imu", "t": now, "broker_s": now, "pitch_deg": 12.34,
                    "roll_deg": 2., "yaw_deg": 3., "calibrated": True,
                    "gyro_deg_s": [1., 2., 3.], "clock_ready": True,
                }).encode()):
                    sender.sendto(payload, inbox.sock.getsockname())
                await pilot.pause(.12)
                app.refresh_data()
                self.assertTrue(inbox.thread.is_alive())
                self.assertIn("LIVE", str(app.query_one("#status", Static).render()))
                # Unknown control telemetry remains missing, not a false zero.
                self.assertEqual(number({}, "actual_speed"), "—")
                self.assertEqual(number({"x": float("nan")}, "x"), "—")
                await pilot.pause(.35)
                app.refresh_data()
                self.assertIn("NO RECENT", str(app.query_one("#status", Static).render()))
                await pilot.resize_terminal(60, 24)
                await pilot.pause()
                self.assertEqual(app.query_one("Footer").region.bottom, 24)
                await pilot.press("q")
        finally:
            sender.close()
            inbox.close()
        self.assertFalse(inbox.thread.is_alive())

    async def test_record_stop_and_quit_are_distinct(self):
        with tempfile.TemporaryDirectory() as directory:
            session = Path(directory)
            inbox = Inbox(0)
            try:
                app = Monitor(inbox, record_only=True, session=session)
                async with app.run_test() as pilot:
                    await pilot.press("s")
                    self.assertTrue((session / "recording.stop").exists())
                    self.assertTrue(app.stopping)
                    (session / "outcome.json").write_text("{}")
                    app.refresh_data()
                    self.assertEqual(app.stage, "ENDED")
                    await pilot.press("q")
                (session / "recording.stop").unlink()
                app = Monitor(inbox, record_only=True, session=session)
                async with app.run_test() as pilot:
                    await pilot.press("q")
                self.assertFalse((session / "recording.stop").exists())
            finally:
                inbox.close()

    async def test_event_transition_and_experiment_stop_disabled(self):
        inbox = Inbox(0)
        try:
            app = Monitor(inbox)
            async with app.run_test() as pilot:
                for name in ("trial_start", "imu_pause", "imu_resume", "trial_end"):
                    inbox.accept(json.dumps({"kind": "event", "t": time.monotonic(), "name": name}).encode())
                    app.refresh_data()
                self.assertEqual(app.stage, "ENDED")
                self.assertFalse(app.check_action("stop_recording", ()))
                self.assertEqual(inbox.snapshot()[2], [])
                await pilot.press("q")
        finally:
            inbox.close()


if __name__ == "__main__":
    unittest.main()
