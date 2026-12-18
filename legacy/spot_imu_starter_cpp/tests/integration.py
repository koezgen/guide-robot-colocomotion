"""Loopback integration test; pass absolute paths to compiled broker/controller."""
import csv
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

broker_bin, controller_bin = map(str, map(Path.resolve, map(Path, sys.argv[1:3])))
with tempfile.TemporaryDirectory() as td:
    td = Path(td)
    with (td / "broker.err").open("w") as be, (td / "controller.err").open("w") as ce:
        broker = subprocess.Popen([broker_bin, "--port", "stdin", "--log", str(td / "broker.csv")],
                                  stdin=subprocess.PIPE, text=True, stderr=be)
        controller = None
        try:
            for _ in range(100):
                try:
                    viewer = socket.create_connection(("127.0.0.1", 7101), .1)
                    break
                except OSError:
                    time.sleep(.01)
            else:
                raise RuntimeError("broker did not start")
            controller = subprocess.Popen([controller_bin, "--log", str(td / "features.csv")], stderr=ce)
            time.sleep(.15)
            lines = []
            deadline = time.perf_counter()
            for n in range(650):
                t = n * .01
                pitch = 0 if t < 5.5 else .1 * (1 - math.cos(2 * (t - 5.5)))
                rate = 0 if t < 5.5 else .2 * math.sin(2 * (t - 5.5))
                v = [n, n * 10000, n * 10000, round(-16384 * math.sin(pitch)), 0,
                     round(16384 * math.cos(pitch)), 0, round(rate * 180 / math.pi * 131), 0, 0, 0]
                line = ",".join(map(str, v)) + "\n"
                lines.append(line)
                broker.stdin.write(line)
                broker.stdin.flush()
                deadline += .01
                time.sleep(max(0, deadline - time.perf_counter()))
            # The viewer intentionally did not read for 6.5 s. Control must still run.
            viewer.settimeout(2)
            received = b""
            expected = "".join(lines).encode()
            while len(received) < len(expected):
                received += viewer.recv(65536)
            assert received == expected, "viewer fanout differs from source"
            # Duplicate records may arrive but must not keep controller fresh.
            for _ in range(20):
                broker.stdin.write(lines[-1]); broker.stdin.flush(); time.sleep(.01)
            time.sleep(.05)
            rows = list(csv.DictReader((td / "features.csv").open()))
            samples = [r for r in rows if r["kind"] == "sample"]
            commands = [r for r in rows if r["kind"] == "control"]
            assert len(samples) == 650, len(samples)
            assert any(r["valid"] == "1" for r in commands), "never became active"
            assert commands[-1]["valid"] == "0", "duplicates incorrectly refreshed watchdog"
            valid = [r for r in samples if r["valid"] == "1" and float(r["sensor_s"]) >= 5.6]
            err = [float(r["pitch_rad"]) - .1 * (1 - math.cos(2 * (float(r["sensor_s"]) - 5.5))) for r in valid]
            rmse = math.sqrt(sum(e*e for e in err) / len(err))
            assert rmse < .003, rmse
            broker.stdin.close()
            assert broker.wait(timeout=5) == 0
            assert controller.wait(timeout=5) == 2  # disconnect is explicit, no reconnect
            viewer.close()
            print(f"PASS: 650-sample fanout, paused viewer, gyro fusion RMSE={rmse:.6g} rad, duplicate watchdog, disconnect")
        finally:
            for p in (controller, broker):
                if p and p.poll() is None:
                    p.terminate(); p.wait(timeout=5)
