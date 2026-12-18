"""Replay a live_imu raw.csv or synthetic stationary/tilting data as receiver CSV.
Usage: python tools/replay.py [raw.csv] | imu_broker --port stdin
No third-party Python dependencies. Five seconds startup allows subscribers.
"""
import csv
import math
import sys
import time

time.sleep(5)
if len(sys.argv) > 1:
    with open(sys.argv[1], newline="") as f:
        reader = csv.DictReader(f)
        cols = "seq sample_us rx_us ax_raw ay_raw az_raw gx_raw gy_raw gz_raw temp_raw rx_queue_drops".split()
        previous = None
        for row in reader:
            stamp = int(row["sample_us"])
            if previous is not None:
                dt = ((stamp - previous) % (2**32)) / 1e6
                time.sleep(min(dt, 0.1))
            previous = stamp
            print(",".join(row[c] for c in cols), flush=True)
else:
    deadline = time.perf_counter()
    for n in range(1500):
        t = n * 0.01
        angle = 0 if t < 7 else 0.2 * (1 - math.cos(2 * (t - 7)))
        rate = 0 if t < 7 else 0.4 * math.sin(2 * (t - 7))
        v = [n, n * 10000, n * 10000, round(-16384 * math.sin(angle)), 0,
             round(16384 * math.cos(angle)), 0, round(rate * 180 / math.pi * 131), 0, 0, 0]
        print(",".join(map(str, v)), flush=True)
        deadline += .01
        time.sleep(max(0, deadline - time.perf_counter()))
