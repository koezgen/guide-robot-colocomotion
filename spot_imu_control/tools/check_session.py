"""Offline clock/fusion replay. Never imports SDK or sends robot commands.
Run from project root: python tools/check_session.py sessions/<session>/imu.csv
"""
import csv
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from spot_imu.composition import build
from spot_imu.contracts import RAW_COLUMNS,RawSample
from spot_imu.controller import Freshness

pipeline=build().pipeline
clock=Freshness(.15,.1)
first=None
first_valid=None
max_residual=0.
max_host_age=0.
count=0
missing=0
gaps=0
resets=0
max_rx_queue_drops=0
with open(sys.argv[1],newline='',encoding='utf-8-sig') as f:
    for row in csv.DictReader(f):
        broker=float(row['broker_monotonic_s'])
        if first is None:first=broker
        features=pipeline.update(RawSample.parse(','.join(row[k] for k in RAW_COLUMNS)))
        if features is None:continue
        clock.observe(features,broker)
        max_residual=max(max_residual,clock.lag_growth)
        max_host_age=max(max_host_age,float(row['host_monotonic_s'])-broker)
        if features.valid and first_valid is None:first_valid=broker-first
        count+=1
        missing+=features.missing
        gaps+=int(features.gap)
        resets+=int(features.reset)
        max_rx_queue_drops=max(max_rx_queue_drops,int(row["rx_queue_drops"]))
print(f'rows={count} clock_ready={clock.clock_ready} host_seconds_per_sensor_second={clock.clock_rate:.9f}')
print(f'first_valid_s={first_valid} maximum_residual_ms={max_residual*1000:.3f} maximum_processing_age_ms={max_host_age*1000:.3f}')

print(f"missing={missing} loss_percent={100*missing/max(1,count+missing):.3f} gaps_over_100ms={gaps} resets_including_initial={resets} max_rx_queue_drops={max_rx_queue_drops}")
