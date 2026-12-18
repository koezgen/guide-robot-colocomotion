"""CPU-only processing latency, not serial/network/robot latency."""
import statistics
import time
from spot_imu.composition import build
from spot_imu.broker import synthetic_line
from spot_imu.contracts import RawSample

pipeline = build().pipeline
samples = [RawSample.parse(synthetic_line(n)) for n in range(20000)]
durations = []
for sample in samples:
    start = time.perf_counter_ns()
    pipeline.update(sample)
    durations.append((time.perf_counter_ns()-start)/1000)
durations = sorted(durations[1000:])
print(f'pipeline update median={statistics.median(durations):.2f} us '
      f'p99={durations[int(.99*len(durations))]:.2f} us max={max(durations):.2f} us')
