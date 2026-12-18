# v0.2.1 record-based regression — 2026-10-04

User supplied a real aborted session; uploaded raw files are not bundled here.
4908 unique samples, 50.121 s host duration, no mobility control rows.
Initial fusion became valid at 5.174 s. Application startup explicitly reset it
at 16.970 s after stand; the subsequent moving samples never completed another
5-second stationary calibration. The first successful bias estimate is retained
by the corrected startup lifecycle; physical sensor/timestamp resets still reset.

Observed host time / TX sensor time fit over full recording: 1.002994901.
RX / TX time fit: 1.000238736; host / RX: 1.002755507.
Maximum broker-to-processing age: 3.315 ms. Old residual reached 100.061 ms.

Corrected offline replay (no reset on stand):
- Clock rate fitted on first 5 seconds: 1.003020440.
- Maximum residual including warmup: 16.080 ms; no backlog-limit abort.
- Initial fusion valid at 5.174 s.
- Neutral-posture window after stand can pass at 17.974 s (about 1 s after stand).
This is replay of recorded values/timestamps, not proof of live hardware readiness.

Added clock tests: fixed 0.3% skew over 420 s, real delay step rejection,
progressive delay rejection without slope adaptation, stale input rejection,
sensor-reset warmup requirement. Existing end-to-end and SDK tests retained.

Final validation: **30 tests passed in 20.180 s**, including actual SDK and pyserial PTY tests.

# Validation — v0.2 — 2026-10-04

Environment: Linux, CPython 3.12. Official **bosdyn-client/api/core 5.2.0** and
pyserial 3.5 were installed in an isolated test directory. This did not modify
the user's Python environment.

```
python -m unittest discover -s tests -v
```

**25 tests passed in 20.132 seconds, with SDK tests enabled.**

Test coverage:

- Strict receiver CSV bounds; 32-bit timestamp/sequence wrap; duplicate and reset.
- 12,000 irregular-time OLS updates against an analytical slope.
- Difference derivative and gyro-to-Euler pitch-rate geometry.
- Quaternion normalization and synthetic dynamic pitch: RMSE 0.07584 degrees.
- Freshness and accumulated lag; fragmented TCP framing.
- Confidence interval boundary/finite checks.
- Legacy output adapter: single in-flight RPC, timeout latch and stop.
- Actual broker/controller subprocesses and loopback TCP: unread MATLAB consumer
  did not block controller; broker disconnect stopped controller and flushed CSV.
- Fixed trial-start SE2 coordinate transformation.
- Freeroam deadband, speed limits, slew limits and out-of-range rejection.
- Route completion requires measured pose and low velocity/settle, not only time.
- No-progress abort; invalid config/route rejection.
- Freeroam run loop emitted positive motion intent, then called stop when IMU failed.
- Full app subprocess: owned broker, calibration, neutral capture, CSV route,
  kinematic simulated robot moved forward >0.1 m and returned within 0.04 m,
  trial marked completed, graceful broker stop and file flush.
- Synthetic IMU + real robot combination rejected before session startup.
- Actual SDK velocity and trajectory protobufs: body vs odom frames, goals, speed
  limits and obstacle avoidance parameters checked by unpacking MobilityParams.
- Actual SDK RobotState protobuf: odom/body transform, repeated acquisition
  timestamp did not refresh freshness, E-stop state rejected.
- Actual SDK feedback protobuf: FINAL_GOAL_STATUS_BLOCKED caused abort.
- Movement RPC mock: only one in flight; SDK end_time_secs and timeout supplied.
- **Actual pyserial through a POSIX pseudo-terminal**: fragmented line across
  read timeouts was reconstructed and published to TCP; 230400 accepted by PTY;
  graceful shutdown marker flushed the raw CSV.

Python syntax compilation and CLI help completed successfully. API signatures
were additionally checked against the installed official SDK (Robot power/state,
async command/feedback, lease keepalive and time sync).

What is NOT validated here:

- Physical Spot authentication, networking, lease competition, locomotion, body
  dynamics, obstacle detection, stopping distance or human interaction.
- Real Windows COM hardware/drivers and physical UART baud accuracy. PTY is not UART.
- MATLAB runtime/graphics, Windows MATLAB launcher behaviour or license startup.
  Viewer changes were source-reviewed only.
- Physical rod angle actuation: this application commands mobility, not arm pitch.
- Semantic signs, no-entry recognition, human/rod collision geometry, GraphNav,
  cross-session world localization or trained intent inference.

The simulated robot is a kinematic test double, not a Spot/obstacle physics model.
The package is executable SDK integration, not a claim of production/human-study
hardware validation. Existing external E-stop remains independent. Short command
expiry and software shutdown are tested at message/control-flow level only.
