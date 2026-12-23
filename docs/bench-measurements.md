# Bench measurements: radio latency and Lighthouse noise

Two scripts replace placeholder simulator values with measured ones. The drones sit still
and the motors stay off. Run them on the host, because the container cannot see the
Crazyradio.

| Script | Measures | Time for four drones |
| --- | --- | --- |
| `flight/bench_radio_latency.py` | Radio round trip, one drone connected vs all four | about 4 minutes |
| `flight/bench_lighthouse_noise.py` | Position noise, update rate, dropout | about 10 minutes |

## Before you start

- Close cfclient: only one program can use the Crazyradio.
- Set the drones' real radio addresses. Either edit `HW_URIS` in
  `flight/fly_lawnmower_hw.py`, which both bench scripts read, or pass `--uris`, one per
  drone. The addresses in the repo are assumed defaults.
- For Lighthouse, calibrate the base stations in cfclient, and place the drones where both
  stations can see them.

```bash
python3 flight/bench_radio_latency.py
python3 flight/bench_lighthouse_noise.py --label middle
python3 flight/bench_lighthouse_noise.py --label corner      # noise grows with distance

# with explicit addresses, and only two of the drones
python3 flight/bench_radio_latency.py --drones 0,1 \
    --uris radio://0/80/2M/E7E7E7E701,radio://0/80/2M/E7E7E7E702
```

Results go to `runs_bench/` (not tracked by git): `summary.csv`, `meta.json` and the raw
samples. The top of each script explains every column.

## Where the results go in the simulator

The Lighthouse script prints two lines to paste into `ENVS` in `sim/run_sweep.sh`.
`pose_hw_rate` has only the measured rate and `pose_hw` has everything, so the difference
between them is the effect of noise and dropout. `compare_runs.py` compares both with
`pose30`, which runs at a different rate, so subtract the two rows yourself.

| Simulator setting | Measured by | Notes |
| --- | --- | --- |
| `CF_POSE_NOISE_STD` | `noise_mm` | Scatter of the position before the drone's filter |
| `CF_POSE_RATE_HZ` | `filter_hz / (1 - dropout)` | The simulator removes dropped updates from this rate |
| `CF_POSE_DROPOUT` | `dropout_pct` | Sitting still. Expect more in flight |
| `CF_POSE_LATENCY_MS` | Not measured | See below |
| `locSrv.extPosStdDev` | Printed as "Filter trust" | Set it in the simulator only, see below |

**Radio latency is not position latency.** With Lighthouse, each drone works out its own
position on board, so no position crosses the radio. Radio latency delays commands and
logs instead, and the simulator has no setting for that yet. Do not put it in
`CF_POSE_LATENCY_MS`. That would only be right if positions were sent to the drones by
radio, as with motion capture.

**`locSrv.extPosStdDev` does nothing on a Lighthouse drone.** The firmware uses it only for
positions sent from outside, which is what the simulator does. Lighthouse readings go into
the filter as angles, with their own assumed noise (`lighthouse.sweepStd2` for V2 base
stations, `lighthouse.sweepStd` for V1). The script compares that assumption with the angle
noise it measures, and prints the `extPosStdDev` that gives the simulated filter the same
trust. It is an estimate. `run_sweep.sh` does not set this parameter yet.

## Limits

- The simulator sends whole positions with independent noise. A real drone gets angles from
  one base station at a time, so rate and noise are equivalents, not the same thing.
- Sitting still shows neither vibration, nor tilt, nor one drone hiding another.
- Lighthouse noise says nothing about offset from the true position. Check that against
  floor markers.
- **Not tested on real drones.** Both scripts ran in CrazySim, which has no radio and no
  Lighthouse. There the noise script recovered the injected values: 30.0 Hz for 30, 19.5 mm
  for 20 and 11% dropout for 10%. The Lighthouse-specific part has only run against the
  stand-in drone in `tests/`, written from the firmware source (December 2026).

```bash
python3 -m unittest tests.test_bench -v      # needs cflib, takes about a minute
```
