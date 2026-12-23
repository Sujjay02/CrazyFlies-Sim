# Parameter sweep (the sim side of the sim-to-real comparison)

Stop any sim you have running (Ctrl-C), then inside the container, from the repo root (`/work`):

```bash
bash sim/run_sweep.sh                  # all configs, 3 runs each (17 configs = 51 flights)
bash sim/run_sweep.sh physics          # only baseline, noise, downwash, noise_downwash, ground
bash sim/run_sweep.sh pose             # only the position-measurement configs
bash sim/run_sweep.sh control          # only the motor lag, thrust and mass configs
python3 analysis/compare_runs.py            # table of mean +/- std per config
```

`run_sweep.sh` starts the headless sim, flies the sweep, saves the logs to
`runs/<config>_<k>/`, and stops the sim, for each run. If a run fails, rerun with
`SKIP_EXISTING=1` (for example `SKIP_EXISTING=1 bash sim/run_sweep.sh`) to redo only
the runs that have no logs yet. `REPEATS=5` changes the repeat
count, and naming configs (`bash sim/run_sweep.sh baseline noise`) runs a subset. To sweep
another knob, add a row to the `FLAGS` table at the top of the script (for example
`[wind]="--wind-speed 0.3"`).

`compare_runs.py` measures, on airborne samples only: tracking error against the
commanded zig-zag (`track_rmse`, `track_max`), worst waypoint miss, height overshoot,
time airborne, and the smallest gap between any two drones. It writes
`runs/summary_per_run.csv` and `runs/summary_by_config.csv`.

## Position noise, latency and dropout

Stock CrazySim hands the firmware the exact ground-truth position 1000 times a second.
`--sensor-noise` only affects the IMU and barometer, not the position, and
`--downwash` only acts between drones closer than 0.3 m (the lawnmower keeps them about
1 m apart), so neither one models the main way a real positioning system differs from
the sim. `apply_pose_patch.py` adds that, through environment variables read by the sim:

| Variable | Meaning | Default |
| --- | --- | --- |
| `CF_POSE_RATE_HZ` | Position updates per second (0 = every physics step) | 0 |
| `CF_POSE_NOISE_STD` | Gaussian noise on x, y, z, metres per axis | 0 |
| `CF_POSE_LATENCY_MS` | Delay before an update reaches the firmware | 0 |
| `CF_POSE_DROPOUT` | Fraction of updates lost (0 to 1) | 0 |
| `CF_POSE_SEED` | Integer for reproducible noise and dropouts (`run_sweep.sh` uses the run number) | random |

With none set, the sim behaves exactly like stock CrazySim. Latency and rate run on
simulation time, so results don't depend on how fast the computer is. Try it by hand:

```bash
CF_POSE_RATE_HZ=30 CF_POSE_NOISE_STD=0.02 bash sim/launch_headless.sh -m cf2x_T350 -f surg_four.txt
```

The sweep's `pose` configs are `pose30` (30 Hz, nothing else degraded), `pose_noise1`,
`pose_noise3`, `pose_lat50`, `pose_drop30` and `pose_all`. Compare them with `pose30`,
not `baseline`, since dropping from 1 kHz to 30 Hz changes the flight on its own;
`compare_runs.py` does this automatically in its "change vs reference" table. The
levels in `run_sweep.sh` are placeholders: replace them with the noise, rate and
dropout you measure on the real Crazyflies ([how to](bench-measurements.md)). Run just these with
`bash sim/run_sweep.sh pose`.

Two caveats. The firmware's position filter assumes 1 cm of noise on external
positions by default (parameter `locSrv.extPosStdDev`), so large injected noise is
trusted more than it deserves. Real Lighthouse drones do not use that parameter; see
[bench measurements](bench-measurements.md) for the value that matches them. And the patch is tied to this version of
CrazySim: if a CrazySim update changes the code it edits, the patch refuses to apply
rather than guessing.

## Ground truth: where the drones really are

The flight script logs what the drone *believes* (its position estimate), because that is
all real hardware can log. In the sim you can also record where each drone really is.
`run_sweep.sh` sets `CF_TRUTH_DIR` for every run, and the patched sim writes
`truth_drone<i>.csv` (columns `sim_s, wall_s, x, y, z`, 100 Hz) into the run folder next
to the estimate logs. The flight script stamps its estimate samples with the same
wall clock, which is how the two get matched, even if the sim falls behind real time. `compare_runs.py` then prints a second table:

| Column | Meaning |
| --- | --- |
| `true_track_rmse`, `true_track_max` | How far the drone really strays from the commanded path |
| `true_z_over` | Real height overshoot |
| `true_sep_min` | Real closest approach between any two drones |
| `est_err_rms`, `est_err_max` | Estimation error: estimate vs truth at the same moment |
| `est_lag_ms` | Time shift that best lines the estimate up with the truth; negative means the estimate runs ahead (see below) |

Why it matters: the estimate-based numbers (`track_*`, `z_over`, `sep_min`) mix real
motion with measurement noise in the log itself, and the extreme-value ones are biased
upward by noise. The truth columns separate the two: a degraded position sensor can
hurt through a bad estimate (`est_err_*`) or through the drone actually flying worse
(`true_*`). Runs made before this was added have no truth logs; they still score on the
estimate table and show blanks in the truth table. Set `CF_TRUTH_RATE_HZ` to change
the 100 Hz logging rate.

### Why the estimate lag can be negative

`est_lag_ms` is a best-fit time shift, not a pure delay. The firmware's Kalman filter
treats air drag as negligible when it predicts (`kalman_core.c`). A drone cruising at
constant speed tilts forward to balance drag, and the filter reads that tilt as
acceleration, so its position runs ahead until the next position update pulls it back.
At 1 kHz updates the effect is about 1 ms; at 30 Hz it is about 5 ms, and it roughly
doubles when the simulator runs at 0.8 of real time. With drag switched off in the
simulator the lead disappears, so it is not a clock-matching error. Real Crazyflies run
the same filter, so expect the same lead on hardware when position updates are slow.

To measure a delay, subtract a config with the same update rate: `pose_lat50` minus
`pose30` came out at 53 ms for 50 ms injected, and `pose_all` minus `pose30` at 45 ms
for 40 ms, so allow about 5 ms of error. The "change vs reference" table does this.

### Simulator speed

The firmware runs in real time, so every config flies worse when the simulator can't
keep up. Stock CrazySim runs at 0.8 to 0.9 of real time even on an idle machine, because
its sleep overruns add up; `apply_pose_patch.py` fixes the pacing. **Runs made before
that fix are not comparable with runs made after it.** `compare_runs.py` prints a speed
table: `rtf` (simulated seconds per wall second while flying; 1.00 is real time) and
`stall_pct` (% of 10 ms steps that took over 20 ms). Don't trust a sweep whose `rtf` is
below about 0.97. To check whether truth logging itself costs speed, run
`NO_TRUTH=1 OUT=runs_ab bash sim/run_sweep.sh baseline` and then
`python3 analysis/compare_runs.py runs_ab`. `TRUTH_RATE_HZ` (default 100) sets the
logging rate for `run_sweep.sh`.

When the real drones fly, log them to the same CSV format (`t_s,x,y,z` per drone,
`drone0.csv` to `drone3.csv`) in `runs/hw_1/`, `runs/hw_2/`, and so on. Rerunning
`compare_runs.py` then puts `hw` in the same estimate table as the simulated configs
(`wall_s` is optional for hardware; there is no truth table without motion capture).
