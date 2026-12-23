# Gap analysis: how much of the sim-to-real gap does each factor close?

This answers the study's question: how much of the difference between the real drones and
the simulator comes from navigation, how much from control, and how much is unexplained.

## Running it

```bash
# 1. Simulated side: the baseline, every single factor and the joint configs
REPEATS=5 bash sim/run_sweep.sh baseline pose control all

# 2. Hardware flights go in runs/hw_1/, runs/hw_2/, ...

# 3. Score, then split the gap
python3 analysis/compare_runs.py
python3 analysis/gap_analysis.py
```

The step response works the same way: `EXPERIMENT=step` for the sweep, hardware runs in
`runs_step/hw_<k>/`, then `analyze_step.py` and `gap_analysis.py runs_step`.

Set the factor levels in `run_sweep.sh` from hardware measurements first. With the current
placeholder levels the shares describe the placeholders, not the drones.

## What it reports

For each metric the **gap** is the hardware mean minus the baseline mean, and a **share**
is how far a change to the simulator moves it, divided by the gap. 100% closes the gap,
more overshoots, and a negative share moves the simulator away from the hardware.

**The split** into navigation, control and unexplained always adds up to 100%. It uses four
configs: `baseline`, `pose_all` (navigation), `control_all` (control) and `all` (both).
Navigation and control can interact, so the effect of one depends on whether the other is
already on. The split averages both orders, which shares the interaction equally, and prints
the interaction next to it. Without `all` runs it assumes no interaction and says `ADDITIVE`.

**One factor at a time** compares each config with its reference (`pose30` for the `pose_*`
configs, otherwise `baseline`). These shares need not add up to 100%.

**Brackets** are 95% confidence intervals from the run-to-run spread, including the spread
of the gap itself (Fieller's method). If the gap is not clearly different from zero, or
smaller than the floor for that metric (2 mm for distances), no share is printed, because
dividing by it would give a meaningless number.

The results also go to `gap_analysis.csv` in the scored folder.

## Limits

- Closing a gap is not proof of cause. Two factors that raise the same metric can stand in
  for each other, so check that the levels were measured and that several metrics agree.
- Hardware logs hold the drone's own position estimate, so the simulator is scored on its
  estimate too. Errors the drone cannot see, such as latency, hardly show in these metrics.
- The unexplained part mixes missing physics with wrongly measured levels.
- Confidence intervals cover run-to-run spread only, not errors in the measured levels.

## Testing it without hardware

`--stand-in DIR CONFIG` uses simulated flights in place of hardware. The output, the CSV and
its file name are all marked as a stand-in. Use separate flights with different noise seeds:

```bash
# same settings as "all", new seeds: nothing should be left unexplained
OUT=runs_standin FIRST_RUN=101 REPEATS=5 bash sim/run_sweep.sh all
python3 analysis/compare_runs.py runs_standin
python3 analysis/gap_analysis.py runs --stand-in runs_standin all

# plus wind, which no factor models: this should show up as unexplained
OUT=runs_standin_wind FIRST_RUN=201 REPEATS=5 EXTRA_FLAGS="--wind-speed 1.0" \
    bash sim/run_sweep.sh all
```

Both were flown on 2026-12-23 (5 flights each; `baseline` and `pose_all` from the
2026-12-22 sweep, `control_all` and `all` flown new). Every "hardware" flight here is
simulated, so these numbers check the method and say nothing about the real drones.
Shares of the `track_rmse` gap, with 95% intervals:

| Stand-in for hardware | Navigation | Control | Unexplained |
| --- | --- | --- | --- |
| Same settings as `all` | 101% [96, 107] | -6% [-10, -2] | 5% [-2, 11] |
| `all` plus 1 m/s wind | 93% [88, 98] | -5% [-9, -1] | 13% [7, 19] |

The first leaves nothing clearly unexplained, as it should, and the second flags the wind.
Step response agrees too: with `mass120` as the stand-in, `mass110` closes 50% of the hover
thrust gap and `thrust90` closes 56%, which is what the physics predicts (10/20 and 11/20).

Two things to expect on hardware. The lawnmower barely reacts to motor lag, thrust and mass
at these levels (about 1 mm, against 20 mm for navigation), so judge control from the step
response and hover thrust. And height overshoot has a large interaction (about half the
gap), so its one-at-a-time shares are misleading without the joint configs.
