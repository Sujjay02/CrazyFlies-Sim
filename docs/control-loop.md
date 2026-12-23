# Control loop: motor lag, thrust and mass

`apply_motor_patch.py` lets the environment scale three plant parameters. Unset means 1.

| Variable | Scales | Mimics |
| --- | --- | --- |
| `CF_TAU_SCALE` | Motor time constant, up and down (stock 0.088 s for `cf2x_T350`) | Slower motors |
| `CF_THRUST_SCALE` | Thrust for a given motor command | Sagging battery, worn props |
| `CF_MASS_SCALE` | Drone mass | Extra deck or battery |

The `control` configs are `tau150`, `tau200`, `thrust90`, `thrust80`, `mass110` and
`mass120`, all at the stock pose rate, so compare them with `baseline`. The levels are
placeholders until the hardware is measured.

## Step response

```bash
EXPERIMENT=step REPEATS=5 bash sim/run_sweep.sh baseline control
python3 analysis/analyze_step.py

# vertical steps, kept in their own folder
OUT=runs_step_z STEP_ARGS="--axis z" EXPERIMENT=step bash sim/run_sweep.sh baseline
python3 analysis/analyze_step.py runs_step_z
```

Only drone 0 flies. Runs go to `runs_step/<config>_<k>/`. A flight that tips over or trips
the geofence has its `drone<i>.csv` moved to a `failed/` subfolder, so it is not averaged
in; `analyze_step.py` lists how many flights each config lost.

First results (2026-12-22, 5 runs each, 0.4 m x steps, simulator at real time): baseline
rises in 0.57 s with about 1% overshoot. Hover thrust follows the thrust and mass scales
exactly. `tau200` tips over on every run. Apart from that, the step timing hardly changes
between configs, so hover thrust is the most sensitive measure of thrust and mass.
