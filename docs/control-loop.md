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

## Hover thrust against battery voltage

This measurement replaces the `thrust90` and `thrust80` placeholders. Charge the battery
fully, weigh the drone with its battery and decks, then hover until the battery is low:

```bash
python3 flight/fly_lawnmower_hw.py --drones 0 --drain          # repeat for each drone
python3 analysis/analyze_battery.py --name hw --mass-g 38.2    # your weighed mass
```

The drone lands itself once the voltage has stayed below `--land-vbat` (default 3.3 V) for
2 s. Flights are saved in `runs_battery/`. The fit needs at least 0.3 V of range and two or
more flights per drone to show how repeatable the slope is.

The script logs both the controller's thrust command and the PWM each motor gets, because
stock brushed Crazyflie firmware
[corrects for battery voltage](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/battery_compensation/)
between the two. On a real drone, expect the PWM to climb as the battery drains and the
thrust command to climb much less. The simulated firmware has no such correction, so
`CF_THRUST_SCALE` is worked out from the thrust command.

### Testing it in the simulator

Stock CrazySim has no battery: `pm.vbat` always reads 4.2 V and thrust never sags. These
variables drain a pretend one in a straight line, only for testing:

| Variable | Meaning |
| --- | --- |
| `CF_BATT_DROP_V_PER_MIN` | Volts lost per minute once the motors start. Unset: no battery model |
| `CF_BATT_START_V` | Voltage at take-off (default 4.1) |
| `CF_BATT_THRUST_LOSS_PER_V` | Fraction of thrust lost per volt below 4.2 V (default 0) |

```bash
CF_BATT_DROP_V_PER_MIN=0.9 CF_BATT_THRUST_LOSS_PER_V=0.2 \
    bash sim/launch_headless.sh -m cf2x_T350 -f surg_four.txt
python3 flight/fly_lawnmower_hw.py --sim --drain     # in a second terminal
python3 analysis/analyze_battery.py --name sim
```

With those numbers (2026-12-23, two four-drone flights) every drone landed itself at
3.27 V, and the fit gave thrust scales within 0.005 of the ones put in. This has not flown
on a real drone yet.
