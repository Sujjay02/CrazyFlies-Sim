# CrazyFlies-Sim

Four-drone Crazyflie simulation for a sim-to-real gap study in multi-agent aerial
coverage. It uses [CrazySim](https://github.com/gtfactslab/CrazySim) (Crazyflie
firmware in the loop, MuJoCo physics) inside an Ubuntu 22.04 Docker container, and
drives the drones with [cflib](https://github.com/bitcraze/crazyflie-lib-python).

Status: the four simulated drones connect and the lawnmower sweep runs end to end.
The position-log check passed on the first run (2026-10-20): each drone logged 158
samples, stayed in its own strip (x from its spawn x to spawn + 0.75 m), covered
y 0 to 4.01 m, and peaked at z 0.56 m against a 0.5 m command. This confirms
commanded positions share the world frame of the spawn positions in `sim/agents.txt`.

## Layout

| Folder | What is in it |
| --- | --- |
| `docker/` | `Dockerfile` (Ubuntu 22.04, Gazebo Garden, build prerequisites) and `run_container.sh`, which opens a shell with this repo mounted at `/work` |
| `sim/` | Build, launch and sweep the simulator |
| `flight/` | Scripts that fly drones, simulated or real |
| `analysis/` | Scripts that score logged flights |
| `tests/` | Automated tests for the analysis, the sweep geometry and the simulator patches |
| `docs/` | [Parameter sweep](docs/parameter-sweep.md): configs, position noise, ground truth, lag and speed. [Control loop](docs/control-loop.md): motor, thrust and mass scaling, step response |

| File | Purpose |
| --- | --- |
| `sim/build_crazysim.sh` | Clone and build CrazySim, install cflib from source, MuJoCo deps |
| `sim/versions.env` | The exact CrazySim and cflib commits the build script downloads |
| `sim/requirements.txt` | The exact Python package versions the build script installs |
| `sim/launch_headless.sh` | Start the sim with no viewer window (no X display needed) |
| `sim/run_sweep.sh` | Fly many configs with repeats, one log folder per run |
| `sim/agents.txt` | Four spawn positions, 1 m apart along x |
| `sim/apply_pose_patch.py` | Patches CrazySim: position noise, latency, dropout and rate, true-position logs, real-time pacing (applied by `launch_headless.sh`) |
| `sim/apply_motor_patch.py` | Patches CrazySim: motor lag, thrust and mass scales, and a `--ground-effect` crash fix (applied by `launch_headless.sh`) |
| `flight/lawnmower_path.py` | The sweep geometry (waypoints, height, spawn points), shared by flight and analysis |
| `flight/fly_lawnmower.py` | Simulated drones each sweep one strip of a 4 m x 4 m arena |
| `flight/fly_lawnmower_hw.py` | The same sweep on real Crazyflies, with pre-flight checks, a geofence and Ctrl-C landing; `--sim` is a dry run |
| `flight/fly_step_response.py` | Flies one drone through position steps, in the sim (`--sim`) or on hardware |
| `analysis/compare_runs.py` | Scores sweeps and compares configs (and, later, hardware runs) |
| `analysis/analyze_step.py` | Scores step responses: delay, rise time, overshoot, settling, hover thrust |

CrazySim and cflib are cloned into the repo root by the build script, and run outputs
(`logs/`, `runs/`, `runs_*/`) land there too. None of these are tracked (see
`.gitignore`). The scripts find the repo from their own location, so they can be started
from any folder.

## Branches

- `dev` is where work happens. Start from it, and commit to it directly or merge short
  feature branches into it.
- `main` is the last version known to work. It only changes through a pull request from
  `dev`, opened once `dev` has flown in the simulator. Merge it with a merge commit, not
  a squash, so the two branches keep sharing history.

```bash
git clone -b dev https://github.com/Sujjay02/CrazyFlies-Sim.git
git pull                 # later, to get the latest dev
```

## Setup

Host requirements: Docker, and your user in the `docker` group.

```bash
# 1. Build the image (once)
docker build --build-arg UID=$(id -u) --build-arg GID=$(id -g) -t crazysim:22.04 docker/

# 2. Open a shell in the container
bash docker/run_container.sh

# 3. Inside the container: clone and build CrazySim (takes a few minutes)
bash sim/build_crazysim.sh
```

## Run

All commands run from the repo root (`/work` in the container). Terminal 1, inside
the container:

```bash
bash sim/launch_headless.sh -m cf2x_T350 -f surg_four.txt
```

Optional physics flags, all off by default (from the CrazySim README):
`--sensor-noise --ground-effect --downwash --wind-speed <m/s> --turbulence <level>`.

Terminal 2, a second shell in the same container:

```bash
docker exec -it $(docker ps -q | head -n1) bash
python3 flight/fly_lawnmower.py
```

The script logs `logs/drone<i>.csv` (10 Hz position estimates) and prints a
per-drone summary. Drone i is at `udp://127.0.0.1:(19850 + i)`.

## Sweeps and scoring

```bash
bash sim/run_sweep.sh baseline            # one config, 3 runs, into runs/
python3 analysis/compare_runs.py          # table of mean +/- std per config
```

See [docs/parameter-sweep.md](docs/parameter-sweep.md) for all the configs and what the
columns mean, and [docs/control-loop.md](docs/control-loop.md) for the step response.

## Tests

```bash
python3 -m pip install -r tests/requirements.txt   # once, ideally in a virtual environment
python3 -m pytest
```

They take a few seconds and need no simulator or drones. GitHub runs them on every pull
request, and also checks that the pinned CrazySim still accepts the patches and that the
flight scripts load with the pinned cflib. They do not fly anything, so still fly a
baseline before `dev` goes to `main`.

## Pinned versions

`sim/versions.env` and `sim/requirements.txt` fix the versions of the main things the build
script downloads, so a later build gives the same simulator and firmware. A CrazySim or
cflib folder you already have is used as it is, with a warning if it is on another commit.

To upgrade, change the commit or version, build in a fresh clone, and check that a
baseline still flies at rtf 1.00 with the usual tracking error.

## Dry run of the hardware script

With a freshly started sim (the pre-flight check refuses to fly if the drones are still
parked where an earlier flight ended):

```bash
python3 flight/fly_lawnmower_hw.py --sim                     # four-drone sweep
python3 flight/fly_lawnmower_hw.py --sim --drones 0 --hover  # one drone, hover
```

## Notes

- `run_container.sh` uses `--rm`, so packages installed with `pip --user` inside
  the container disappear when it exits. Re-run `build_crazysim.sh` in a new
  container, or move those installs into the Dockerfile.
- The stock CrazySim MuJoCo launcher always opens a viewer window, which needs an
  X display. `launch_headless.sh` makes a copy without that flag.
- Snap Docker needs a `docker` group created manually
  (`sudo addgroup --system docker`) before non-root use.
- `fly_lawnmower.py` assumes commanded positions share the world frame of the spawn
  positions in `sim/agents.txt`. Confirmed from the logs on the first run (see Status).
