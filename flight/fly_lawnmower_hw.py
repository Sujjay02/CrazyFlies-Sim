#!/usr/bin/env python3
"""Fly the lawnmower sweep (or a plain hover) on real Crazyflies with Lighthouse
positioning, and log it in the same CSV format as the simulated runs, so that
compare_runs.py can score it next to them.

The sweep geometry comes from lawnmower_path.py, shared with the sim script
(fly_lawnmower.py), so sim and hardware fly the same path. Logs go to
runs/<name>_<k>/drone<i>.csv with columns t_s, x, y, z, wall_s. A full four-drone
sweep is saved as runs/hw_<k>, which compare_runs.py reports as config "hw".
Anything else (single drone, hover, sim dry run) gets a different name so it
never gets mixed into the "hw" row. If a flight is aborted, its drone<i>.csv files are
moved to a failed/ subfolder, so compare_runs.py skips it.

Each run also gets power<i>.csv, with columns t_s, wall_s, phase, thrust, m1..m4, vbat:
the controller's thrust command, the PWM each motor gets, and the battery voltage. A
--drain flight hovers until the battery is low, to measure thrust against voltage. It
is saved under runs_battery/, and analysis/analyze_battery.py fits it.

Run on the HOST, not in the Docker container (the container cannot see the
Crazyradio USB dongle):

    pip install cflib            # in a venv, once
    python3 flight/fly_lawnmower_hw.py --sim                  # dry run against CrazySim
    python3 flight/fly_lawnmower_hw.py --drones 0 --hover     # first real flight
    python3 flight/fly_lawnmower_hw.py --drones 0             # one drone, full sweep
    python3 flight/fly_lawnmower_hw.py                        # all four, full sweep
    python3 flight/fly_lawnmower_hw.py --drones 0 --drain     # hover until the battery is low

Before the first real flight:
  * Give each Crazyflie its own radio address and the same channel (cfclient,
    Connect > Configure), then put them in HW_URIS below or pass --uris.
  * Calibrate the Lighthouse base stations (cfclient, Lighthouse tab) and decide
    where the arena corner (0, 0) sits in that frame: pass it as --origin X Y.
    The arena is ARENA x ARENA metres (4 x 4) starting at the origin, and drone i
    starts at origin + (i, 0), as in the sim.
  * Check the area is clear. Ctrl-C lands every drone.

Safety built in: pre-flight checks (estimate settled, near the expected start,
battery), a geofence around the arena that lands all drones if any leaves it, crash
detection (a drone that tips over has its motors stopped and the others land), a
lost-link handler, Ctrl-C = land all, and a low-battery landing. When a drone's voltage
stays below --land-vbat for LOW_BATT_S seconds, a hovering drone lands on its own and a
sweep lands everyone. The firmware switches itself off, in the air too, after 5 s below
3.0 V, so --land-vbat cannot be set below 3.1. If the voltage readings stop, everyone
lands. The low-battery landing has only been tested in CrazySim, so keep a hand near
Ctrl-C.
"""
import argparse
import csv
import json
import math
import os
import re
import signal
import statistics
import threading
import time

import cflib.crtp
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.swarm import CachedCfFactory, Swarm
from cflib.crazyflie.syncLogger import SyncLogger
from cflib.positioning.position_hl_commander import PositionHlCommander

from lawnmower_path import ARENA, HEIGHT, N_DRONES, VELOCITY, spawn, strip_waypoints
from run_files import set_aside_logs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root

# EDIT: radio channel and per-drone address. Each drone needs a unique address.
HW_URIS = [f"radio://0/80/2M/E7E7E7E7E{i}" for i in range(N_DRONES)]
SIM_URIS = [f"udp://127.0.0.1:{19850 + i}" for i in range(N_DRONES)]

# The sweep needs little tilt. Past this a drone has tipped over: stop its motors.
CRASH_TILT_DEG = 60.0

LOW_BATT_S = 2.0        # voltage must stay low this long: ignores dips from hard moves
STALE_VBAT_S = 3.0      # no voltage reading for this long: land
MIN_LAND_VBAT = 3.1     # the firmware shuts down after 5 s below 3.0 V
HOVER_SETTLE_S = 3.0    # wait after take-off before the hover counts as steady
DRAIN_MAX_S = 900.0     # default time limit of a --drain hover

ABORT = threading.Event()   # set by Ctrl-C, geofence, lost link or an error: land everyone
SCFS = {}                   # drone index -> connected SyncCrazyflie
CRASHED = set()             # indices of drones that tipped over (motors stopped)
LOW_BATT = set()            # indices of drones whose battery is low
PHASE = {}                  # drone index -> what it is doing, logged in power<i>.csv
LAST_VBAT = {}              # drone index -> time of its latest voltage reading
PRE = {}                    # drone index -> pre-flight readings
ARGS = None
ORIGIN = (0.0, 0.0)


def outside_fence(x, y, z):
    ox, oy = ORIGIN
    m = ARGS.margin
    return not (ox - m <= x <= ox + ARENA + m
                and oy - m <= y <= oy + ARENA + m
                and -0.15 <= z <= HEIGHT + 0.5)


def watcher():
    """Once ABORT is set, command every drone to land right away (the flight threads
    also land when they notice the flag, which is harmless)."""
    ABORT.wait()
    for idx, scf in list(SCFS.items()):
        if idx in CRASHED:
            continue
        try:
            scf.cf.high_level_commander.land(0.0, 2.0)
        except Exception as e:  # link may already be gone
            print(f"  drone {idx}: land command failed: {e}")


def read_samples(scf, variables, n, period_ms=100):
    cfg = LogConfig(name="pre", period_in_ms=period_ms)
    for v in variables:
        cfg.add_variable(v, "float")
    out = []
    with SyncLogger(scf, cfg) as lg:
        for _t, data, _l in lg:
            out.append([data[v] for v in variables])
            if len(out) >= n:
                break
    return out


def preflight(scf, idx):
    scf.cf.connection_lost.add_callback(
        lambda uri, msg: (print(f"LINK LOST drone {idx}: {msg}"), ABORT.set()))
    SCFS[idx] = scf

    s = read_samples(scf, ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z"], 10)
    xs, ys, zs = zip(*s)
    spread = max(max(v) - min(v) for v in (xs, ys, zs))
    start = (statistics.median(xs), statistics.median(ys))
    ex, ey = spawn(idx)
    expected = (ORIGIN[0] + ex, ORIGIN[1] + ey)
    off = math.hypot(start[0] - expected[0], start[1] - expected[1])

    vbat = None
    if not ARGS.sim:
        try:
            vbat = read_samples(scf, ["pm.vbat"], 3)[-1][0]
        except Exception as e:
            print(f"  drone {idx}: could not read battery ({e})")

    problems = []
    if spread > 0.05:
        problems.append(f"estimate not settled (moved {spread * 100:.1f} cm in 1 s)")
    if off > ARGS.start_tol:
        problems.append(f"estimated start ({start[0]:.2f}, {start[1]:.2f}) is {off:.2f} m "
                        f"from the expected ({expected[0]:.2f}, {expected[1]:.2f})")
    if vbat is None and not ARGS.sim:
        problems.append("battery voltage unknown")
    elif vbat is not None and vbat < ARGS.min_vbat:
        problems.append(f"battery {vbat:.2f} V is below {ARGS.min_vbat:.2f} V")
    PRE[idx] = {"start": start, "expected": expected, "vbat": vbat,
                "settle_cm": spread * 100, "problems": problems}


def stop_motors(scf, idx):
    try:
        scf.cf.commander.send_stop_setpoint()
        scf.cf.high_level_commander.stop()
    except Exception as e:
        print(f"  drone {idx}: stop command failed: {e}")


def start_logging(scf, idx, run_dir):
    f = open(os.path.join(run_dir, f"drone{idx}.csv"), "w", newline="")
    w = csv.writer(f)
    w.writerow(["t_s", "x", "y", "z", "wall_s"])
    cfg = LogConfig(name="pos", period_in_ms=ARGS.log_ms)
    for v in ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
              "stabilizer.roll", "stabilizer.pitch"):
        cfg.add_variable(v, "float")

    def on_data(timestamp, data, _logconf):
        x, y, z = (data["stateEstimate.x"], data["stateEstimate.y"],
                   data["stateEstimate.z"])
        if f.closed:   # a last packet can arrive after logging stopped
            return
        w.writerow([timestamp / 1000.0, x, y, z, f"{time.time():.4f}"])
        f.flush()
        roll, pitch = data["stabilizer.roll"], data["stabilizer.pitch"]
        if max(abs(roll), abs(pitch)) > CRASH_TILT_DEG and idx not in CRASHED:
            print(f"CRASH: drone {idx}: roll {roll:.0f}, pitch {pitch:.0f} degrees: "
                  "stopping its motors, landing the others")
            CRASHED.add(idx)
            stop_motors(scf, idx)
            ABORT.set()
        if outside_fence(x, y, z) and not ABORT.is_set():
            print(f"GEOFENCE: drone {idx} at ({x:.2f}, {y:.2f}, {z:.2f}): landing all")
            ABORT.set()
        if time.time() - LAST_VBAT[idx] > STALE_VBAT_S and not ABORT.is_set():
            print(f"BATTERY: no voltage from drone {idx} for {STALE_VBAT_S:.0f} s: landing all")
            ABORT.set()

    LAST_VBAT[idx] = time.time()
    scf.cf.log.add_config(cfg)
    cfg.data_received_cb.add_callback(on_data)
    cfg.start()
    return f, cfg


def start_power_logging(scf, idx, run_dir):
    """Log thrust command, motor PWM and battery voltage together, and watch for a low
    battery. One log block, so thrust and voltage come from the same instant."""
    f = open(os.path.join(run_dir, f"power{idx}.csv"), "w", newline="")
    w = csv.writer(f)
    w.writerow(["t_s", "wall_s", "phase", "thrust", "m1", "m2", "m3", "m4", "vbat"])
    cfg = LogConfig(name="power", period_in_ms=ARGS.power_ms)
    cfg.add_variable("stabilizer.thrust", "float")
    for m in range(1, 5):
        cfg.add_variable(f"motor.m{m}", "uint16_t")
    cfg.add_variable("pm.vbat", "float")
    low_since = None

    def on_data(timestamp, data, _logconf):
        nonlocal low_since
        if f.closed:   # a last packet can arrive after logging stopped
            return
        v = data["pm.vbat"]
        LAST_VBAT[idx] = time.time()
        w.writerow([timestamp / 1000.0, f"{time.time():.4f}", PHASE.get(idx, "ground"),
                    data["stabilizer.thrust"], *(data[f"motor.m{m}"] for m in range(1, 5)), v])
        f.flush()
        if v >= ARGS.land_vbat:
            low_since = None
            return
        if low_since is None:
            low_since = timestamp
        if timestamp - low_since >= LOW_BATT_S * 1000 and idx not in LOW_BATT:
            LOW_BATT.add(idx)
            if ARGS.hover:
                print(f"LOW BATTERY: drone {idx} at {v:.2f} V: landing it")
            else:
                print(f"LOW BATTERY: drone {idx} at {v:.2f} V: landing all")
                ABORT.set()

    scf.cf.log.add_config(cfg)
    cfg.data_received_cb.add_callback(on_data)
    cfg.start()
    return f, cfg


def hover(idx):
    """Hold position until the time is up, the battery is low or everyone must land."""
    t_start = time.time()
    while not ABORT.is_set() and idx not in LOW_BATT:
        elapsed = time.time() - t_start
        if elapsed >= ARGS.hover_s:
            if ARGS.drain:
                print(f"  drone {idx}: time limit reached before the battery was low, landing")
            break
        if elapsed >= HOVER_SETTLE_S:
            PHASE[idx] = "hover"
        time.sleep(0.1)
    PHASE[idx] = "landing"


def fly(scf, idx, run_dir):
    logs = [start_logging(scf, idx, run_dir)]
    try:
        logs.append(start_power_logging(scf, idx, run_dir))
        if ABORT.is_set():
            return
        sx, sy = PRE[idx]["start"]   # where the drone really is, in the Lighthouse frame
        with PositionHlCommander(
            scf, x=sx, y=sy, z=0.0,
            default_velocity=VELOCITY, default_height=HEIGHT,
        ) as pc:
            if ARGS.hover:
                hover(idx)
            else:
                PHASE[idx] = "sweep"
                for (x, y) in strip_waypoints(idx):
                    if ABORT.is_set():
                        break
                    pc.go_to(x + ORIGIN[0], y + ORIGIN[1])
                PHASE[idx] = "landing"
            time.sleep(0.5)
            if idx in CRASHED:
                stop_motors(scf, idx)
                pc._is_flying = False   # keep it from flying a landing on exit
    except Exception:
        ABORT.set()   # one drone failing lands the others
        raise
    finally:
        for f, cfg in logs:
            cfg.stop()
            f.close()


def summarize(run_dir, drones):
    print(f"\nPer-drone summary from {run_dir} (metres):")
    for i in drones:
        with open(os.path.join(run_dir, f"drone{i}.csv")) as fh:
            rows = list(csv.DictReader(fh))
        if not rows:
            print(f"  drone {i}: NO DATA LOGGED")
            continue
        xs = [float(r["x"]) for r in rows]
        ys = [float(r["y"]) for r in rows]
        zs = [float(r["z"]) for r in rows]
        print(f"  drone {i}: {len(rows)} samples, "
              f"x [{min(xs):.2f}, {max(xs):.2f}], "
              f"y [{min(ys):.2f}, {max(ys):.2f}], max z {max(zs):.2f}")


def next_run_dir(name, parent):
    base = os.path.join(ROOT, parent)
    os.makedirs(base, exist_ok=True)
    used = [int(m.group(1)) for d in os.listdir(base)
            if (m := re.fullmatch(re.escape(name) + r"_(\d+)", d))]
    d = os.path.join(base, f"{name}_{max(used, default=0) + 1}")
    os.makedirs(d)
    return d


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--sim", action="store_true",
                   help="dry run against CrazySim (udp URIs, no battery check, no prompt)")
    p.add_argument("--drones", default=",".join(str(i) for i in range(N_DRONES)),
                   help="drone indices to fly, e.g. 0 or 0,1 (default: all four)")
    p.add_argument("--uris", help=f"{N_DRONES} comma-separated URIs for drones 0..{N_DRONES - 1}")
    p.add_argument("--origin", nargs=2, type=float, default=[0.0, 0.0], metavar=("X", "Y"),
                   help="arena corner in the Lighthouse frame, metres (default 0 0)")
    p.add_argument("--hover", action="store_true", help="take off, hover, land (no sweep)")
    p.add_argument("--hover-s", type=float, help="hover time, seconds (default 30; with --drain, a time limit of "
                        f"{DRAIN_MAX_S:.0f})")
    p.add_argument("--drain", action="store_true",
                   help="hover until the battery is low, to measure thrust against voltage")
    p.add_argument("--land-vbat", type=float, default=3.3,
                   help="land when the battery stays below this many volts in flight")
    p.add_argument("--power-ms", type=int,
                   help="thrust and battery log period, ms (default 100 for a hover, 500 "
                        "for a sweep to keep the radio free)")
    p.add_argument("--log-ms", type=int, default=100, help="position log period, ms")
    p.add_argument("--margin", type=float, default=0.4,
                   help="geofence margin outside the arena, metres")
    p.add_argument("--start-tol", type=float, default=0.25,
                   help="max distance between estimated and expected start, metres")
    p.add_argument("--min-vbat", type=float, default=3.8, help="minimum battery volts to fly")
    p.add_argument("--name", help="run folder prefix (default: hw for a full sweep)")
    p.add_argument("--yes", action="store_true", help="skip the take-off confirmation")
    a = p.parse_args()
    a.hover = a.hover or a.drain
    if a.hover_s is None:
        a.hover_s = DRAIN_MAX_S if a.drain else 30.0
    if a.power_ms is None:
        a.power_ms = 100 if a.hover else 500
    if a.land_vbat < MIN_LAND_VBAT:
        p.error(f"--land-vbat must be at least {MIN_LAND_VBAT}: the firmware shuts down, "
                "even in flight, after 5 s below 3.0 V")
    return a


def main():
    global ARGS, ORIGIN
    ARGS = parse_args()
    ORIGIN = tuple(ARGS.origin)
    drones = sorted({int(s) for s in ARGS.drones.split(",")})
    if not drones or any(i < 0 or i >= N_DRONES for i in drones):
        raise SystemExit(f"--drones must be indices in 0..{N_DRONES - 1}")

    if ARGS.sim:
        all_uris = SIM_URIS
    else:
        all_uris = ARGS.uris.split(",") if ARGS.uris else HW_URIS
    if len(all_uris) != N_DRONES:
        raise SystemExit(f"need {N_DRONES} URIs, got {len(all_uris)}")
    uris = {i: all_uris[i] for i in drones}

    full_sweep = (not ARGS.hover) and drones == list(range(N_DRONES))
    name = ARGS.name or ("simtest" if ARGS.sim else "hw" if full_sweep else "hwtest")
    parent = "runs"
    if ARGS.drain:   # kept apart, so compare_runs.py does not score it as a sweep
        name, parent = ARGS.name or ("sim" if ARGS.sim else "hw"), "runs_battery"

    signal.signal(signal.SIGINT, lambda *_: (print("\nCtrl-C: landing all"), ABORT.set()))
    threading.Thread(target=watcher, daemon=True).start()

    cflib.crtp.init_drivers()
    factory = CachedCfFactory(rw_cache=os.path.join(ROOT, "cache"))
    with Swarm(list(uris.values()), factory=factory) as swarm:
        swarm.reset_estimators()
        swarm.parallel_safe(preflight, args_dict={u: [i] for i, u in uris.items()})

        print("\nPre-flight:")
        bad = False
        for i in drones:
            r = PRE[i]
            v = f"{r['vbat']:.2f} V" if r["vbat"] is not None else "n/a"
            print(f"  drone {i}: start ({r['start'][0]:.2f}, {r['start'][1]:.2f}), "
                  f"battery {v}, settled to {r['settle_cm']:.1f} cm")
            for pr in r["problems"]:
                print(f"    PROBLEM: {pr}")
                bad = True
        if bad:
            print("\nNot flying. Fix the problems above and rerun.")
            return 2

        what = f"hover {ARGS.hover_s:.0f} s" if ARGS.hover else "lawnmower sweep"
        if ARGS.drain:
            what = (f"hover until below {ARGS.land_vbat:.2f} V "
                    f"(at most {ARGS.hover_s:.0f} s)")
        if not (ARGS.yes or ARGS.sim):
            input(f"\nDrones {drones}: {what}, arena origin {ORIGIN}. Area clear? "
                  "Enter to take off, Ctrl-C to land: ")
            if ABORT.is_set():
                return 1

        run_dir = next_run_dir(name, parent)
        with open(os.path.join(run_dir, "meta.json"), "w") as fh:
            json.dump({"args": vars(ARGS), "uris": uris, "origin": ORIGIN,
                       "pre": PRE, "time": time.strftime("%Y-%m-%d %H:%M:%S")},
                      fh, indent=2, default=str)
        print(f"Logging to {run_dir}")
        try:
            swarm.parallel_safe(fly, args_dict={u: [i, run_dir] for i, u in uris.items()})
        except Exception:
            print(f"\nFlight FAILED: logs moved to {set_aside_logs(run_dir)}, not scored.")
            raise
        # Read the flag before disconnecting: a link lost after landing is not an abort.
        aborted = ABORT.is_set()

    log_dir = set_aside_logs(run_dir) if aborted else run_dir
    summarize(log_dir, drones)
    if aborted:
        print("\nRun was ABORTED (Ctrl-C, geofence, crash, low battery or lost link): its "
              "position logs are in failed/, so it will not be scored.")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
