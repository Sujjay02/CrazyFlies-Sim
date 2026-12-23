#!/usr/bin/env python3
"""Single-drone position step response: the control-loop experiment.

The drone takes off, hovers, then is commanded through a series of position steps
(for example +0.4 m in x, hold, back, hold, repeated). The setpoint is streamed
directly to the firmware's position controller at 50 Hz, with no trajectory
smoothing, so the logged response shows the controller and the motors, not a planner.
Run the same script in CrazySim and on a real Crazyflie, then compare with
analyze_step.py: delay, rise time, overshoot, settling time, steady-state error and
hover thrust. Differences point at the control loop (motor lag, thrust gain, mass,
controller tuning) rather than at navigation or guidance.

Files written to the run folder (LOG_DIR if set, otherwise runs_step/<name>_<k>/):
  drone<i>.csv  t_s, x, y, z, wall_s     position estimate
  cmd.csv       wall_s, x, y, z, phase   the setpoint streamed (phase names the step)
  att.csv       wall_s, roll, pitch, thrust   attitude and the thrust command (PWM)
  vbat.csv      wall_s, vbat             battery voltage, twice a second
  meta.json     arguments, start state, battery, controller
If the flight is aborted, drone<i>.csv is moved to a failed/ subfolder, so
analyze_step.py counts it as a failed flight instead of scoring it.

Run on the HOST for real drones (the container cannot see the USB radio); inside the
container, with the sim running, for --sim:

    python3 flight/fly_step_response.py --sim                       # dry run in CrazySim
    python3 flight/fly_step_response.py --axis x                    # real drone 0, x steps
    python3 flight/fly_step_response.py --axis z --amp 0.3          # vertical steps

Same safety approach as fly_lawnmower_hw.py: pre-flight checks, geofence around the
arena, lands on Ctrl-C, lost link or any error, and stops the motors if the drone tips
over. Flown in CrazySim (2026-12-22) but not on hardware yet: keep a hand on Ctrl-C for
the first real flight. Start each --sim run with a fresh sim, or the pre-flight check
refuses because the drone is not at its start position.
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
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger
from cflib.utils.reset_estimator import reset_estimator

from lawnmower_path import ARENA, HEIGHT, spawn
from run_files import set_aside_logs

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root
SIM_BASE_PORT = 19850
# EDIT: radio channel and per-drone address, as in fly_lawnmower_hw.py.
HW_URI = "radio://0/80/2M/E7E7E7E7E{i}"
CONTROLLERS = {"pid": "1", "mellinger": "2"}   # firmware parameter stabilizer.controller
SETPOINT_HZ = 50.0
# Steps tilt the drone about 15 degrees. Past this it has tipped over: stop its motors.
CRASH_TILT_DEG = 60.0

ABORT = threading.Event()
CRASHED = threading.Event()   # tipped over: cut the motors instead of landing
ARGS = None
ORIGIN = (0.0, 0.0)
LATEST = {"pos": None}      # newest position estimate, written by the log callback


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--sim", action="store_true", help="CrazySim (udp URI, no battery check)")
    p.add_argument("--drone", type=int, default=0, help="drone index (default 0)")
    p.add_argument("--uri", help="override the drone's URI")
    p.add_argument("--origin", nargs=2, type=float, default=[0.0, 0.0], metavar=("X", "Y"),
                   help="arena corner in the Lighthouse frame, metres")
    p.add_argument("--axis", choices=["x", "y", "z"], default="x")
    p.add_argument("--amp", type=float, help="step size, metres (default 0.4, or 0.3 for z)")
    p.add_argument("--hold", type=float, default=3.0, help="seconds to hold each setpoint")
    p.add_argument("--cycles", type=int, default=3, help="number of out-and-back steps")
    p.add_argument("--controller", choices=sorted(CONTROLLERS), default="pid")
    p.add_argument("--log-ms", type=int, default=20, help="position log period, ms")
    p.add_argument("--margin", type=float, default=0.4, help="geofence margin, metres")
    p.add_argument("--start-tol", type=float, default=0.25)
    p.add_argument("--min-vbat", type=float, default=3.8)
    p.add_argument("--name", help="run folder prefix (default stepsim / stephw)")
    p.add_argument("--yes", action="store_true", help="skip the take-off prompt")
    a = p.parse_args()
    if a.amp is None:
        a.amp = 0.3 if a.axis == "z" else 0.4
    if a.amp <= 0 or a.hold <= 0 or a.cycles < 1:
        p.error("--amp and --hold must be positive and --cycles at least 1")
    return a


def outside_fence(x, y, z):
    ox, oy = ORIGIN
    m = ARGS.margin
    zmax = HEIGHT + (ARGS.amp if ARGS.axis == "z" else 0.0) + 0.4
    return not (ox - m <= x <= ox + ARENA + m and oy - m <= y <= oy + ARENA + m
                and -0.15 <= z <= zmax)


def wait(seconds):
    """Sleep, but return early (True) if an abort was requested."""
    return ABORT.wait(seconds)


def read_samples(scf, variables, n, period_ms=50):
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


def open_csv(run_dir, name, header):
    f = open(os.path.join(run_dir, name), "w", newline="")
    w = csv.writer(f)
    w.writerow(header)
    return f, w


def add_log(scf, name, period_ms, variables, on_row):
    """variables: list of (log name, type). on_row(timestamp_ms, dict). Returns the
    LogConfig, or None (with a warning) if the firmware refuses it."""
    try:
        cfg = LogConfig(name=name, period_in_ms=period_ms)
        for v, t in variables:
            cfg.add_variable(v, t)
        scf.cf.log.add_config(cfg)
        cfg.data_received_cb.add_callback(lambda ts, data, _c: on_row(ts, data))
        cfg.error_cb.add_callback(lambda c, msg: print(f"  log '{c.name}': {msg}"))
        cfg.start()
        return cfg
    except Exception as e:
        print(f"  warning: could not log '{name}' ({e}); continuing without it")
        return None


def make_run_dir(name):
    env = os.environ.get("LOG_DIR")
    if env:
        os.makedirs(env, exist_ok=True)
        return env
    base = os.path.join(ROOT, "runs_step")
    os.makedirs(base, exist_ok=True)
    used = [int(m.group(1)) for d in os.listdir(base)
            if (m := re.fullmatch(re.escape(name) + r"_(\d+)", d))]
    d = os.path.join(base, f"{name}_{max(used, default=0) + 1}")
    os.makedirs(d)
    return d


def step_plan():
    """List of (phase, offset in metres along the axis, seconds to hold)."""
    plan = [("hover", 0.0, ARGS.hold / 2 + 1.0)]
    for k in range(ARGS.cycles):
        plan.append((f"out{k + 1}", ARGS.amp, ARGS.hold))
        plan.append((f"back{k + 1}", 0.0, ARGS.hold))
    return plan


def fly(scf, run_dir, start):
    cf = scf.cf
    idx = ARGS.drone
    axis_i = "xyz".index(ARGS.axis)
    files = []

    f_est, w_est = open_csv(run_dir, f"drone{idx}.csv", ["t_s", "x", "y", "z", "wall_s"])
    f_att, w_att = open_csv(run_dir, "att.csv", ["wall_s", "roll", "pitch", "thrust"])
    f_bat, w_bat = open_csv(run_dir, "vbat.csv", ["wall_s", "vbat"])
    f_cmd, w_cmd = open_csv(run_dir, "cmd.csv", ["wall_s", "x", "y", "z", "phase"])
    files = [f_est, f_att, f_bat, f_cmd]

    def on_est(ts, d):
        x, y, z = d["stateEstimate.x"], d["stateEstimate.y"], d["stateEstimate.z"]
        LATEST["pos"] = (x, y, z)
        if f_est.closed:   # a last packet can arrive after logging stopped
            return
        w_est.writerow([ts / 1000.0, x, y, z, f"{time.time():.4f}"])
        f_est.flush()
        if outside_fence(x, y, z) and not ABORT.is_set():
            print(f"GEOFENCE: ({x:.2f}, {y:.2f}, {z:.2f}): landing")
            ABORT.set()

    def on_att(ts, d):
        roll, pitch = d["stabilizer.roll"], d["stabilizer.pitch"]
        if not f_att.closed:
            w_att.writerow([f"{time.time():.4f}", roll, pitch, d["stabilizer.thrust"]])
        if max(abs(roll), abs(pitch)) > CRASH_TILT_DEG and not CRASHED.is_set():
            print(f"CRASH: roll {roll:.0f}, pitch {pitch:.0f} degrees: stopping motors")
            CRASHED.set()
            ABORT.set()

    cfgs = [
        add_log(scf, "est", ARGS.log_ms,
                [("stateEstimate.x", "float"), ("stateEstimate.y", "float"),
                 ("stateEstimate.z", "float")], on_est),
        add_log(scf, "att", 50,
                [("stabilizer.roll", "float"), ("stabilizer.pitch", "float"),
                 ("stabilizer.thrust", "float")], on_att),
        add_log(scf, "bat", 500, [("pm.vbat", "float")],
                lambda ts, d: f_bat.closed or w_bat.writerow([f"{time.time():.4f}", d["pm.vbat"]])),
    ]

    landed = False

    def land():
        nonlocal landed
        if landed:
            return
        landed = True
        try:
            if CRASHED.is_set():
                cf.commander.send_stop_setpoint()
                cf.high_level_commander.stop()
                return
            cf.commander.send_notify_setpoint_stop()
            cf.high_level_commander.land(0.0, 2.0)
            time.sleep(2.5)
            cf.high_level_commander.stop()
        except Exception as e:
            print(f"  land command failed: {e}")

    try:
        cf.param.set_value("stabilizer.controller", CONTROLLERS[ARGS.controller])
        cf.param.set_value("commander.enHighLevel", "1")
        time.sleep(0.2)
        cf.high_level_commander.takeoff(HEIGHT, 2.0)
        if wait(3.5):
            return
        # Where the drone actually is now: step relative to this point.
        samples = LATEST["pos"]
        if samples is None:
            raise RuntimeError("no position estimate after take-off")
        base = list(samples)
        base[2] = HEIGHT if ARGS.axis != "z" else base[2]
        print(f"Hover reference ({base[0]:.2f}, {base[1]:.2f}, {base[2]:.2f}); stepping "
              f"{ARGS.amp:g} m along {ARGS.axis}, {ARGS.cycles} cycles")

        period = 1.0 / SETPOINT_HZ
        for phase, off, hold in step_plan():
            sp = list(base)
            sp[axis_i] += off
            t_end = time.perf_counter() + hold
            nxt = time.perf_counter()
            while time.perf_counter() < t_end and not ABORT.is_set():
                cf.commander.send_position_setpoint(sp[0], sp[1], sp[2], 0.0)
                w_cmd.writerow([f"{time.time():.4f}", sp[0], sp[1], sp[2], phase])
                nxt += period
                time.sleep(max(0.0, nxt - time.perf_counter()))
            if ABORT.is_set():
                break
        land()
    except Exception:
        ABORT.set()
        raise
    finally:
        land()
        for c in cfgs:
            if c is not None:
                try:
                    c.stop()
                except Exception:
                    pass
        for f in files:
            f.close()


def main():
    global ARGS, ORIGIN
    ARGS = parse_args()
    ORIGIN = tuple(ARGS.origin)
    if not 0 <= ARGS.drone < 4:
        raise SystemExit("--drone must be 0..3")
    uri = ARGS.uri or (f"udp://127.0.0.1:{SIM_BASE_PORT + ARGS.drone}" if ARGS.sim
                       else HW_URI.format(i=ARGS.drone))
    name = ARGS.name or ("stepsim" if ARGS.sim else "stephw")

    signal.signal(signal.SIGINT, lambda *_: (print("\nCtrl-C: landing"), ABORT.set()))
    cflib.crtp.init_drivers()

    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=os.path.join(ROOT, "cache"))) as scf:
        scf.cf.connection_lost.add_callback(
            lambda u, msg: (print(f"LINK LOST: {msg}"), ABORT.set()))
        reset_estimator(scf)

        s = read_samples(scf, ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z"], 10)
        xs, ys, zs = zip(*s)
        spread = max(max(v) - min(v) for v in (xs, ys, zs))
        start = (statistics.median(xs), statistics.median(ys), statistics.median(zs))
        ex, ey = spawn(ARGS.drone)
        expected = (ORIGIN[0] + ex, ORIGIN[1] + ey)
        off = math.hypot(start[0] - expected[0], start[1] - expected[1])
        vbat = None
        if not ARGS.sim:
            try:
                vbat = read_samples(scf, ["pm.vbat"], 3)[-1][0]
            except Exception as e:
                print(f"  could not read battery ({e})")

        problems = []
        if spread > 0.05:
            problems.append(f"estimate not settled (moved {spread * 100:.1f} cm in 1 s)")
        if off > ARGS.start_tol:
            problems.append(f"start ({start[0]:.2f}, {start[1]:.2f}) is {off:.2f} m from "
                            f"expected ({expected[0]:.2f}, {expected[1]:.2f})")
        if not ARGS.sim and vbat is None:
            problems.append("battery voltage unknown")
        elif vbat is not None and vbat < ARGS.min_vbat:
            problems.append(f"battery {vbat:.2f} V is below {ARGS.min_vbat:.2f} V")
        v = f"{vbat:.2f} V" if vbat is not None else "n/a"
        print(f"Pre-flight: start ({start[0]:.2f}, {start[1]:.2f}, {start[2]:.2f}), "
              f"battery {v}, settled to {spread * 100:.1f} cm")
        if problems:
            for pr in problems:
                print(f"  PROBLEM: {pr}")
            print("Not flying.")
            return 2

        if not (ARGS.yes or ARGS.sim):
            input(f"\nDrone {ARGS.drone}: {ARGS.cycles} x {ARGS.amp:g} m steps along "
                  f"{ARGS.axis}. Area clear? Enter to take off, Ctrl-C to abort: ")
            if ABORT.is_set():
                return 1

        run_dir = make_run_dir(name)
        with open(os.path.join(run_dir, "meta.json"), "w") as fh:
            json.dump({"args": vars(ARGS), "uri": uri, "start": start, "vbat": vbat,
                       "plan": step_plan(), "time": time.strftime("%Y-%m-%d %H:%M:%S")},
                      fh, indent=2)
        print(f"Logging to {run_dir}")
        try:
            fly(scf, run_dir, start)
        except Exception:
            print(f"Flight FAILED: log moved to {set_aside_logs(run_dir)}, not scored.")
            raise
        # Read the flag before disconnecting: a link lost after landing is not an abort.
        aborted = ABORT.is_set()

    if aborted:
        print(f"Run was ABORTED: log moved to {set_aside_logs(run_dir)}, not scored.")
        return 1
    print("Done. Score with: python3 analysis/analyze_step.py")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
