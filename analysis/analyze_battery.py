#!/usr/bin/env python3
"""Fit hover thrust command against battery voltage from --drain flights.

Reads runs_battery/<name>_<k>/power<i>.csv, written by
`fly_lawnmower_hw.py --drain`, and uses only the steady hover part. For each drone it
fits a straight line

    thrust command = T38 + slope * (V - 3.8)

and turns it into the CF_THRUST_SCALE that makes the simulated drone need the same hover
command at that voltage. Use those to replace the thrust90 and thrust80 placeholders in
sim/run_sweep.sh.

How to read it:
  * Voltage is measured under load, in hover. It reads lower than a resting battery.
  * thrust is what the controller asks for. pwm is what the motors get. Stock brushed
    Crazyflie firmware corrects the PWM for battery voltage between the two, so expect
    pwm to climb as the battery drains and thrust to climb much less. CF_THRUST_SCALE
    comes from thrust, because the simulated firmware has no such correction.
  * Hover thrust depends on mass as well as on the battery. Weigh the drone with its
    battery and decks and pass --mass-g, or any extra mass is counted as lost thrust.
  * Samples are reduced to medians over WINDOW_S seconds before fitting. Fitting the raw
    samples would flatten the slope, because the voltage readings are noisy.

Usage:  python3 analysis/analyze_battery.py [runs_battery_dir] [--name hw] [--mass-g 38.2]
Writes battery_windows.csv (the fitted points) and battery_fit.csv into that folder.
"""
import argparse
import csv
import glob
import os
import re
import sys
from collections import defaultdict

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root

WINDOW_S = 5.0        # one fitted point per this many seconds of hover
MIN_SAMPLES = 5       # fewer readings than this in a window: drop it
MIN_SPAN_V = 0.3      # narrower voltage range than this: no fit
V_REF = 3.8           # voltage the intercept is quoted at
PWM_MAX = 65535.0
SATURATED = 0.98      # a motor above this share of full PWM has no thrust left to give

# Simulated cf2x_T350 (drone-models params.toml). The simulated hover command follows
# from these two, and matches the logged baseline value of about 33838.
SIM_MASS_G = 37.9
SIM_THRUST_MAX_N = 0.18   # per motor
SIM_HOVER = SIM_MASS_G / 1000 * 9.81 / 4 / SIM_THRUST_MAX_N * PWM_MAX


def load_windows(path):
    """Median (time, voltage, thrust, mean motor PWM, highest motor PWM) per window."""
    with open(path) as fh:
        rows = [r for r in csv.DictReader(fh) if r["phase"] == "hover" and r["vbat"]]
    if not rows:
        return []
    t = np.array([float(r["t_s"]) for r in rows])
    v = np.array([float(r["vbat"]) for r in rows])
    thrust = np.array([float(r["thrust"]) for r in rows])
    motors = np.array([[float(r[f"m{m}"]) for m in range(1, 5)] for r in rows])
    window = ((t - t[0]) // WINDOW_S).astype(int)
    out = []
    for k in np.unique(window):
        m = window == k
        if m.sum() >= MIN_SAMPLES:
            out.append({"t_s": float(np.median(t[m]) - t[0]), "vbat": float(np.median(v[m])),
                        "thrust": float(np.median(thrust[m])),
                        "pwm": float(np.median(motors[m].mean(axis=1))),
                        "pwm_max": float(np.median(motors[m].max(axis=1)))})
    return out


def fit_line(points, key):
    """Least squares through (vbat - V_REF, key): value at V_REF, slope, rms residual."""
    x = np.array([p["vbat"] for p in points]) - V_REF
    y = np.array([p[key] for p in points])
    slope, at_ref = np.polyfit(x, y, 1)
    return float(at_ref), float(slope), float(np.std(y - (at_ref + slope * x)))


def span(points):
    volts = [p["vbat"] for p in points]
    return max(volts) - min(volts)


def write_csv(path, rows):
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def report(label, runs, mass_g):
    """Fit and print one drone. runs: run number -> windows. Returns a row, or None."""
    points = [p for windows in runs.values() for p in windows]
    lo, hi = min(p["vbat"] for p in points), max(p["vbat"] for p in points)
    print(f"\n{label}: {len(runs)} flight(s), {len(points)} points, {lo:.2f} to {hi:.2f} V")
    if hi - lo < MIN_SPAN_V:
        print(f"  NOT FITTED: needs at least {MIN_SPAN_V} V of range. Hover for longer.")
        return None
    thrust, slope, rms = fit_line(points, "thrust")
    pwm, pwm_slope, _ = fit_line(points, "pwm")
    print(f"  thrust command {thrust:.0f} at {V_REF} V, {slope:+.0f} per volt "
          f"({slope / thrust:+.1%} per volt), points scatter {rms:.0f} around the line")
    print(f"  motor PWM      {pwm:.0f} at {V_REF} V, {pwm_slope:+.0f} per volt "
          f"({pwm_slope / pwm:+.1%} per volt)")
    fits = [fit_line(w, "thrust")[1] for w in runs.values()
            if len(w) >= 3 and span(w) >= MIN_SPAN_V]
    if len(fits) > 1:
        print(f"  slope flight by flight: {', '.join(f'{s:+.0f}' for s in fits)} per volt")
    else:
        print("  only one flight covers enough range: repeat it to see how much the slope varies")
    n_sat = sum(p["pwm_max"] > SATURATED * PWM_MAX for p in points)
    if n_sat:
        print(f"  WARNING: a motor was at full PWM in {n_sat} of {len(points)} points")

    print(f"  {'volts':>7}{'thrust':>9}{'CF_THRUST_SCALE':>18}")
    for v in np.arange(np.ceil(lo * 10 - 1e-6), np.floor(hi * 10 + 1e-6) + 1) / 10:
        command = thrust + slope * (v - V_REF)
        scale = SIM_HOVER / command * mass_g / SIM_MASS_G
        print(f"  {v:>7.1f}{command:>9.0f}{scale:>18.3f}")
    return {"drone": label, "flights": len(runs), "points": len(points),
            "vbat_min": lo, "vbat_max": hi, "v_ref": V_REF, "thrust_at_ref": thrust,
            "thrust_per_v": slope, "thrust_rms": rms, "pwm_at_ref": pwm,
            "pwm_per_v": pwm_slope, "mass_g": mass_g,
            "thrust_scale_at_ref": SIM_HOVER / thrust * mass_g / SIM_MASS_G}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("runs_dir", nargs="?", default=os.path.join(ROOT, "runs_battery"))
    ap.add_argument("--name", help="only flights with this folder prefix, e.g. hw")
    ap.add_argument("--mass-g", type=float,
                    help="weighed take-off mass, grams (use one drone's flights at a time)")
    args = ap.parse_args()

    drones, all_windows = defaultdict(dict), []
    for path in sorted(glob.glob(os.path.join(args.runs_dir, "*_*", "power*.csv"))):
        run = re.fullmatch(r"(.+)_(\d+)", os.path.basename(os.path.dirname(path)))
        drone = re.fullmatch(r"power(\d+)\.csv", os.path.basename(path))
        if not run or not drone or (args.name and run.group(1) != args.name):
            continue
        windows = load_windows(path)
        if not windows:
            print(f"Skipped (no steady hover): {path}")
            continue
        label = f"{run.group(1)} drone {drone.group(1)}"
        drones[label][int(run.group(2))] = windows
        all_windows += [{"drone": label, "run": run.group(2), **w} for w in windows]
    if not drones:
        print(f"No --drain flights in {args.runs_dir}")
        return 1
    write_csv(os.path.join(args.runs_dir, "battery_windows.csv"), all_windows)

    if args.mass_g is None:
        print(f"No --mass-g given: assuming the simulated drone's {SIM_MASS_G} g. "
              "CF_THRUST_SCALE is wrong by the same fraction as the mass.")
    fits = [report(label, runs, args.mass_g or SIM_MASS_G)
            for label, runs in sorted(drones.items())]
    fits = [f for f in fits if f]
    if not fits:
        return 1
    write_csv(os.path.join(args.runs_dir, "battery_fit.csv"), fits)
    print(f"\nWrote battery_windows.csv and battery_fit.csv to {args.runs_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
