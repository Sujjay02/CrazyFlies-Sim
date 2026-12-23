#!/usr/bin/env python3
"""Score fly_step_response.py runs and compare configs (simulated and, later, hardware).

Reads runs_step/<config>_<k>/{drone0.csv, cmd.csv, att.csv, vbat.csv, meta.json}.
Folders named hw_<k> or stephw_<k> are treated as the hardware reference, so every
simulated config also gets a "gap to hardware" line.

For each commanded step the estimate is normalised so the step goes 0 -> 1, then:
  delay_s       from the command to the estimate first moving 5% of the step. This
                includes radio, filter and controller latency, as it should.
  rise_s        10% to 90% of the step.
  overshoot_pct how far past the target, as a percentage of the step.
  settle_s      from the command until the estimate stays within +/-5% of the step
                (or 2 cm, whichever is larger). NaN when it never settles in the hold.
  sse_m         steady-state error: median of the last 0.5 s minus the target, signed
                so that positive means "overshoots the target" for either direction.
Per run it also reports the hover thrust command (median stabilizer.thrust before the
first step) and the mean battery voltage. Hover thrust is what exposes a thrust-gain or
mass difference between sim and hardware.

Steps away from the start point ("out") and back ("back") are reported separately,
since asymmetry (gravity, thrust saturation, battery) is itself a finding.

Usage:  python3 analysis/analyze_step.py [runs_step_dir]
Writes summary_step_per_run.csv and summary_step_by_config.csv into that folder.
"""
import csv
import glob
import json
import math
import os
import re
import sys
from collections import defaultdict

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root

NAN = float("nan")
METRICS = ["delay_s", "rise_s", "overshoot_pct", "settle_s", "sse_m"]
HW_NAMES = {"hw", "stephw"}


def load_csv(path):
    if not os.path.exists(path):
        return None
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    return rows or None


def cross_time(t, y, level, rising=True):
    """First time y reaches level (linear interpolation), or NaN."""
    for i in range(1, len(y)):
        if y[i - 1] < level <= y[i]:
            f = (level - y[i - 1]) / (y[i] - y[i - 1])
            return t[i - 1] + f * (t[i] - t[i - 1])
    return NAN


def score_step(t, e, t0, c_prev, c_new, t_next, step_size):
    """One step. t, e: estimate wall time and value along the axis."""
    pre = (t >= t0 - 0.5) & (t < t0)
    seg = (t >= t0) & (t < t_next)
    if pre.sum() < 3 or seg.sum() < 10:
        return None
    start = float(np.median(e[pre]))
    amp = c_new - start
    if abs(amp) < 0.5 * abs(step_size):    # drone did not start where it was commanded from
        return None
    ts, y = t[seg] - t0, (e[seg] - start) / amp
    out = {
        "delay_s": cross_time(ts, y, 0.05),
        "rise_s": cross_time(ts, y, 0.9) - cross_time(ts, y, 0.1),
        "overshoot_pct": max(0.0, (float(np.max(y)) - 1.0) * 100.0),
    }
    band = max(0.05, 0.02 / abs(amp))
    bad = np.where(np.abs(y - 1.0) > band)[0]
    out["settle_s"] = (NAN if len(bad) and bad[-1] == len(y) - 1
                       else (float(ts[bad[-1] + 1]) if len(bad) else float(ts[0])))
    last = t[seg] >= (t_next - 0.5)
    out["sse_m"] = (float(np.median(e[seg][last])) - c_new) * math.copysign(1.0, amp) \
        if last.sum() else NAN
    return out


def score_run(run_dir):
    meta = {}
    if os.path.exists(os.path.join(run_dir, "meta.json")):
        with open(os.path.join(run_dir, "meta.json")) as fh:
            meta = json.load(fh).get("args", {})
    axis = meta.get("axis", "x")
    amp = float(meta.get("amp", 0.4))
    idx = int(meta.get("drone", 0))
    est = load_csv(os.path.join(run_dir, f"drone{idx}.csv"))
    cmd = load_csv(os.path.join(run_dir, "cmd.csv"))
    if est is None or cmd is None:
        return None
    t = np.array([float(r["wall_s"]) for r in est if r.get("wall_s")])
    e = np.array([float(r[axis]) for r in est if r.get("wall_s")])
    ct = np.array([float(r["wall_s"]) for r in cmd])
    cv = np.array([float(r[axis]) for r in cmd])
    if len(t) < 20 or len(ct) < 20:
        return None
    jumps = [i for i in range(1, len(cv)) if abs(cv[i] - cv[i - 1]) > 0.5 * amp]
    per_dir = {"out": [], "back": []}
    for n, i in enumerate(jumps):
        t_next = ct[jumps[n + 1]] if n + 1 < len(jumps) else ct[-1]
        s = score_step(t, e, ct[i], cv[i - 1], cv[i], t_next, cv[i] - cv[i - 1])
        if s is not None:
            per_dir["out" if cv[i] - cv[i - 1] > 0 else "back"].append(s)
    if not any(per_dir.values()):
        return None
    res = {"n_steps": sum(len(v) for v in per_dir.values())}
    for d, lst in per_dir.items():
        for m in METRICS:
            vals = [s[m] for s in lst if not math.isnan(s[m])]
            res[f"{d}_{m}"] = float(np.mean(vals)) if vals else NAN
    att = load_csv(os.path.join(run_dir, "att.csv"))
    res["hover_thrust"] = NAN
    if att and len(jumps):
        at = np.array([float(r["wall_s"]) for r in att])
        th = np.array([float(r["thrust"]) for r in att])
        m = (at >= ct[jumps[0]] - 1.0) & (at < ct[jumps[0]])
        if m.sum():
            res["hover_thrust"] = float(np.median(th[m]))
    bat = load_csv(os.path.join(run_dir, "vbat.csv"))
    res["vbat_mean"] = float(np.mean([float(r["vbat"]) for r in bat])) if bat else NAN
    return res


def fmt(v, digits=3):
    return "   n/a" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{digits}f}"


def main():
    runs_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "runs_step")
    by_cfg, rows, skipped = defaultdict(list), [], []
    for d in sorted(glob.glob(os.path.join(runs_dir, "*_*"))):
        m = re.match(r"(.+)_(\d+)$", os.path.basename(d))
        if not os.path.isdir(d) or not m:
            continue
        s = score_run(d)
        if s is None:
            skipped.append(os.path.basename(d))
            continue
        by_cfg[m.group(1)].append(s)
        rows.append({"config": m.group(1), "run": int(m.group(2)), **s})
    if not by_cfg:
        print(f"No scorable step runs in {runs_dir}")
        if skipped:
            print("Skipped:", ", ".join(skipped))
        return 1

    keys = [k for k in rows[0] if k not in ("config", "run")]
    with open(os.path.join(runs_dir, "summary_step_per_run.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["config", "run"] + keys)
        w.writeheader()
        w.writerows(rows)

    agg = {}
    for cfg, runs in by_cfg.items():
        agg[cfg] = {"n": len(runs)}
        for k in keys:
            vals = [r[k] for r in runs if not math.isnan(r[k])]
            agg[cfg][k] = float(np.mean(vals)) if vals else NAN
            agg[cfg][k + "_std"] = float(np.std(vals)) if len(vals) > 1 else NAN
    with open(os.path.join(runs_dir, "summary_step_by_config.csv"), "w", newline="") as fh:
        cols = ["config", "n"] + [c for k in keys for c in (k, k + "_std")]
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        for cfg in sorted(agg):
            w.writerow({"config": cfg, **agg[cfg]})

    hw = next((c for c in agg if c in HW_NAMES), None)
    order = sorted(agg, key=lambda c: (c not in HW_NAMES, c != "baseline", c))
    for d in ("out", "back"):
        print(f"\nStep response, {d} steps (mean over runs)")
        print(f"{'config':<14}{'n':>3}" + "".join(f"{m:>15}" for m in METRICS))
        for cfg in order:
            print(f"{cfg:<14}{agg[cfg]['n']:>3}" + "".join(
                f"{fmt(agg[cfg][f'{d}_{m}']):>15}" for m in METRICS))
    print("\nHover thrust command (PWM) and battery")
    print(f"{'config':<14}{'n':>3}{'hover_thrust':>15}{'vbat_mean':>12}")
    for cfg in order:
        print(f"{cfg:<14}{agg[cfg]['n']:>3}{fmt(agg[cfg]['hover_thrust'], 0):>15}"
              f"{fmt(agg[cfg]['vbat_mean'], 2):>12}")
    if hw:
        print(f"\nGap to hardware ('{hw}'), simulated minus hardware, out steps")
        print(f"{'config':<14}" + "".join(f"{m:>15}" for m in METRICS + ["hover_thrust"]))
        for cfg in order:
            if cfg == hw:
                continue
            cells = []
            for m in [f"out_{x}" for x in METRICS] + ["hover_thrust"]:
                cells.append(fmt(agg[cfg][m] - agg[hw][m], 3 if m != "hover_thrust" else 0))
            print(f"{cfg:<14}" + "".join(f"{c:>15}" for c in cells))
    # Flights that crashed or tripped the geofence. A config whose survivors look fine can
    # still be failing, so say so next to the means (which only cover the survivors).
    crashed = [d for d in skipped if os.path.isdir(os.path.join(runs_dir, d, "failed"))]
    if crashed:
        print("\nFailed flights, left out of the means above:")
        for cfg in sorted({d.rsplit("_", 1)[0] for d in crashed}):
            n = sum(d.rsplit("_", 1)[0] == cfg for d in crashed)
            print(f"  {cfg}: {n} of {n + agg.get(cfg, {'n': 0})['n']} flights failed")
    rest = [d for d in skipped if d not in crashed]
    if rest:
        print("\nSkipped (missing or unscorable):", ", ".join(rest))
    print("\nWrote summary_step_per_run.csv and summary_step_by_config.csv to", runs_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
