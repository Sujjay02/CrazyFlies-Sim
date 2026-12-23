#!/usr/bin/env python3
"""How much of the sim-to-real gap does each factor close?

Reads the per-run scores that compare_runs.py (lawnmower) or analyze_step.py (step
response) wrote, so run one of those on the folder first. For each metric:

  gap       hardware mean minus baseline mean (stock simulator)
  effect    how far a factor moves the simulator: its config minus that config's
            reference (pose_* against pose30, everything else against baseline)
  share     effect / gap. 100% closes the gap exactly, more overshoots it, and a
            negative share moves the simulator away from the hardware.

Two tables come out of this, and they answer different questions:

  1. Navigation, control and unexplained, which always add up to 100%. They come from
     the joint configs pose_all (N), control_all (C) and all (A), with baseline (B):
         navigation  = average of N-B and A-C   (its effect without and with control)
         control     = average of C-B and A-N
         unexplained = hardware - A
     Averaging the two orders shares any interaction equally (a Shapley split). The
     interaction itself, A-N-C+B, is printed so that a large one is not hidden.
     Without "all" the split falls back to N-B and C-B and is marked "additive",
     because it then assumes there is no interaction.
  2. One factor at a time. These shares need NOT add up to 100%: factors can overlap,
     cancel or amplify each other, and the levels come from separate configs.

Square brackets hold 95% confidence intervals from the run-to-run spread. For shares
they are Fieller intervals, which allow for the gap itself being uncertain. When the gap
is not clearly different from zero, or is too small to matter (see METRICS), dividing by
it would give meaningless numbers, so no share is printed, only the effect.

A share says how far a factor moves one number. Agreement in one metric does not prove
the cause is right, and shares are only as good as the factor levels in run_sweep.sh,
which must come from hardware measurements. Hardware logs hold the drone's own position
estimate, so only estimate metrics are used, for the simulator too.

Usage:
  python3 analysis/gap_analysis.py [scored_dir ...]      (default: runs/ in the repo)
  python3 analysis/gap_analysis.py runs --stand-in runs_standin all

Several folders are pooled, so hardware and simulated runs can live apart. --stand-in
DIR CONFIG uses simulated runs in place of hardware, to test the method on a gap whose
cause is known. Everything it prints and writes is labelled as a stand-in.

Writes gap_analysis.csv (STANDIN_gap_analysis.csv for a stand-in) to the first folder,
or to --out.
"""
import argparse
import csv
import glob
import math
import os
import re
import sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from compare_runs import reference_for

SUMMARIES = ["summary_per_run.csv", "summary_step_per_run.csv"]
HW_NAMES = {"hw", "stephw"}
BASE, NAV, CTRL, ALL = "baseline", "pose_all", "control_all", "all"
HW = "(hardware)"      # key for the hardware runs; cannot clash with a config name
MIN_RTF = 0.97         # below this the simulator was too slow for its scores to be trusted

# metric -> (unit, smallest gap worth explaining, decimals)
METRICS = {
    "track_rmse": ("m", 0.002, 4),
    "track_max": ("m", 0.002, 4),
    "wp_miss_max": ("m", 0.002, 4),
    "z_over": ("m", 0.002, 4),
    "sep_min": ("m", 0.002, 4),
    **{f"{d}_{m}": spec for d in ("out", "back") for m, spec in {
        "delay_s": ("s", 0.01, 3),
        "rise_s": ("s", 0.02, 3),
        "overshoot_pct": ("% of step", 2.0, 2),
        "settle_s": ("s", 0.1, 3),
        "sse_m": ("m", 0.002, 4)}.items()},
    "hover_thrust": ("PWM", 200.0, 0),
}

# two-sided 95% Student t, for 1 to 30 degrees of freedom
T95 = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228,
       2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086,
       2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042]


def t95(df):
    """Rounds the degrees of freedom down, which errs towards wider intervals."""
    return T95[max(1, min(30, int(df))) - 1]


def group_of(cfg):
    if cfg == ALL or cfg == "noise_downwash":
        return "both"
    if cfg.startswith("pose") or cfg == "noise":
        return "navigation"
    if cfg.startswith(("tau", "thrust", "mass", "control", "ground", "downwash")):
        return "control"
    return "other"


# --- statistics -------------------------------------------------------------------
# Every quantity here is a weighted sum of config means, e.g. {"pose_all": 1,
# "baseline": -1}. stats maps config -> (mean, variance of that mean, n).

def config_stats(vals):
    """(mean, variance of the mean, n); the variance is None for a single run."""
    n = len(vals)
    mean = sum(vals) / n
    if n < 2:
        return mean, None, n
    return mean, sum((v - mean) ** 2 for v in vals) / (n - 1) / n, n


def combine(*terms):
    """Add up (factor, weights) pairs into one set of weights."""
    out = defaultdict(float)
    for k, weights in terms:
        for c, w in weights.items():
            out[c] += k * w
    return {c: w for c, w in out.items() if w}


def value(weights, stats):
    return sum(w * stats[c][0] for c, w in weights.items())


def covariance(a, b, stats):
    return sum(w * b[c] * stats[c][1] for c, w in a.items() if c in b)


def has_spread(weights, stats):
    return all(stats[c][1] is not None for c in weights)


def t_for(weights, stats):
    """Student t with Welch-Satterthwaite degrees of freedom."""
    parts = [(w * w * stats[c][1], stats[c][2] - 1) for c, w in weights.items()]
    total = sum(v for v, _ in parts)
    denom = sum(v * v / df for v, df in parts)
    return t95(total * total / denom) if denom > 0 else t95(30)


def interval(weights, stats):
    """95% interval of a weighted sum, or None when a config has a single run."""
    if not weights or not has_spread(weights, stats):
        return None
    x = value(weights, stats)
    half = t_for(weights, stats) * math.sqrt(covariance(weights, weights, stats))
    return x - half, x + half


def share_interval(num, gap, stats):
    """Fieller 95% interval of num/gap, or None when it is unbounded or cannot be
    computed. num and gap may share configs; their covariance is accounted for."""
    if not has_spread(combine((1, num), (1, gap)) | gap, stats):
        return None
    x, y = value(num, stats), value(gap, stats)
    resid = combine((1, num), (-x / y, gap))
    t2 = (t_for(resid, stats) if resid else t95(30)) ** 2
    a = y * y - t2 * covariance(gap, gap, stats)
    if a <= 0:
        return None
    b = x * y - t2 * covariance(num, gap, stats)
    c = x * x - t2 * covariance(num, num, stats)
    root = math.sqrt(max(0.0, b * b - a * c))
    return (b - root) / a, (b + root) / a


def gap_status(gap, stats, floor):
    """'ok', or the reason why shares of this gap would mean nothing."""
    if abs(value(gap, stats)) < floor:
        return "too small to matter"
    ci = interval(gap, stats)
    if ci is None:
        return "ok"      # one run somewhere: the share is printed without an interval
    return "not clearly different from zero" if ci[0] <= 0 <= ci[1] else "ok"


# --- the analysis -----------------------------------------------------------------

def split_weights(have):
    """Weights for the navigation / control / unexplained table, and which method the
    available configs allow: 'joint', 'additive' or 'partial' (no remainder)."""
    d = lambda a, b: {a: 1.0, b: -1.0}
    if {NAV, CTRL, ALL} <= have:
        return "joint", {
            "navigation": combine((0.5, d(NAV, BASE)), (0.5, d(ALL, CTRL))),
            "control": combine((0.5, d(CTRL, BASE)), (0.5, d(ALL, NAV))),
            "unexplained": d(HW, ALL),
            "interaction": combine((1, d(ALL, NAV)), (-1, d(CTRL, BASE)))}
    if {NAV, CTRL} <= have:
        return "additive", {
            "navigation": d(NAV, BASE), "control": d(CTRL, BASE),
            "unexplained": combine((1, d(HW, NAV)), (-1, d(CTRL, BASE)))}
    out = {}
    if NAV in have:
        out["navigation"] = d(NAV, BASE)
    if CTRL in have:
        out["control"] = d(CTRL, BASE)
    if ALL in have:
        out["unexplained"] = d(HW, ALL)
    return "partial", out


def analyse(runs, metrics=None):
    """runs: config -> list of per-run dicts, hardware under HW. Returns one result per
    metric that has both hardware and baseline data."""
    results = []
    for m in metrics or METRICS:
        unit, floor, digits = METRICS[m]
        stats = {}
        for cfg, rows in runs.items():
            vals = [r[m] for r in rows if m in r and math.isfinite(r[m])]
            if vals:
                stats[cfg] = config_stats(vals)
        if HW not in stats or BASE not in stats:
            continue
        gap = {HW: 1.0, BASE: -1.0}
        status = gap_status(gap, stats, floor)

        def row(kind, name, group, ref, weights):
            y = value(gap, stats)
            ok = status == "ok"
            return {"kind": kind, "name": name, "group": group, "vs": ref,
                    "effect": value(weights, stats), "effect_ci": interval(weights, stats),
                    "share": value(weights, stats) / y if ok else None,
                    "share_ci": share_interval(weights, gap, stats) if ok else None}

        method, parts = split_weights(set(stats))
        rows = [row("split", k, k, "", w) for k, w in parts.items()]
        for cfg in sorted(set(stats) - {HW, BASE, ALL, NAV, CTRL},
                          key=lambda c: (group_of(c), c)):
            ref = reference_for(cfg, stats)
            rows.append(row("factor", cfg, group_of(cfg), ref, {cfg: 1.0, ref: -1.0}))
        results.append({
            "metric": m, "unit": unit, "digits": digits, "floor": floor,
            "hw": stats[HW][0], "n_hw": stats[HW][2],
            "base": stats[BASE][0], "n_base": stats[BASE][2],
            "gap": value(gap, stats), "gap_ci": interval(gap, stats),
            "status": status, "method": method, "rows": rows})
    return results


# --- input ------------------------------------------------------------------------

def load_scores(folder):
    """Per-run scores in a folder -> {(config, run): {metric: value}}."""
    path = next((p for p in (os.path.join(folder, s) for s in SUMMARIES)
                 if os.path.exists(p)), None)
    if path is None:
        raise SystemExit(f"No {' or '.join(SUMMARIES)} in {folder}. Score it first with "
                         "compare_runs.py or analyze_step.py.")
    out = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            out[r["config"], int(r["run"])] = {
                k: float(v) if v not in ("", "nan") else math.nan
                for k, v in r.items() if k not in ("config", "run")}
    written = os.path.getmtime(path)
    stale = [os.path.basename(d) for d in glob.glob(os.path.join(folder, "*_*"))
             if re.search(r"_\d+$", d) and os.path.exists(os.path.join(d, "drone0.csv"))
             and os.path.getmtime(os.path.join(d, "drone0.csv")) > written]
    if stale:
        print(f"WARNING: {path} is older than {len(stale)} run(s), e.g. {sorted(stale)[0]}. "
              "Score the folder again.", file=sys.stderr)
    return out


def gather(folders, stand_in=None):
    """Pool the folders into config -> runs, with hardware (or the stand-in) under HW."""
    pooled = {}
    for folder in folders:
        scores = load_scores(folder)
        clash = pooled.keys() & scores.keys()
        if clash:
            raise SystemExit(f"Run {'%s_%d' % sorted(clash)[0]} is in more than one folder.")
        pooled.update(scores)
    if stand_in:
        folder, cfg = stand_in
        if any(c in HW_NAMES for c, _ in pooled):
            raise SystemExit("These folders hold hardware runs; refusing to mix them with "
                             "a stand-in.")
        ref = {k: v for k, v in load_scores(folder).items() if k[0] == cfg}
        if not ref:
            raise SystemExit(f"No runs of '{cfg}' in {folder}.")
        # A run must never be compared with itself: that closes the gap by construction.
        if any(os.path.realpath(folder) == os.path.realpath(f) for f in folders):
            pooled = {k: v for k, v in pooled.items() if k[0] != cfg}
        elif any(v == p for v in ref.values() for p in pooled.values()):
            raise SystemExit(f"Some '{cfg}' stand-in runs are copies of runs being compared "
                             "with them. Use separate flights.")
    else:
        ref = {k: v for k, v in pooled.items() if k[0] in HW_NAMES}
        if not ref:
            raise SystemExit("No hardware runs (hw_<k> or stephw_<k>) found. To test the "
                             "method on simulated runs, use --stand-in DIR CONFIG.")
        pooled = {k: v for k, v in pooled.items() if k[0] not in HW_NAMES}
    runs = defaultdict(list)
    for (cfg, _), v in sorted(pooled.items()):
        runs[cfg].append(v)
    if BASE not in runs:
        raise SystemExit("No baseline runs found: the gap is measured from the baseline.")
    runs[HW] = list(ref.values())
    return dict(runs)


def slow_configs(runs):
    out = []
    for cfg, rows in runs.items():
        v = [r["rtf"] for r in rows if math.isfinite(r.get("rtf", math.nan))]
        if v and min(v) < MIN_RTF:
            out.append(cfg)
    return out


# --- output -----------------------------------------------------------------------

def pct(share, ci, single):
    if share is None:
        return "-"
    whole = lambda x: round(100 * x)    # an int, so it never prints as "-0"
    if ci:
        return f"{whole(share)}% [{whole(ci[0])}, {whole(ci[1])}]"
    return f"{whole(share)}% [{'one run' if single else 'unbounded'}]"


def num(x, ci, digits):
    text = f"{x:+.{digits}f}"
    return text + (f" [{ci[0]:+.{digits}f}, {ci[1]:+.{digits}f}]" if ci else "")


def print_result(r, hw_name):
    d = r["digits"]
    print(f"\n{r['metric']} ({r['unit']}): {hw_name} {r['hw']:.{d}f} (n={r['n_hw']}), "
          f"baseline {r['base']:.{d}f} (n={r['n_base']})")
    print(f"  gap {num(r['gap'], r['gap_ci'], d)}")
    if r["status"] != "ok":
        print(f"  This gap is {r['status']}, so no shares are given.")
    for kind, title in (("split", {
            "joint": "Split (adds up to 100%)",
            "additive": "Split, ADDITIVE: no 'all' runs, assumes no interaction",
            "partial": "Split, INCOMPLETE: needs pose_all, control_all and all"}[r["method"]]),
            ("factor", "One factor at a time (need not add up to 100%)")):
        rows = [x for x in r["rows"] if x["kind"] == kind]
        if not rows:
            continue
        print(f"  {title}")
        for x in rows:
            name = "  (interaction)" if x["name"] == "interaction" else x["name"]
            vs = f"vs {x['vs']}" if x["vs"] else ""
            print(f"    {name:<16}{vs:<13}{num(x['effect'], x['effect_ci'], d):<30}"
                  f"{pct(x['share'], x['share_ci'], x['effect_ci'] is None):>24}")


def headline(r, hw_name):
    """The study's answer in one sentence, for the metric it is asked about."""
    parts = {x["name"]: x for x in r["rows"] if x["kind"] == "split"}
    if r["status"] != "ok" or not {"navigation", "control", "unexplained"} <= parts.keys():
        return None
    say = lambda k: pct(parts[k]["share"], parts[k]["share_ci"], parts[k]["effect_ci"] is None)
    return (f"Of the {r['metric']} gap to {hw_name}, navigation closes {say('navigation')}, "
            f"control closes {say('control')}, and {say('unexplained')} is unexplained.")


def write_csv(path, results, source):
    cols = ["reference", "metric", "unit", "kind", "name", "group", "vs", "method",
            "gap", "gap_lo", "gap_hi", "gap_status", "effect", "effect_lo", "effect_hi",
            "share", "share_lo", "share_hi", "n_reference", "n_baseline"]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in results:
            for x in r["rows"]:
                w.writerow([source, r["metric"], r["unit"], x["kind"], x["name"],
                            x["group"], x["vs"], r["method"], r["gap"],
                            *(r["gap_ci"] or ("", "")), r["status"], x["effect"],
                            *(x["effect_ci"] or ("", "")),
                            "" if x["share"] is None else x["share"],
                            *(x["share_ci"] or ("", "")), r["n_hw"], r["n_base"]])


def main(argv=None):
    ap = argparse.ArgumentParser(description="Share of the sim-to-real gap each factor closes.")
    ap.add_argument("folders", nargs="*", default=[os.path.join(ROOT, "runs")])
    ap.add_argument("--stand-in", nargs=2, metavar=("DIR", "CONFIG"),
                    help="use these simulated runs in place of hardware")
    ap.add_argument("--metric", action="append", choices=list(METRICS),
                    help="only this metric (can be repeated)")
    ap.add_argument("--out", help="folder for the CSV (default: the first folder)")
    args = ap.parse_args(argv)

    runs = gather(args.folders, args.stand_in)
    hw_name = f"STAND-IN '{args.stand_in[1]}'" if args.stand_in else "hardware"
    banner = ("*** SIMULATED STAND-IN, NOT A HARDWARE RESULT: "
              f"'{args.stand_in[1]}' from {args.stand_in[0]} plays the hardware ***"
              if args.stand_in else None)
    results = analyse(runs, args.metric)
    if not results:
        print("No metric has both hardware and baseline values.")
        return 1

    if banner:
        print(banner)
    print("Brackets are 95% confidence intervals from the run-to-run spread.")
    for r in results:
        print_result(r, hw_name)
    line = headline(results[0], hw_name)
    if line:
        print("\n" + line)
    slow = [hw_name if c == HW else c for c in slow_configs(runs)]
    if slow:
        print(f"\nWARNING: some runs of {', '.join(slow)} flew in a simulator slower than "
              f"{MIN_RTF} of real time, which distorts them. Redo those runs.")
    out = args.out or args.folders[0]
    os.makedirs(out, exist_ok=True)
    path = os.path.join(out, ("STANDIN_" if args.stand_in else "") + "gap_analysis.csv")
    write_csv(path, results, f"SIMULATED STAND-IN {args.stand_in[1]}" if args.stand_in
              else "hardware")
    print("\nWrote", path)
    if banner:
        print(banner)
    return 0


if __name__ == "__main__":
    sys.exit(main())
