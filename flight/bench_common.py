"""Helpers shared by the two bench measurements (bench_radio_latency.py and
bench_lighthouse_noise.py): choosing drones, output folders and statistics."""
import csv
import json
import math
import os
import re
import time

from lawnmower_path import N_DRONES

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root

URI_HELP = ("Check that the drone is on, that nothing else (cfclient) is using the "
            "Crazyradio, and that its address is right: pass --uris or edit HW_URIS in "
            "flight/fly_lawnmower_hw.py. An address is set in cfclient under "
            "Connect > Configure.")


def add_drone_args(p):
    p.add_argument("--sim", action="store_true", help="test against CrazySim (udp URIs)")
    p.add_argument("--drones", default=",".join(str(i) for i in range(N_DRONES)),
                   help="drone indices to measure, e.g. 0 or 0,1 (default: all four)")
    p.add_argument("--uris", help="comma-separated URIs, one per drone in --drones, in the "
                   "same order (default: HW_URIS in fly_lawnmower_hw.py)")
    p.add_argument("--label", default="", help="free text saved with the results")


def pick_uris(args, hw_uris, sim_uris):
    """{drone index: URI} from --drones, --uris and --sim."""
    try:
        drones = [int(s) for s in args.drones.split(",")]
    except ValueError:
        raise SystemExit(f"--drones must look like 0,1,2,3, not '{args.drones}'")
    if len(set(drones)) != len(drones) or any(not 0 <= i < N_DRONES for i in drones):
        raise SystemExit(f"--drones must be different indices in 0..{N_DRONES - 1}")
    if args.uris:
        uris = [u.strip() for u in args.uris.split(",")]
        if len(uris) != len(drones):
            raise SystemExit(f"--uris has {len(uris)} URIs for {len(drones)} drones")
    else:
        uris = [(sim_uris if args.sim else hw_uris)[i] for i in drones]
    if len(set(uris)) != len(uris):
        raise SystemExit("each drone needs its own URI")
    return dict(zip(drones, uris))


def make_out_dir(name):
    """runs_bench/<name>_<k>, k being the next free number."""
    base = os.path.join(ROOT, "runs_bench")
    os.makedirs(base, exist_ok=True)
    used = [int(m.group(1)) for d in os.listdir(base)
            if (m := re.fullmatch(re.escape(name) + r"_(\d+)", d))]
    d = os.path.join(base, f"{name}_{max(used, default=0) + 1}")
    os.makedirs(d)
    return d


def write_csv(path, rows):
    """rows: list of dicts with the same keys."""
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def write_meta(out, args, uris, **extra):
    with open(os.path.join(out, "meta.json"), "w") as f:
        json.dump({"args": vars(args), "uris": uris,
                   "time": time.strftime("%Y-%m-%d %H:%M:%S"), **extra}, f, indent=2)


def mean(v):
    return sum(v) / len(v) if v else math.nan


def rms(v):
    return math.sqrt(mean([x * x for x in v])) if v else math.nan


def std(v):
    if len(v) < 2:
        return math.nan
    m = mean(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))


def percentile(v, q):
    """Linear interpolation between the sorted samples, q in 0..100."""
    if not v:
        return math.nan
    s = sorted(v)
    k = (len(s) - 1) * q / 100.0
    lo = int(k)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)
