#!/usr/bin/env python3
"""Measure Lighthouse position noise, update rate and dropout with the drones sitting
still. Bench test: the motors stay off. This script never arms the drones or sends a
command to move (cflib sends one zero-thrust setpoint when it disconnects).

    python3 flight/bench_lighthouse_noise.py                 # drones 0-3, one at a time
    python3 flight/bench_lighthouse_noise.py --drones 0 --label corner
    python3 flight/bench_lighthouse_noise.py --sim           # script check in CrazySim

Run it on the HOST, after calibrating the base stations (cfclient, Lighthouse tab), with
both base stations in view. Don't touch the drones while it runs. Noise depends on the
distance to the base stations, so repeat it in the middle and the corners of the arena.

Each drone gets two measurements of --seconds each:

1. As flown. The firmware normally feeds the raw sweep angles of each base station
   straight into its position filter and never works out an unfiltered position. This
   part streams those angles to the laptop.
     raw_hz        base station readings per second, all stations together
     dropout_pct   readings missing, compared with the known rotor speed of each station
     longest_gap_ms   longest silence from any one station
     filter_hz     readings per second the filter really uses (the firmware randomly
                   discards some to stay near 50 per second, lighthouse.lh2maxRate)
     filtered_mm   scatter of the filter's output (stateEstimate). The gyro and
                   accelerometer smooth it, so it understates the sensor noise.
2. Unfiltered position. lighthouse.method is switched to 0 for this part (and put back
   afterwards), which makes the firmware intersect the beams of two base stations and log
   the result, lighthouse.x/y/z, before any filtering.
     noise_*_mm    scatter (standard deviation) of that position on each axis
     jitter_mm     the part that changes from one reading to the next. Much smaller than
                   noise_mm means the position wanders slowly, which the simulator's
                   independent noise does not reproduce.

What this does NOT measure: how far the position is from the truth (a calibration offset
looks like zero noise), position latency, and anything caused by flying (vibration, tilt,
one drone hiding another from a base station). Dropout in flight will be higher.

Output: runs_bench/lighthouse_<k>/{summary.csv, meta.json, drone<i>_angles.csv,
drone<i>_filtered.csv, drone<i>_raw.csv}, and settings to paste into sim/run_sweep.sh.
"""
import argparse
import math
import os
import statistics
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from bench_common import (ROOT, URI_HELP, add_drone_args, make_out_dir, mean, pick_uris,
                          rms, std, write_csv, write_meta)
from fly_lawnmower_hw import HW_URIS, SIM_URIS

RAW_PERIOD_MS = 10          # shortest log period the firmware allows
# Revolution time of a V2 base station on channels 1 to 16, in ticks of 48 MHz
# (pulse_processor_v2.c). Each revolution gives one reading.
V2_PERIOD_TICKS = (959000, 957000, 953000, 949000, 947000, 943000, 941000, 939000,
                   937000, 929000, 919000, 911000, 907000, 901000, 893000, 887000)
# lighthouse.posRt counts every angle given to the filter: 4 sensors x 2 sweeps.
ANGLES_PER_READING = 8
NAN = float("nan")


# --- calculations (no drone needed) ---

def nominal_period(times):
    """Time between readings when none is missing, from the typical gap. Averages the
    gaps near the median, because log timestamps are rounded. Needs dropout below 50%."""
    gaps = [b - a for a, b in zip(times, times[1:])]
    if not gaps:
        return NAN
    mid = statistics.median(gaps)
    return mean([g for g in gaps if 0.5 * mid < g < 1.5 * mid])


def angle_stats(readings, seconds, v2=True):
    """readings: [(arrival time, station index, [4 horizontal], [4 vertical angles])]
    collected over a window of the given length."""
    stations = sorted({r[1] for r in readings})
    expected, gaps, sweep_std = 0.0, [], []
    for b in stations:
        rows = [r for r in readings if r[1] == b]
        times = [r[0] for r in rows]
        if v2 and b < len(V2_PERIOD_TICKS):
            period = V2_PERIOD_TICKS[b] / 48e6
        else:
            period = nominal_period(times)
        if period > 0:
            expected += max(len(rows), seconds / period)
        gaps += [y - x for x, y in zip(times, times[1:])]
        for s in range(4):
            h = std([r[2][s] for r in rows])
            v = std([r[3][s] for r in rows])
            # V2: the horizontal angle is the mean of the two sweeps, so one sweep is
            # sqrt(2) noisier. V1: each angle is one sweep.
            sweep_std.append(h * math.sqrt(2) if v2 else rms([h, v]))
    return {
        "stations_seen": len(stations),
        "raw_hz": len(readings) / seconds,
        "dropout_pct": 100.0 * (1 - len(readings) / expected) if expected else NAN,
        "longest_gap_ms": 1000.0 * max(gaps, default=NAN),
        "sweep_noise_mrad": 1000.0 * rms([s for s in sweep_std if not math.isnan(s)]),
    }


def distinct(samples):
    """Keep the samples [(t, x, y, z)] where the position changed. The log repeats the
    last value until a new reading arrives; real readings never repeat exactly."""
    out = []
    for s in samples:
        if not out or s[1:4] != out[-1][1:4]:
            out.append(s)
    return out[1:]      # the first one may be older than the log


def position_stats(samples):
    """samples: [(drone time in s, x, y, z)] polled every RAW_PERIOD_MS, metres."""
    new = distinct(samples)
    r = {"updates": len(new), "raw_pos_hz": NAN, "gap_dropout_pct": NAN,
         "noise_x_mm": NAN, "noise_y_mm": NAN, "noise_z_mm": NAN, "noise_mm": NAN,
         "jitter_mm": NAN, "drift_mm": NAN}
    if len(new) < 20:
        return r
    span = new[-1][0] - new[0][0]
    r["raw_pos_hz"] = (len(new) - 1) / span
    r["gap_dropout_pct"] = max(0.0, 100.0 * (
        1 - (len(new) - 1) * nominal_period([s[0] for s in new]) / span))
    axes = [[s[k] * 1000.0 for s in new] for k in (1, 2, 3)]
    sd = [std(a) for a in axes]
    r["noise_x_mm"], r["noise_y_mm"], r["noise_z_mm"] = sd
    r["noise_mm"] = rms(sd)
    # Differences between neighbours cancel slow wander; /sqrt(2) gives one reading.
    r["jitter_mm"] = rms([rms([b - a for a, b in zip(ax, ax[1:])]) for ax in axes]) \
        / math.sqrt(2)
    third = len(new) // 3
    r["drift_mm"] = math.sqrt(sum((mean(ax[-third:]) - mean(ax[:third])) ** 2
                                  for ax in axes))
    return r


def sim_settings(rows):
    """Average the drones into simulator settings; None for what was not measured."""
    def avg(key):
        v = [r[key] for r in rows if not math.isnan(r.get(key, NAN))]
        return mean(v) if v else None
    noise, drop, used = avg("noise_mm"), avg("dropout_pct"), avg("filter_hz")
    trust = avg("filter_trust")
    # The simulator applies dropout to its rate, so give it the rate before losses.
    return {
        "rate_hz": None if used is None else used / (1 - (drop or 0.0) / 100.0),
        "noise_m": None if noise is None else noise / 1000.0,
        "dropout": None if drop is None else drop / 100.0,
        "ext_pos_std": (None if noise is None or trust is None
                        else trust * noise / 1000.0),
    }


# --- talking to the drone ---

def get_param(cf, name):
    """Parameter value as a string, or None if this firmware does not have it."""
    try:
        return cf.param.get_value(name)
    except KeyError:
        return None


def set_param(cf, name, value):
    cf.param.set_value(name, str(value))
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if float(cf.param.get_value(name)) == float(value):
            return
        time.sleep(0.05)
    raise RuntimeError(f"the drone did not accept {name} = {value}")


def record(cf, name, variables, period_ms, seconds, settle=0.5):
    """Log float variables. Returns [(drone time in s, value, ...)] and the percentage
    of log packets that got lost on the way."""
    rows = []
    cfg = LogConfig(name=name, period_in_ms=period_ms)
    for v in variables:
        cfg.add_variable(v, "float")
    cf.log.add_config(cfg)
    cfg.data_received_cb.add_callback(
        lambda ts, d, _c: rows.append((ts / 1000.0, *(d[v] for v in variables))))
    cfg.start()
    try:
        time.sleep(settle)
        rows.clear()
        time.sleep(seconds)
        got = list(rows)
    finally:
        cfg.stop()
        cfg.delete()
    if not got:
        raise RuntimeError(f"no log data for {', '.join(variables)}")
    expected = round((got[-1][0] - got[0][0]) * 1000.0 / period_ms) + 1
    return got, max(0.0, 100.0 * (1 - len(got) / expected))


def has_logs(cf, names):
    return all(cf.log.toc.get_element_by_complete_name(n) is not None for n in names)


def measure_as_flown(cf, args, v2, method):
    """Part 1: raw angles, plus the filter's input rate and output scatter."""
    readings = []
    window = {"on": False}

    def on_packet(pk):
        if pk.type == cf.loc.LH_ANGLE_STREAM and window["on"]:
            d = pk.data
            readings.append((time.perf_counter(), d["basestation"], d["x"], d["y"]))

    rate_vars = ["lighthouse.posRt"] if has_logs(cf, ["lighthouse.posRt"]) else []
    est_vars = ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z"]
    cf.loc.receivedLocationPacket.add_callback(on_packet)
    set_param(cf, "locSrv.enLhAngleStream", 1)
    try:
        time.sleep(0.5)
        t0 = time.perf_counter()
        window["on"] = True
        est, lost = record(cf, "est", est_vars + rate_vars, 20, args.seconds)
        window["on"] = False
        seconds = time.perf_counter() - t0
    finally:
        window["on"] = False
        cf.loc.receivedLocationPacket.remove_callback(on_packet)
        set_param(cf, "locSrv.enLhAngleStream", 0)

    stats = angle_stats(readings, seconds, v2)
    # Beam intersection counts once per sensor instead of once per angle.
    per_reading = ANGLES_PER_READING if method == 1 else ANGLES_PER_READING / 2
    stats["filter_hz"] = mean([r[4] for r in est]) / per_reading if rate_vars else NAN
    stats["filtered_mm"] = 1000.0 * rms([std([r[k] for r in est]) for k in (1, 2, 3)])
    stats["log_lost_pct"] = lost
    return stats, readings, est


def check_lighthouse(cf):
    """Stop early, with a reason, if there is nothing to measure."""
    if get_param(cf, "deck.bcLighthouse4") != "1":
        raise RuntimeError("no Lighthouse deck detected")
    if not has_logs(cf, ["lighthouse.status", "lighthouse.x"]):
        raise RuntimeError("this firmware has no lighthouse.status or lighthouse.x log")
    status = record(cf, "status", ["lighthouse.status"], 100, 1.0)[0][-1][1]
    if status != 2:
        raise RuntimeError(
            "the Lighthouse deck receives no base station" if status == 0 else
            "base stations are received, but their geometry or calibration is missing: "
            "calibrate in cfclient (Lighthouse tab)")


def measure(uri, args, out, idx):
    cf = Crazyflie(rw_cache=os.path.join(ROOT, "cache"))
    with SyncCrazyflie(uri, cf=cf):
        cf.param.get_value("stabilizer.estimator")   # wait until parameters are fetched
        row = {"drone": idx, "label": args.label, "stations_seen": NAN, "raw_hz": NAN,
               "dropout_pct": NAN, "longest_gap_ms": NAN, "sweep_noise_mrad": NAN,
               "filter_hz": NAN, "filtered_mm": NAN, "log_lost_pct": NAN,
               "filter_trust": NAN}
        if args.sim:
            # No Lighthouse in CrazySim. locSrv.x/y/z is the position the simulator
            # sends, as received and before filtering, so it plays the raw position.
            raw_vars = ["locSrv.x", "locSrv.y", "locSrv.z"]
            raw, _ = record(cf, "raw", raw_vars, RAW_PERIOD_MS, args.seconds)
        else:
            check_lighthouse(cf)
            v2 = get_param(cf, "lighthouse.systemType") != "1"
            method = int(get_param(cf, "lighthouse.method") or 1)
            time.sleep(args.settle)
            stats, readings, est = measure_as_flown(cf, args, v2, method)
            row.update(stats)
            assumed = get_param(cf, "lighthouse.sweepStd2" if v2 else "lighthouse.sweepStd")
            if assumed and row["sweep_noise_mrad"] > 0:
                row["filter_trust"] = 1000.0 * float(assumed) / row["sweep_noise_mrad"]
            write_csv(os.path.join(out, f"drone{idx}_angles.csv"), [
                {"wall_s": f"{t:.4f}", "station": b + 1,
                 **{f"h{s}": h[s] for s in range(4)}, **{f"v{s}": v[s] for s in range(4)}}
                for t, b, h, v in readings])
            write_csv(os.path.join(out, f"drone{idx}_filtered.csv"),
                      [dict(zip(("t_s", "x", "y", "z"), r)) for r in est])

            raw_vars = ["lighthouse.x", "lighthouse.y", "lighthouse.z"]
            set_param(cf, "lighthouse.method", 0)
            try:
                raw, _ = record(cf, "raw", raw_vars, RAW_PERIOD_MS, args.seconds, settle=1.0)
            finally:
                set_param(cf, "lighthouse.method", method)
        write_csv(os.path.join(out, f"drone{idx}_raw.csv"),
                  [dict(zip(("t_s", "x", "y", "z"), r)) for r in raw])
        row.update(position_stats(raw))
        if args.sim:
            row["dropout_pct"] = row["gap_dropout_pct"]
            row["filter_hz"] = row["raw_pos_hz"]
        return row


def warnings_for(r):
    w = []
    if r["stations_seen"] < 2:
        w.append("only one base station seen: no unfiltered position without two")
    if r["updates"] < 20:
        w.append("almost no unfiltered positions, so no noise figure")
    if r["raw_pos_hz"] > 0.8 * 1000.0 / RAW_PERIOD_MS:
        w.append("updates arrive about as fast as they can be logged: rate is a minimum")
    if r["drift_mm"] > max(5.0, r["noise_mm"]):
        w.append(f"position moved {r['drift_mm']:.1f} mm during the test: was it touched?")
    elif r["jitter_mm"] < 0.6 * r["noise_mm"]:
        w.append("most of the noise is slow wander, not reading-to-reading jitter")
    if r["log_lost_pct"] > 1:
        w.append(f"{r['log_lost_pct']:.1f}% of log packets lost: the radio link is poor "
                 "and may inflate dropout")
    return w


def show(rows, sim):
    def f(v, digits=2):
        return "n/a" if v is None or math.isnan(v) else f"{v:.{digits}f}"
    print(f"\n{'drone':>5} {'noise mm (x / y / z)':>22} {'jitter':>7} {'filtered':>9} "
          f"{'readings/s':>11} {'dropout':>8} {'filter/s':>9} {'max gap':>8}")
    for r in rows:
        xyz = " / ".join(f(r[f"noise_{a}_mm"]) for a in "xyz")
        print(f"{r['drone']:>5} {xyz:>22} {f(r['jitter_mm']):>7} {f(r['filtered_mm']):>9} "
              f"{f(r['raw_hz'], 1):>11} {f(r['dropout_pct'], 1):>7}% "
              f"{f(r['filter_hz'], 1):>9} {f(r['longest_gap_ms'], 0):>8}")
        for w in warnings_for(r):
            print(f"      note: {w}")

    s = sim_settings(rows)
    env = [f"{k}={v:.{d}f}" for k, v, d in (
        ("CF_POSE_RATE_HZ", s["rate_hz"], 1), ("CF_POSE_NOISE_STD", s["noise_m"], 5),
        ("CF_POSE_DROPOUT", s["dropout"], 3)) if v is not None]
    print("\nSimulator settings (average over the drones above), for ENVS in "
          "sim/run_sweep.sh:")
    if s["rate_hz"] is not None:
        print(f'    [pose_hw_rate]="{env[0]}"')
    print(f'    [pose_hw]="{" ".join(env)}"')
    if sim:
        print("CrazySim run: these should match the CF_POSE_* values the simulator was "
              "started with.")
        return
    print("Latency is not measured. Lighthouse positions are worked out on the drone, so "
          "radio latency is not part of it.")
    if s["ext_pos_std"] is not None:
        print(f"Filter trust: locSrv.extPosStdDev = {s['ext_pos_std']:.5f} in the SIMULATOR "
              "gives its filter the same\n  trust relative to the noise as on the drone "
              "(estimate). On the drone that parameter does nothing\n  with Lighthouse; "
              "lighthouse.sweepStd2 (V2) or sweepStd (V1) is used instead.")


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    add_drone_args(p)
    p.add_argument("--seconds", type=float, default=60.0,
                   help="length of each of the two measurements per drone")
    p.add_argument("--settle", type=float, default=5.0,
                   help="seconds to let the position filter settle after connecting")
    a = p.parse_args()
    if a.seconds < 2 or a.settle < 0:
        p.error("--seconds must be at least 2 and --settle not negative")
    return a


def main():
    args = parse_args()
    uris = pick_uris(args, HW_URIS, SIM_URIS)
    cflib.crtp.init_drivers()
    out = make_out_dir("lighthousesim" if args.sim else "lighthouse")
    write_meta(out, args, uris)
    print("Motors stay off. Don't touch the drones or walk between them and the base "
          "stations.")
    rows, failed = [], False
    # One at a time, so that a busy radio cannot look like missing Lighthouse readings.
    for i, uri in uris.items():
        print(f"  drone {i} ...", flush=True)
        try:
            rows.append(measure(uri, args, out, i))
        except Exception as e:
            print(f"    FAILED: {e}\n    If it could not connect: {URI_HELP}")
            failed = True
            continue
        write_csv(os.path.join(out, "summary.csv"), rows)
    if rows:
        show(rows, args.sim)
    print(f"Saved to {out}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
