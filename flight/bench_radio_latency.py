#!/usr/bin/env python3
"""Measure radio round-trip latency with one drone connected versus all four sharing
one Crazyradio. Bench test: the drones sit still and the motors stay off. This script
never arms them or sends a command to move (cflib sends one zero-thrust setpoint when it
disconnects).

    python3 flight/bench_radio_latency.py                    # drones 0-3, one vs four
    python3 flight/bench_radio_latency.py --uris radio://0/80/2M/E7E7E7E701,radio://...
    python3 flight/bench_radio_latency.py --counts 1,2,3,4   # every step in between
    python3 flight/bench_radio_latency.py --sim              # script check in CrazySim

Run it on the HOST for real drones (the container cannot see the Crazyradio), with the
drones about where they will fly, since distance and WiFi both matter.

It sends small echo packets that the firmware returns unchanged, and times them. "1
connected" measures each drone with the others disconnected; "4 connected" measures all
of them at once. Meanwhile each drone streams the same 10 Hz position log as the flight
scripts, so the radio is as busy as in a sweep (--log-ms 0 turns that off).

What the numbers include
  rtt_*         Laptop -> radio -> drone -> radio -> laptop, including Python and USB
                time at both ends. One way is somewhere between 0 and rtt; half is only
                a rough guess, because the drone can answer only when it is polled.
  lost_pct      Echoes not back within --timeout. The radio link itself resends lost
                packets, so losses normally show up as a longer rtt instead.
  log_lost_pct  Position log packets that never arrived.
  log_late_p95  How much later than the promptest one the slowest 5% of log packets
                arrived (ms). This is delay variation, not total delay.

What they do NOT include: position latency. With Lighthouse the drone works out its own
position on board, and nothing about it crosses the radio. So this is a delay on commands
and logs; do not put it in CF_POSE_LATENCY_MS.

Output: runs_bench/radio_<k>/{pings.csv, summary.csv, meta.json}
"""
import argparse
import os
import struct
import threading
import time

import cflib.crtp
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.swarm import CachedCfFactory, Swarm
from cflib.crtp.crtpstack import CRTPPacket, CRTPPort

from bench_common import (ROOT, URI_HELP, add_drone_args, make_out_dir, mean, percentile,
                          pick_uris, std, write_csv, write_meta)
from fly_lawnmower_hw import HW_URIS, SIM_URIS

ECHO_CHANNEL = 0
# cflib runs its own pings on this channel, as '<Bd' with first byte 0. Using the same
# layout with another first byte makes cflib ignore ours, and us ignore cflib's.
PING_ID = 0x5A
PING_FORMAT = "<Bd"
# Same variables as the position log in fly_lawnmower_hw.py
LOG_VARS = ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
            "stabilizer.roll", "stabilizer.pitch")


class Pinger:
    """Sends numbered echo packets to one drone and records each round trip."""

    def __init__(self, cf):
        self.cf = cf
        self.sent = {}   # sequence number -> time sent
        self.rtt = {}    # sequence number -> round trip, seconds
        cf.add_header_callback(self._on_echo, CRTPPort.LINKCTRL, ECHO_CHANNEL)

    def _on_echo(self, packet):
        now = time.perf_counter()
        if len(packet.data) != struct.calcsize(PING_FORMAT):
            return
        ident, seq = struct.unpack(PING_FORMAT, packet.data)
        if ident == PING_ID and seq in self.sent and seq not in self.rtt:
            self.rtt[seq] = now - self.sent[seq]

    def run(self, rate_hz, seconds):
        period = 1.0 / rate_hz
        start = nxt = time.perf_counter()
        seq = 0
        while nxt < start + seconds:
            pk = CRTPPacket()
            pk.set_header(CRTPPort.LINKCTRL, ECHO_CHANNEL)
            pk.data = struct.pack(PING_FORMAT, PING_ID, float(seq))
            self.sent[float(seq)] = time.perf_counter()
            self.cf.send_packet(pk)
            seq += 1
            # If sending blocked for longer than a period, carry on from now
            # instead of catching up with a burst.
            nxt = max(nxt + period, time.perf_counter())
            time.sleep(max(0.0, nxt - time.perf_counter()))


def summarize_pings(sent, rtt, timeout):
    """sent: {seq: time}, rtt: {seq: seconds}. Replies later than timeout are lost."""
    ms = [r * 1000.0 for r in rtt.values() if r <= timeout]
    return {
        "pings": len(sent),
        "lost_pct": 100.0 * (1 - len(ms) / len(sent)) if sent else float("nan"),
        "rtt_mean_ms": mean(ms), "rtt_std_ms": std(ms),
        "rtt_p50_ms": percentile(ms, 50), "rtt_p95_ms": percentile(ms, 95),
        "rtt_p99_ms": percentile(ms, 99), "rtt_max_ms": max(ms, default=float("nan")),
    }


def summarize_log(samples, period_ms):
    """samples: [(drone timestamp in ms, arrival time in s)]. The drone's clock and ours
    have different zeros, so only the variation in delay can be seen."""
    if period_ms <= 0 or len(samples) < 2:
        return {"log_lost_pct": float("nan"), "log_late_p95_ms": float("nan")}
    stamps = [s[0] for s in samples]
    expected = round((max(stamps) - min(stamps)) / period_ms) + 1
    delay = [arrival * 1000.0 - stamp for stamp, arrival in samples]
    return {"log_lost_pct": max(0.0, 100.0 * (1 - len(set(stamps)) / expected)),
            "log_late_p95_ms": percentile(delay, 95) - min(delay)}


def measure(group, uris, args):
    """Connect the drones in group together and ping them all at once.
    Returns {drone: (Pinger, log samples)}."""
    results = {}
    start = threading.Barrier(len(group))
    factory = CachedCfFactory(rw_cache=os.path.join(ROOT, "cache"))

    def one(scf, idx):
        samples = []
        log = None
        try:
            if args.log_ms > 0:
                log = LogConfig(name="load", period_in_ms=args.log_ms)
                for v in LOG_VARS:
                    log.add_variable(v, "float")
                scf.cf.log.add_config(log)
                log.data_received_cb.add_callback(
                    lambda ts, _data, _cfg: samples.append((ts, time.perf_counter())))
                log.start()
            pinger = Pinger(scf.cf)
            time.sleep(1.0)     # let connection traffic (parameters, log setup) finish
            start.wait(timeout=60)
            samples.clear()
            pinger.run(args.rate, args.seconds)
            time.sleep(args.timeout)
        except Exception:
            start.abort()       # don't leave the other drones waiting
            raise
        finally:
            if log is not None:
                log.stop()
        results[idx] = (pinger, list(samples))

    with Swarm([uris[i] for i in group], factory=factory) as swarm:
        # Fetching all parameters can take seconds; finish it before timing anything.
        swarm.parallel_safe(lambda scf: scf.cf.param.get_value("stabilizer.estimator"))
        swarm.parallel_safe(one, args_dict={uris[i]: [i] for i in group})
    return results


def compare(rows, counts):
    """Print one line per number of connected drones, averaged over the drones."""
    print(f"\n{'connected':>9} {'drones':>6} {'median':>8} {'p95':>8} {'p99':>8} "
          f"{'max':>8} {'lost':>7} {'log lost':>9}   (round trip, ms)")
    medians = {}
    for n in counts:
        r = [x for x in rows if x["connected"] == n]
        if not r:
            print(f"{n:>9}   no data")
            continue

        def avg(key):
            return mean([x[key] for x in r])
        medians[n] = (avg("rtt_p50_ms"), avg("rtt_p95_ms"))
        print(f"{n:>9} {len(r):>6} {medians[n][0]:>8.2f} {medians[n][1]:>8.2f} "
              f"{avg('rtt_p99_ms'):>8.2f} {max(x['rtt_max_ms'] for x in r):>8.2f} "
              f"{avg('lost_pct'):>6.2f}% {avg('log_lost_pct'):>8.2f}%")
    if len(medians) > 1:
        a, b = min(medians), max(medians)
        print(f"\nGoing from {a} to {b} connected adds "
              f"{medians[b][0] - medians[a][0]:.2f} ms to the median round trip and "
              f"{medians[b][1] - medians[a][1]:.2f} ms to the 95th percentile.")


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    add_drone_args(p)
    p.add_argument("--counts", help="how many drones to connect at once, comma-separated "
                   "(default: 1 and all of --drones)")
    p.add_argument("--seconds", type=float, default=30.0, help="length of each measurement")
    p.add_argument("--rate", type=float, default=20.0, help="echoes per second per drone")
    p.add_argument("--timeout", type=float, default=1.0,
                   help="seconds after which an echo counts as lost")
    p.add_argument("--log-ms", type=int, default=100,
                   help="period of the background position log, ms (0 = none)")
    a = p.parse_args()
    if a.seconds <= 0 or a.rate <= 0 or a.timeout <= 0:
        p.error("--seconds, --rate and --timeout must be positive")
    if a.log_ms and not 10 <= a.log_ms <= 2540:
        p.error("--log-ms must be 0 or between 10 and 2540")
    return a


def main():
    args = parse_args()
    uris = pick_uris(args, HW_URIS, SIM_URIS)
    drones = list(uris)
    counts = (sorted({int(c) for c in args.counts.split(",")}) if args.counts
              else sorted({1, len(drones)}))
    if any(not 1 <= c <= len(drones) for c in counts):
        raise SystemExit(f"--counts must be between 1 and {len(drones)} (the drones given)")

    # With one connected, measure every drone in turn, so a drone with a poor link is not
    # mistaken for an effect of sharing the radio.
    plan = [(c, g) for c in counts
            for g in ([[i] for i in drones] if c == 1 else [drones[:c]])]
    print(f"{len(plan)} measurements of {args.seconds:g} s. Motors stay off.")

    cflib.crtp.init_drivers()
    out = make_out_dir("radiosim" if args.sim else "radio")
    write_meta(out, args, uris)
    rows, pings, failed = [], [], False
    for count, group in plan:
        print(f"  {count} connected: drone {', '.join(map(str, group))} ...", flush=True)
        try:
            results = measure(group, uris, args)
        except Exception as e:
            print(f"    FAILED: {e}\n    {URI_HELP}")
            failed = True
            continue
        for i in group:
            pinger, samples = results[i]
            rows.append({"connected": count, "drone": i, "label": args.label,
                         **summarize_pings(pinger.sent, pinger.rtt, args.timeout),
                         **summarize_log(samples, args.log_ms)})
            t0 = min(pinger.sent.values())
            for seq, t in pinger.sent.items():
                r = pinger.rtt.get(seq)
                pings.append({"connected": count, "drone": i, "seq": int(seq),
                              "sent_s": f"{t - t0:.4f}",
                              "rtt_ms": "" if r is None else f"{r * 1000:.3f}"})
        write_csv(os.path.join(out, "summary.csv"), rows)
        write_csv(os.path.join(out, "pings.csv"), pings)
        time.sleep(1.0)     # let the drones notice the disconnect

    if rows:
        compare(rows, counts)
    if args.sim:
        print("\nCrazySim has no radio: these times only show that the script works.")
    else:
        print("\nThis is a delay on commands and logs, not on position. "
              "Do not use it for CF_POSE_LATENCY_MS.")
    print(f"Saved to {out}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
