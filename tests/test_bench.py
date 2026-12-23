"""Tests for the two bench measurement scripts, against a stand-in drone with known
noise, dropout and delay. Run from the repo root, no hardware or simulator needed:

    python3 -m unittest tests.test_bench -v
"""
import argparse
import contextlib
import csv
import glob
import io
import math
import os
import random
import struct
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), "flight")]

try:
    import cflib  # noqa: F401
except ImportError:
    raise unittest.SkipTest("cflib is not installed")

import bench_common
import bench_lighthouse_noise as lh
import bench_radio_latency as radio
from fake_crazyflie import FakeCrazyflie

LINK, LOGGING, PARAM, MEMORY, PLATFORM, SETPOINT = 15, 5, 2, 4, 13, 3


class Calculations(unittest.TestCase):
    def test_percentile(self):
        self.assertEqual(bench_common.percentile([4, 1, 3, 2], 50), 2.5)
        self.assertEqual(bench_common.percentile([1, 2, 3], 100), 3)
        self.assertTrue(math.isnan(bench_common.percentile([], 50)))

    def test_pings_later_than_timeout_are_lost(self):
        s = radio.summarize_pings({i: 0.0 for i in range(4)}, {0: 0.002, 1: 0.004, 2: 3.0}, 1.0)
        self.assertEqual(s["lost_pct"], 50.0)
        self.assertAlmostEqual(s["rtt_p50_ms"], 3.0)

    def test_log_loss_from_missing_timestamps(self):
        s = radio.summarize_log([(t, t / 1000.0 + 5) for t in range(0, 1000, 100)
                                 if t != 300], 100)
        self.assertAlmostEqual(s["log_lost_pct"], 10.0)
        self.assertAlmostEqual(s["log_late_p95_ms"], 0.0, places=6)

    def test_rate_noise_and_dropout_from_polled_position(self):
        rng = random.Random(3)
        samples, pos, due = [], (0, 0, 0), 0.0
        for k in range(12000):                      # 120 s polled at 100 Hz
            t = k * 0.01
            while due <= t:
                due += 1 / 30
                if rng.random() >= 0.2:
                    pos = tuple(rng.gauss(0, 0.01) for _ in range(3))
            samples.append((t, *pos))
        r = lh.position_stats(samples)
        self.assertAlmostEqual(r["raw_pos_hz"], 24, delta=1)
        self.assertAlmostEqual(r["gap_dropout_pct"], 20, delta=3)
        self.assertAlmostEqual(r["noise_mm"], 10, delta=0.5)
        self.assertAlmostEqual(r["jitter_mm"], 10, delta=0.5)

    def test_slow_wander_is_not_jitter(self):
        rng = random.Random(3)
        samples = [(k * 0.02, *[0.01 * math.sin(k / 300) + rng.gauss(0, 0.001)] * 3)
                   for k in range(6000)]
        r = lh.position_stats(samples)
        self.assertGreater(r["noise_mm"], 6)
        self.assertAlmostEqual(r["jitter_mm"], 1, delta=0.1)

    def test_unchanging_position_gives_no_figures(self):
        r = lh.position_stats([(k * 0.01, 1.0, 1.0, 0.0) for k in range(500)])
        self.assertTrue(math.isnan(r["noise_mm"]))

    def test_simulator_settings(self):
        s = lh.sim_settings([{"noise_mm": 2.0, "dropout_pct": 10.0, "filter_hz": 45.0,
                              "filter_trust": 5.0}])
        self.assertAlmostEqual(s["rate_hz"], 50.0)      # 45 per second after 10% loss
        self.assertAlmostEqual(s["ext_pos_std"], 0.01)

    def test_uris_follow_drone_order(self):
        a = argparse.Namespace(drones="2,0", uris="radio://b,radio://a", sim=False)
        self.assertEqual(bench_common.pick_uris(a, [], []), {2: "radio://b", 0: "radio://a"})
        a.uris = "radio://a"
        with self.assertRaises(SystemExit):
            bench_common.pick_uris(a, [], [])


class AgainstStandIn(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        for m in (bench_common, lh, radio):
            p = mock.patch.object(m, "ROOT", self.tmp.name)
            p.start()
            self.addCleanup(p.stop)

    def fake(self, **kw):
        f = FakeCrazyflie(**kw)
        self.addCleanup(f.close)
        return f

    def run_script(self, module, *argv):
        out = io.StringIO()
        with mock.patch.object(sys, "argv", ["x", *argv]), contextlib.redirect_stdout(out):
            code = module.main()
        rows = []
        for path in glob.glob(os.path.join(self.tmp.name, "runs_bench", "*", "summary.csv")):
            with open(path) as f:
                rows += list(csv.DictReader(f))
        return code, rows, out.getvalue()

    def assert_never_commanded(self, fake):
        """No arming, take-off or movement command. cflib itself sends one all-zero
        setpoint (zero thrust) when it disconnects, which is allowed."""
        self.assertLessEqual(fake.ports_seen,
                             {LINK, LOGGING, PARAM, MEMORY, PLATFORM, SETPOINT})
        for payload in fake.setpoints:
            self.assertEqual(struct.unpack("<fffH", payload), (0, 0, 0, 0))

    def test_radio_latency(self):
        fakes = [self.fake(echo_delay=d, echo_loss=0.1) for d in (0.02, 0.04)]
        code, rows, text = self.run_script(
            radio, "--drones", "0,1", "--uris", ",".join(f.uri for f in fakes),
            "--seconds", "5", "--rate", "50", "--timeout", "0.5")
        self.assertEqual(code, 0, text)
        self.assertEqual([(r["connected"], r["drone"]) for r in rows],
                         [("1", "0"), ("1", "1"), ("2", "0"), ("2", "1")])
        for r in rows:
            delay = 20 if r["drone"] == "0" else 40
            self.assertGreaterEqual(float(r["rtt_p50_ms"]), delay)
            self.assertLess(float(r["rtt_p50_ms"]), delay + 8)
            self.assertAlmostEqual(float(r["lost_pct"]), 10, delta=7)
            self.assertLess(float(r["log_lost_pct"]), 5)
        for f in fakes:
            self.assert_never_commanded(f)

    def test_lighthouse(self):
        f = self.fake(noise_m=0.002, dropout=0.1, sweep_noise=0.0002, filter_hz=45)
        code, rows, text = self.run_script(lh, "--drones", "0", "--uris", f.uri,
                                           "--seconds", "12", "--settle", "0")
        self.assertEqual(code, 0, text)
        r = {k: float(v) for k, v in rows[0].items() if k != "label"}
        self.assertEqual(r["stations_seen"], 2)
        self.assertAlmostEqual(r["raw_hz"], 90, delta=5)
        self.assertAlmostEqual(r["dropout_pct"], 10, delta=4)
        self.assertAlmostEqual(r["filter_hz"], 45, delta=0.1)
        self.assertAlmostEqual(r["noise_mm"], 2, delta=0.3)
        self.assertAlmostEqual(r["sweep_noise_mrad"], 0.2, delta=0.03)
        self.assertAlmostEqual(r["filter_trust"], 5, delta=0.8)
        self.assertIn("[pose_hw]=", text)
        self.assertEqual(f.param("lighthouse.method"), 1)            # put back
        self.assertEqual(f.param("locSrv.enLhAngleStream"), 0)
        self.assertIn(("lighthouse.method", 0), f.written)
        self.assert_never_commanded(f)

    def test_lighthouse_not_calibrated(self):
        f = self.fake(status=1)
        code, rows, text = self.run_script(lh, "--drones", "0", "--uris", f.uri,
                                           "--seconds", "2", "--settle", "0")
        self.assertEqual((code, rows), (1, []))
        self.assertIn("geometry or calibration is missing", text)
        self.assertEqual(f.written, [])

    def test_settings_put_back_after_failure(self):
        f = self.fake()
        real = lh.record

        def failing(cf, name, *a, **kw):
            if name == "raw":
                raise RuntimeError("stopped halfway")
            return real(cf, name, *a, **kw)
        with mock.patch.object(lh, "record", failing):
            code, _, _ = self.run_script(lh, "--drones", "0", "--uris", f.uri,
                                         "--seconds", "2", "--settle", "0")
        self.assertEqual(code, 1)
        self.assertEqual(f.param("lighthouse.method"), 1)


if __name__ == "__main__":
    unittest.main()
