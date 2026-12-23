"""Checks gap_analysis.py on made-up scores whose answer is known.

Run from the repo root:  python3 -m unittest discover tests
"""
import contextlib
import csv
import io
import os
import random
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "analysis"))

import gap_analysis as ga


def runs_at(means, sd=0.0, n=5, seed=0):
    """config -> n runs scattered symmetrically around a mean track_rmse."""
    rng = random.Random(seed)
    out = {}
    for cfg, mean in means.items():
        noise = [rng.gauss(0, sd) for _ in range(n)]
        out[cfg] = [{"track_rmse": mean + e} for e in noise]
    return out


def shares(result):
    return {r["name"]: r["share"] for r in result["rows"]}


class Split(unittest.TestCase):
    def test_known_split_with_interaction(self):
        # nav alone +10, control alone +4, together +18 (interaction +4), hardware +20
        r, = ga.analyse(runs_at({ga.HW: .024, "baseline": .004, "pose_all": .014,
                                 "control_all": .008, "all": .022}))
        s = shares(r)
        self.assertEqual(r["method"], "joint")
        self.assertAlmostEqual(s["navigation"], 0.60)
        self.assertAlmostEqual(s["control"], 0.30)
        self.assertAlmostEqual(s["unexplained"], 0.10)
        self.assertAlmostEqual(s["interaction"], 0.20)

    def test_additive_fallback_is_marked_and_sums_to_one(self):
        r, = ga.analyse(runs_at({ga.HW: .024, "baseline": .004, "pose_all": .014,
                                 "control_all": .008}))
        self.assertEqual(r["method"], "additive")
        self.assertAlmostEqual(sum(shares(r).values()), 1.0)

    def test_no_remainder_without_control_runs(self):
        r, = ga.analyse(runs_at({ga.HW: .024, "baseline": .004, "pose_all": .014}))
        self.assertEqual(r["method"], "partial")
        self.assertNotIn("unexplained", shares(r))
        self.assertIsNone(ga.headline(r, "hardware"))

    def test_overshoot_and_wrong_way_are_not_clipped(self):
        r, = ga.analyse(runs_at({ga.HW: .024, "baseline": .004, "tau150": .044,
                                 "mass110": .002}))
        self.assertAlmostEqual(shares(r)["tau150"], 2.0)
        self.assertAlmostEqual(shares(r)["mass110"], -0.1)

    def test_pose_factors_are_measured_from_pose30(self):
        r, = ga.analyse(runs_at({ga.HW: .024, "baseline": .004, "pose30": .014,
                                 "pose_noise1": .016}))
        self.assertAlmostEqual(shares(r)["pose30"], 0.5)
        self.assertAlmostEqual(shares(r)["pose_noise1"], 0.1)


class SmallGap(unittest.TestCase):
    def test_no_share_when_gap_is_below_the_floor(self):
        r, = ga.analyse(runs_at({ga.HW: .005, "baseline": .004, "pose_all": .014}))
        self.assertEqual(r["status"], "too small to matter")
        self.assertEqual(set(shares(r).values()), {None})
        self.assertAlmostEqual(r["rows"][0]["effect"], .010)

    def test_no_share_when_gap_is_lost_in_the_spread(self):
        runs = {ga.HW: [{"track_rmse": v} for v in (.001, .020, .009)],
                "baseline": [{"track_rmse": v} for v in (.002, .012, .001)]}
        r, = ga.analyse(runs)
        self.assertEqual(r["status"], "not clearly different from zero")

    def test_single_hardware_run_gives_a_share_without_interval(self):
        runs = runs_at({"baseline": .004, "pose_all": .014}, sd=.0005)
        runs[ga.HW] = [{"track_rmse": .024}]
        r, = ga.analyse(runs)
        self.assertIsNotNone(r["rows"][0]["share"])
        self.assertIsNone(r["rows"][0]["share_ci"])


class Intervals(unittest.TestCase):
    def test_share_interval_covers_the_truth_about_95_percent_of_the_time(self):
        means = {ga.HW: .014, "baseline": .004, "pose_all": .010, "control_all": .006,
                 "all": .012}
        truth = {"navigation": 0.6, "control": 0.2, "unexplained": 0.2}
        hits, trials = dict.fromkeys(truth, 0), 1500
        for seed in range(trials):
            r, = ga.analyse(runs_at(means, sd=.0015, seed=seed))
            for x in r["rows"]:
                if x["name"] in truth:
                    lo, hi = x["share_ci"]
                    hits[x["name"]] += lo <= truth[x["name"]] <= hi
        for name, h in hits.items():
            self.assertGreater(h / trials, 0.93, name)
            self.assertLess(h / trials, 0.985, name)


class Files(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = tmp.name

    def folder(self, name, means, first=1, n=3, step=.0001):
        d = os.path.join(self.dir, name)
        os.makedirs(d)
        with open(os.path.join(d, "summary_per_run.csv"), "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["config", "run", "track_rmse"])
            for cfg, mean in means.items():
                for k in range(n):
                    w.writerow([cfg, first + k, mean + (first + k) * step])
        return d

    def run_main(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = ga.main(list(argv))
        return code, out.getvalue()

    def test_stand_in_is_labelled_everywhere(self):
        sim = self.folder("sim", {"baseline": .004, "pose_all": .014})
        ref = self.folder("ref", {"pose_all": .014}, first=101, step=.00001)
        code, text = self.run_main(sim, "--stand-in", ref, "pose_all")
        self.assertEqual(code, 0)
        self.assertTrue(text.startswith("*** SIMULATED STAND-IN"))
        self.assertNotIn("gap_analysis.csv", [f for f in os.listdir(sim)])
        with open(os.path.join(sim, "STANDIN_gap_analysis.csv")) as fh:
            self.assertTrue(all(r["reference"].startswith("SIMULATED STAND-IN")
                                for r in csv.DictReader(fh)))

    def test_stand_in_is_never_compared_with_itself(self):
        sim = self.folder("sim", {"baseline": .004, "pose_all": .014})
        self.assertNotIn("pose_all", ga.gather([sim], (sim, "pose_all")))
        copy = self.folder("copy", {"pose_all": .014})
        with self.assertRaises(SystemExit):
            ga.gather([sim], (copy, "pose_all"))

    def test_stand_in_is_refused_next_to_real_hardware(self):
        sim = self.folder("sim", {"baseline": .004, "hw": .02, "pose_all": .014})
        with self.assertRaises(SystemExit):
            ga.gather([sim], (sim, "pose_all"))

    def test_hardware_in_its_own_folder(self):
        sim = self.folder("sim", {"baseline": .004, "pose_all": .014, "control_all": .008,
                                  "all": .018})
        hw = self.folder("hw", {"hw": .024})
        code, text = self.run_main(sim, hw)
        self.assertEqual(code, 0)
        self.assertNotIn("STAND-IN", text)
        self.assertIn("Of the track_rmse gap to hardware, navigation closes 50%", text)
        self.assertTrue(os.path.exists(os.path.join(sim, "gap_analysis.csv")))


if __name__ == "__main__":
    unittest.main()
