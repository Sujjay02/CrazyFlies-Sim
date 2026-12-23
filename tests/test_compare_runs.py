"""Score made-up lawnmower flights whose right answers are known.

Not covered on purpose: flights with a shifted origin, and flights that were cut short.
"""
import csv
import math

import numpy as np
import pytest

import compare_runs
from lawnmower_path import HEIGHT, N_DRONES, VELOCITY, spawn, strip_waypoints

WALL0 = 1.8e9          # wall-clock time at which the logs start
GROUND_S = 2.0         # time on the ground before take-off and after landing
CLIMB_S = 1.0


def path_length(i):
    pts = [spawn(i)] + strip_waypoints(i)
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def flight(i, t):
    """Position (N,3) at times t of a drone that flies the sweep perfectly."""
    pts = np.array([spawn(i)] + strip_waypoints(i))
    legs = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    start = GROUND_S + CLIMB_S
    at = start + np.concatenate([[0.0], np.cumsum(legs)]) / VELOCITY
    x, y = np.interp(t, at, pts[:, 0]), np.interp(t, at, pts[:, 1])
    z = np.interp(t, [GROUND_S, start, at[-1], at[-1] + CLIMB_S], [0.0, HEIGHT, HEIGHT, 0.0])
    return np.column_stack([x, y, z])


def duration(i):
    return 2 * (GROUND_S + CLIMB_S) + path_length(i) / VELOCITY


def write(path, header, rows):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def make_run(run_dir, lag_s=0.0, z_bias=0.0, edit=None, truth=True, wall=True, rtf=1.0):
    """One run folder. The estimate trails the truth by lag_s and sits z_bias too high;
    edit(i, xyz) can change drone i's estimate before it is written."""
    run_dir.mkdir(parents=True)
    for i in range(N_DRONES):
        t = np.arange(0.0, duration(i), 0.1)
        est = flight(i, t - lag_s) + [0.0, 0.0, z_bias]
        if edit:
            edit(i, est)
        rows = np.column_stack([t, est, WALL0 + t])
        header = ["t_s", "x", "y", "z", "wall_s"]
        n = 5 if wall else 4
        write(run_dir / f"drone{i}.csv", header[:n], rows[:, :n])
        if truth:
            t = np.arange(0.0, duration(i), 0.01)
            write(run_dir / f"truth_drone{i}.csv", ["sim_s", "wall_s", "x", "y", "z"],
                  np.column_stack([t * rtf, WALL0 + t, flight(i, t)]))
    return str(run_dir)


def test_distance_to_polyline():
    poly = np.array([[0.0, 0.0], [2.0, 0.0], [2.0, 1.0]])
    pts = np.array([[1.0, 0.0], [1.0, 0.3], [-3.0, 4.0], [2.5, 0.5]])
    assert compare_runs.dist_to_polyline(pts, poly) == pytest.approx([0.0, 0.3, 5.0, 0.5])


def test_perfect_flight_scores_no_error(tmp_path):
    s = compare_runs.score_run(make_run(tmp_path / "baseline_1"))
    for m in ("track_rmse", "track_max", "true_track_rmse", "true_track_max",
              "est_err_rms", "est_err_max", "z_over", "true_z_over"):
        assert s[m] == pytest.approx(0.0, abs=1e-6), m
    assert s["wp_miss_max"] < VELOCITY * 0.1        # at most one 10 Hz sample away
    assert s["t_air"] == pytest.approx(path_length(0) / VELOCITY + 2 * 0.7, abs=0.2)
    assert s["sep_min"] == pytest.approx(1.0, abs=1e-6)       # strips are 1 m apart
    assert s["true_sep_min"] == pytest.approx(1.0, abs=1e-6)
    assert s["est_lag_ms"] == pytest.approx(0.0, abs=0.5)
    assert s["rtf"] == pytest.approx(1.0)
    assert s["stall_pct"] == 0.0


def test_one_stray_sample_sets_the_maximum(tmp_path):
    def edit(i, est):
        if i == 2:
            k = int(np.argmax(est[:, 1]))     # at the far end of the strip
            est[k, 1] += 0.3
    s = compare_runs.score_run(make_run(tmp_path / "baseline_1", edit=edit))
    assert s["track_max"] == pytest.approx(0.3, abs=1e-6)
    assert 0.0 < s["track_rmse"] < 0.03
    assert s["true_track_max"] == pytest.approx(0.0, abs=1e-6)   # the drone did not move


def test_height_bias_shows_as_estimate_error_only(tmp_path):
    s = compare_runs.score_run(make_run(tmp_path / "baseline_1", z_bias=0.02))
    assert s["z_over"] == pytest.approx(0.02, abs=1e-6)
    assert s["true_z_over"] == pytest.approx(0.0, abs=1e-6)
    assert s["est_err_rms"] == pytest.approx(0.02, abs=1e-6)


@pytest.mark.parametrize("lag_ms", [-30.0, 12.0, 40.0])
def test_estimate_lag_is_recovered(tmp_path, lag_ms):
    s = compare_runs.score_run(make_run(tmp_path / "pose30_1", lag_s=lag_ms / 1000.0))
    assert s["est_lag_ms"] == pytest.approx(lag_ms, abs=1.0)


def test_slow_simulator_shows_in_rtf(tmp_path):
    s = compare_runs.score_run(make_run(tmp_path / "baseline_1", rtf=0.8))
    assert s["rtf"] == pytest.approx(0.8)


@pytest.mark.parametrize("missing", ["truth", "wall"])
def test_logs_without_truth_or_wall_clock_still_score(tmp_path, missing):
    s = compare_runs.score_run(make_run(tmp_path / "baseline_1", **{missing: False}))
    assert s["track_rmse"] == pytest.approx(0.0, abs=1e-6)
    assert all(math.isnan(s[m]) for m in compare_runs.TRUTH_METRICS)


def test_missing_or_empty_drone_log_is_not_scored(tmp_path):
    run = tmp_path / "baseline_1"
    make_run(run)
    write(run / "drone3.csv", ["t_s", "x", "y", "z", "wall_s"], [])
    assert compare_runs.score_run(str(run)) is None
    (run / "drone3.csv").unlink()
    assert compare_runs.score_run(str(run)) is None


def test_pose_configs_are_compared_with_pose30():
    configs = ["baseline", "pose30", "pose_lat50", "tau150"]
    assert compare_runs.reference_for("pose_lat50", configs) == "pose30"
    assert compare_runs.reference_for("pose30", configs) == "baseline"
    assert compare_runs.reference_for("tau150", configs) == "baseline"
    assert compare_runs.reference_for("pose_lat50", ["baseline"]) == "baseline"


def test_only_changes_of_2mm_or_more_are_starred(capsys):
    def runs(mean):
        return [{"track_rmse": mean + d} for d in (-1e-5, 0.0, 1e-5)]
    compare_runs.print_changes({"baseline": runs(0.010), "big": runs(0.020),
                                "tiny": runs(0.0115)}, ["track_rmse"], "title")
    lines = {ln.split()[0]: ln for ln in capsys.readouterr().out.splitlines() if ln}
    assert "+0.010*" in lines["big"]
    assert "*" not in lines["tiny"]


def test_command_line_writes_both_summaries(tmp_path, monkeypatch, capsys):
    make_run(tmp_path / "baseline_1")
    make_run(tmp_path / "baseline_2")
    make_run(tmp_path / "pose30_1", lag_s=0.02)
    (tmp_path / "noise_1").mkdir()            # nothing in it: skipped, not fatal
    monkeypatch.setattr("sys.argv", ["compare_runs.py", str(tmp_path)])
    assert compare_runs.main() == 0
    assert "noise_1" in capsys.readouterr().out
    with open(tmp_path / "summary_per_run.csv") as fh:
        assert [(r["config"], r["run"]) for r in csv.DictReader(fh)] == \
            [("baseline", "1"), ("baseline", "2"), ("pose30", "1")]
    with open(tmp_path / "summary_by_config.csv") as fh:
        by_config = {r["config"]: r for r in csv.DictReader(fh)}
    assert by_config["baseline"]["n"] == "2"
    assert float(by_config["pose30"]["est_lag_ms_mean"]) == pytest.approx(20.0, abs=1.0)
