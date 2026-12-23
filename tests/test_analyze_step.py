"""Score made-up step responses whose right answers follow from a formula."""
import csv
import json
import math

import numpy as np
import pytest

import analyze_step

WALL0 = 1.8e9
AMP = 0.4
HOLD_S = 4.0
STEPS = 4              # out, back, out, back


def first_order(dead_s, tau_s, gain=1.0):
    """Nothing for dead_s, then an exponential approach to gain x the step."""
    return lambda t: gain * np.where(t > dead_s, 1.0 - np.exp(-(t - dead_s) / tau_s), 0.0)


def second_order(zeta, wn):
    wd = wn * math.sqrt(1.0 - zeta ** 2)
    return lambda t: 1.0 - np.exp(-zeta * wn * t) * (
        np.cos(wd * t) + zeta * wn / wd * np.sin(wd * t))


def score_one(response, c_prev=0.0, c_new=AMP):
    t = np.arange(-1.0, HOLD_S, 0.01)
    e = c_prev + (c_new - c_prev) * np.where(t >= 0, response(np.maximum(t, 0.0)), 0.0)
    return analyze_step.score_step(t, e, 0.0, c_prev, c_new, HOLD_S, c_new - c_prev)


@pytest.mark.parametrize("c_prev, c_new", [(0.0, AMP), (AMP, 0.0)])
def test_first_order_step(c_prev, c_new):
    s = score_one(first_order(0.1, 0.3), c_prev, c_new)
    assert s["delay_s"] == pytest.approx(0.1 + 0.3 * math.log(1 / 0.95), abs=0.005)
    assert s["rise_s"] == pytest.approx(0.3 * math.log(9), abs=0.005)
    assert s["settle_s"] == pytest.approx(0.1 + 0.3 * math.log(20), abs=0.02)
    assert s["overshoot_pct"] == pytest.approx(0.0, abs=0.01)
    assert s["sse_m"] == pytest.approx(0.0, abs=1e-4)


def test_overshoot_of_a_second_order_step():
    zeta = 0.5
    expected = 100.0 * math.exp(-math.pi * zeta / math.sqrt(1.0 - zeta ** 2))
    assert score_one(second_order(zeta, 5.0))["overshoot_pct"] == pytest.approx(expected, abs=0.1)


@pytest.mark.parametrize("c_prev, c_new", [(0.0, AMP), (AMP, 0.0)])
def test_stopping_past_the_target_is_a_positive_error_either_way(c_prev, c_new):
    s = score_one(first_order(0.0, 0.2, gain=1.1), c_prev, c_new)
    assert s["sse_m"] == pytest.approx(0.1 * AMP, abs=1e-4)
    assert math.isnan(s["settle_s"])            # 10% off is outside the 5% band


def test_drone_that_started_in_the_wrong_place_is_not_scored():
    t = np.arange(-1.0, HOLD_S, 0.01)
    e = np.full(len(t), AMP)                    # already at the target
    assert analyze_step.score_step(t, e, 0.0, 0.0, AMP, HOLD_S, AMP) is None


def write(path, header, rows):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def make_run(run_dir, tau_s=0.3, thrust=36000.0):
    """One run folder: hover, then STEPS steps along x, alternately out and back."""
    run_dir.mkdir(parents=True)
    t = np.arange(0.0, HOLD_S * (STEPS + 1), 0.01)
    respond = first_order(0.1, tau_s)
    cmd, est = np.zeros(len(t)), np.zeros(len(t))
    for n in range(1, STEPS + 1):
        sign, after = (1.0 if n % 2 else -1.0), t >= n * HOLD_S - 1e-9
        cmd[after] += sign * AMP
        est[after] += sign * AMP * respond(t[after] - n * HOLD_S)
    zero, wall = np.zeros(len(t)), WALL0 + t
    write(run_dir / "drone0.csv", ["t_s", "x", "y", "z", "wall_s"],
          np.column_stack([t, est, zero, zero + 0.5, wall]))
    write(run_dir / "cmd.csv", ["wall_s", "x", "y", "z"],
          np.column_stack([wall, cmd, zero, zero + 0.5])[::2])
    write(run_dir / "att.csv", ["wall_s", "roll", "pitch", "thrust"],
          np.column_stack([wall, zero, zero, zero + thrust]))
    write(run_dir / "vbat.csv", ["wall_s", "vbat"], [[WALL0, 4.0], [WALL0 + 1, 3.8]])
    (run_dir / "meta.json").write_text(json.dumps({"args": {"axis": "x", "amp": AMP, "drone": 0}}))


def test_whole_run(tmp_path):
    make_run(tmp_path / "baseline_1")
    s = analyze_step.score_run(str(tmp_path / "baseline_1"))
    assert s["n_steps"] == STEPS
    for d in ("out", "back"):
        assert s[f"{d}_rise_s"] == pytest.approx(0.3 * math.log(9), abs=0.01)
        assert s[f"{d}_sse_m"] == pytest.approx(0.0, abs=1e-3)
    assert s["hover_thrust"] == 36000.0
    assert s["vbat_mean"] == pytest.approx(3.9)


def test_run_without_logs_is_not_scored(tmp_path):
    assert analyze_step.score_run(str(tmp_path)) is None


def test_command_line_reports_gap_and_failed_flights(tmp_path, monkeypatch, capsys):
    make_run(tmp_path / "hw_1", tau_s=0.4, thrust=40000.0)
    make_run(tmp_path / "baseline_1")
    (tmp_path / "baseline_2" / "failed").mkdir(parents=True)
    monkeypatch.setattr("sys.argv", ["analyze_step.py", str(tmp_path)])
    assert analyze_step.main() == 0
    out = capsys.readouterr().out
    assert "baseline: 1 of 2 flights failed" in out
    gap = out[out.index("Gap to hardware"):].splitlines()[2].split()
    assert gap[0] == "baseline" and gap[-1] == "-4000"
    assert float(gap[2]) == pytest.approx(-0.1 * math.log(9), abs=0.01)     # rise_s
    with open(tmp_path / "summary_step_by_config.csv") as fh:
        assert [r["config"] for r in csv.DictReader(fh)] == ["baseline", "hw"]
