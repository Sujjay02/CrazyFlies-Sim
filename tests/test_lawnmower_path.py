"""The sweep geometry: each drone stays in its own strip and covers its full length."""
import os

import pytest

from lawnmower_path import ARENA, N_DRONES, ROWS, spawn, strip_waypoints

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WIDTH = ARENA / N_DRONES


@pytest.mark.parametrize("i", range(N_DRONES))
def test_waypoints_stay_inside_the_drones_own_strip(i):
    for x, y in strip_waypoints(i):
        assert i * WIDTH < x < (i + 1) * WIDTH
        assert 0.0 <= y <= ARENA


@pytest.mark.parametrize("i", range(N_DRONES))
def test_waypoints_zigzag_from_one_end_to_the_other(i):
    pts = strip_waypoints(i)
    centre = (i + 0.5) * WIDTH
    ys = [y for _, y in pts]
    assert len(pts) == ROWS
    assert ys[0] == 0.0 and ys[-1] == ARENA and ys == sorted(ys)
    sides = [x > centre for x, _ in pts]
    assert all(a != b for a, b in zip(sides, sides[1:]))


def test_spawn_matches_the_simulators_spawn_list():
    with open(os.path.join(ROOT, "sim", "agents.txt")) as fh:
        agents = [tuple(float(v) for v in line.split(",")) for line in fh if line.strip()]
    assert agents == [spawn(i) for i in range(N_DRONES)]
