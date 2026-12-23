"""The CrazySim patches: how they apply, and what the position link does.

These use a stand-in file made of the text the patches look for. That the real, pinned
CrazySim still contains that text is checked by the pinned-versions job in CI.
"""
import os
import struct

import numpy as np
import pytest

import apply_motor_patch
import apply_pose_patch


@pytest.fixture
def stock(tmp_path):
    """A file with every distinct piece of text the patches replace, once each."""
    anchors = [a for _, _, edits in apply_pose_patch.GROUPS for a, _ in edits]
    anchors += [anchor for _, _, anchor, _ in apply_motor_patch.EDITS]
    unique = [a for a in dict.fromkeys(anchors)
              if not any(a != b and a in b for b in anchors)]
    path = tmp_path / "crazysim.py"
    path.write_text("\n".join(unique))
    return path


def motor_patch(path, monkeypatch):
    monkeypatch.setattr("sys.argv", ["apply_motor_patch.py", str(path)])
    return apply_motor_patch.main()


def test_patches_apply_once_and_keep_a_backup(stock, monkeypatch):
    before = stock.read_text()
    assert apply_pose_patch.apply(str(stock)) == 0
    assert motor_patch(stock, monkeypatch) == 0
    patched = stock.read_text()
    markers = [m for _, m, _ in apply_pose_patch.GROUPS]
    markers += [m for _, m, _, _ in apply_motor_patch.EDITS]
    assert all(patched.count(m) == 1 for m in markers)

    assert apply_pose_patch.apply(str(stock)) == 0
    assert motor_patch(stock, monkeypatch) == 0
    assert stock.read_text() == patched
    assert (stock.parent / "crazysim.py.orig").read_text() == before


def test_changed_crazysim_is_refused_and_left_alone(stock, monkeypatch):
    changed = stock.read_text().replace("time.perf_counter()", "time.monotonic()") \
        .replace("_load_motor_params()", "load_params()")
    stock.write_text(changed)
    assert apply_pose_patch.apply(str(stock)) == 1
    assert motor_patch(stock, monkeypatch) == 1
    assert stock.read_text() == changed
    assert not os.path.exists(str(stock) + ".orig")


class FakeSocket:
    def __init__(self):
        self.sent = []

    def sendto(self, packet, _addr):
        self.sent.append(struct.unpack("3d", packet))


DT = 0.001


def run_link(seconds=1.0, **settings):
    """Step a PoseLink with the drone at x = time. Returns (time sent, x sent) rows."""
    scope = {"np": np, "os": os,
             "make_pose_packet": lambda pos, _quat: struct.pack("3d", *pos)}
    exec(apply_pose_patch.POSE_LINK, scope)
    link = scope["PoseLink"](rng=np.random.default_rng(1), **settings)
    sock, out = FakeSocket(), []
    for n in range(round(seconds / DT)):
        t = n * DT
        link.step(sock, None, t, DT, np.array([t, 0.0, 0.0]), None)
        out += [(t, p[0]) for p in sock.sent]
        sock.sent.clear()
    return np.array(out)


def test_link_with_no_settings_sends_every_exact_pose():
    sent = run_link()
    assert len(sent) == 1000
    assert np.array_equal(sent[:, 0], sent[:, 1])


def test_link_rate():
    assert len(run_link(seconds=2.0, rate_hz=30)) == pytest.approx(60, abs=1)


def test_link_latency():
    sent = run_link(rate_hz=30, latency_ms=50)
    assert sent[:, 0] - sent[:, 1] == pytest.approx(0.050, abs=1e-6)


def test_link_dropout():
    assert len(run_link(seconds=5.0, dropout=0.3)) == pytest.approx(3500, abs=150)
    assert len(run_link(dropout=1.0)) == 0


def test_link_noise():
    sent = run_link(seconds=5.0, noise_std=0.02)
    assert np.std(sent[:, 1] - sent[:, 0]) == pytest.approx(0.02, rel=0.1)


def test_link_rejects_impossible_settings():
    with pytest.raises(ValueError):
        run_link(dropout=1.5)
