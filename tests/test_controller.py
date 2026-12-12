import math

import pytest

from aeb.controller import AEBController, AEBConfig, Stage, compute_ttc
from aeb.geometry import in_path, pure_pursuit_steer


def test_ttc():
    assert compute_ttc(20.0, 10.0) == pytest.approx(2.0)
    assert math.isinf(compute_ttc(20.0, 0.0))
    assert math.isinf(compute_ttc(20.0, -3.0))
    assert math.isinf(compute_ttc(None, None))


@pytest.mark.parametrize("gap,closing,stage", [
    (50, 10, Stage.NONE), (22, 10, Stage.WARNING), (13, 10, Stage.PARTIAL),
    (8, 10, Stage.FULL), (1.0, 1.0, Stage.FULL), (5, 0, Stage.NONE),
])
def test_stages(gap, closing, stage):
    assert AEBController().step(10.0, gap, closing).stage == stage


def test_no_obstacle():
    out = AEBController().step(13.9, None, None)
    assert out.stage == Stage.NONE and out.brake == 0


def test_hold_after_stop():
    c = AEBController()
    c.step(10, 5, 10)
    assert c.step(0.1, 2, 0.0).stage == Stage.HOLD
    assert c.step(0.0, 2, 0.0).brake == 1.0


def simulate(v0, gap0, lead_speed=0.0, lead_decel=0.0, lead_brake_at=0.0, dt=0.05, lag=0.2):
    """1-D kinematic check: brake b gives b*8 m/s^2 after an actuation lag."""
    c, cfg = AEBController(), AEBConfig()
    v, gap, vl, t = v0, gap0, lead_speed, 0.0
    pending = [0.0] * int(lag / dt)
    while t < 15:
        out = c.step(v, gap, v - vl)
        pending.append(out.brake)
        b = pending.pop(0)
        v = max(0.0, v - b * cfg.max_decel * dt)
        if t >= lead_brake_at:
            vl = max(0.0, vl - lead_decel * dt)
        gap -= (v - vl) * dt
        if gap <= 0:
            return False, gap
        if v == 0 and vl == 0:
            return True, gap
        t += dt
    return True, gap


@pytest.mark.parametrize("kmh", [20, 30, 40, 50])
def test_stops_for_stationary_target(kmh):
    ok, gap = simulate(kmh / 3.6, 60)
    assert ok and gap > 0.3


def test_stops_when_lead_brakes_hard():
    v = 50 / 3.6
    ok, gap = simulate(v, 15, lead_speed=v, lead_decel=8.0, lead_brake_at=3.0)
    assert ok


def test_in_path():
    assert in_path(20, 0.0, 0.0, 10, 1.0, 1.0)
    assert not in_path(20, 4.0, 0.0, 10, 1.0, 1.0)      # adjacent lane, not moving
    assert in_path(30, 4.5, -1.4, 10, 1.0, 0.3)         # pedestrian walking in
    assert not in_path(20, 4.5, 1.4, 10, 1.0, 0.3)      # walking away
    assert not in_path(-5, 0.0, 0.0, 10, 1.0, 1.0)      # behind


def test_steer_sign():
    assert pure_pursuit_steer(10, 1) > 0
    assert pure_pursuit_steer(10, -1) < 0
    assert pure_pursuit_steer(10, 0) == 0
