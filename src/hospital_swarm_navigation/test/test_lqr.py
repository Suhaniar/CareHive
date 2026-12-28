"""The LQR gains, the path geometry and the closed loop on a simulated robot."""

from math import cos, hypot, inf, pi, sin

from hospital_swarm_navigation.lqr import (lqr_gains, LqrConfig, Path, path_clearance,
                                           PathFollower)
import numpy as np
import pytest
from scipy.linalg import solve_continuous_are

CFG = LqrConfig()


def drive(points, start, seconds=200.0, cfg=CFG):
    """Drive a unicycle with Gazebo's acceleration limits; return the errors and the end pose."""
    follower, dt = PathFollower(Path(points), cfg), 0.05
    x, y, yaw = start
    v = w = 0.0
    errors = []
    for _ in range(int(seconds / dt)):
        out = follower.step(x, y, yaw, dt)
        assert abs(out.turn) <= cfg.max_turn and 0.0 <= out.speed <= cfg.max_speed
        v += np.clip(out.speed - v, -1.0 * dt, 1.0 * dt)
        w += np.clip(out.turn - w, -3.2 * dt, 3.2 * dt)
        x, y, yaw = x + v * cos(yaw) * dt, y + v * sin(yaw) * dt, yaw + w * dt
        errors.append(abs(out.lateral))
        if out.at_end:
            return np.array(errors), (x, y, yaw)
    raise AssertionError('the robot never reached the end of the path')


@pytest.mark.parametrize('speed', [0.05, 0.13, 0.26])
def test_gains_solve_the_riccati_equation(speed):
    a, b = np.array([[0.0, speed], [0.0, 0.0]]), np.array([[0.0], [1.0]])
    p = solve_continuous_are(a, b, np.diag([CFG.q_lateral, CFG.q_heading]), [[CFG.r_turn]])
    assert lqr_gains(CFG, speed) == pytest.approx((b.T @ p / CFG.r_turn)[0], rel=1e-6)


def test_straight_path_removes_a_lateral_offset():
    errors, end = drive([(0, 0), (5, 0)], (0.0, 0.3, 0.0))
    assert errors[-1] < 0.01
    assert hypot(end[0] - 5, end[1]) < 0.05


@pytest.mark.parametrize('turn', [1, -1])
def test_corner_and_curve_stay_close_to_the_path(turn):
    corner = [(0, 0), (3, 0), (3, 3 * turn)]
    errors, end = drive(corner, (0.0, 0.0, 0.0))
    assert errors.max() < 0.05
    assert hypot(end[0] - 3, end[1] - 3 * turn) < 0.05
    a = np.linspace(0, 1.5 * pi, 100)
    errors, _ = drive(np.c_[np.sin(a), turn * (1 - np.cos(a))], (0.0, 0.0, 0.0))
    assert errors.max() < 0.05


def test_turns_on_the_spot_when_facing_away():
    out = PathFollower(Path([(0, 0), (5, 0)]), CFG).step(0.0, 0.0, pi - 0.1, 0.05)
    assert out.speed == 0.0 and out.turn < 0.0
    _, end = drive([(0, 0), (3, 0)], (0.0, 0.0, pi))
    assert hypot(end[0] - 3, end[1]) < 0.05


def test_speed_limit_zero_stops_the_robot():
    out = PathFollower(Path([(0, 0), (5, 0)]), CFG, speed=0.2).step(1.0, 0.1, 0.2, 0.05, 0.0)
    assert (out.speed, out.turn) == (0.0, 0.0)


def test_align_turns_the_short_way_round():
    follower = PathFollower(Path([(0, 0), (1, 0)]), CFG)
    assert follower.align(3.0, -3.0, 0.05)[0] > 0.0
    assert follower.align(1.0, 1.01, 0.05) == (0.0, True)


def test_path_keeps_its_ends_and_even_spacing():
    path = Path([(0, 0), (0, 0), (2, 0), (2, 2)])
    assert path.points[0] == pytest.approx((0, 0)) and path.points[-1] == pytest.approx((2, 2))
    assert np.diff(path.s) == pytest.approx(0.05, abs=0.003)
    assert path.heading[-1] == pytest.approx(pi / 2, abs=0.02)


@pytest.mark.parametrize('points', [[(1, 2)], [(1, 2), (1, 2)], [(0, 0), (0.03, 0)]])
def test_very_short_paths_work(points):
    out = PathFollower(Path(points), CFG).step(*points[-1], 0.0, 0.05)
    assert out.at_end and out.speed == 0.0


def test_clearance_measures_along_the_path():
    path = Path([(0, 0), (5, 0)])
    ahead = path_clearance(path, 1.0, 3.0, np.array([[3.0, 0.1]]), 0.2)
    assert ahead == pytest.approx(1.85, abs=0.06)
    assert path_clearance(path, 1.0, 1.0, np.array([[3.0, 0.1]]), 0.2) == inf
    assert path_clearance(path, 0.0, 5.0, np.array([[3.0, 0.3]]), 0.2) == inf
    assert path_clearance(path, 0.0, 5.0, np.zeros((0, 2)), 0.2) == inf
