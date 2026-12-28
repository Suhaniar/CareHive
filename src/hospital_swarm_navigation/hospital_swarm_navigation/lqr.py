"""
LQR path following for a differential-drive robot. No ROS in here, so it can be unit-tested.

The robot's error relative to the path is e = [lateral offset, heading error]. At forward speed v,
for small errors:

    d(lateral)/dt = v * heading
    d(heading)/dt = w - v * curvature

LQR finds the turn rate that minimises the integral of
q_lateral * lateral^2 + q_heading * heading^2 + r_turn * u^2, where u is the turn rate on top of
what the path's own curvature needs. For this model the Riccati equation has an exact solution, see
lqr_gains(). The gains depend on v, so they are recomputed at every step.

The forward speed is not part of the LQR. It follows a profile: slow in bends and before the goal.
At v = 0 a lateral error cannot be corrected at all, so a large heading error is removed by turning
on the spot first.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, sin, sqrt

import numpy as np

STEP = 0.05  # [m] spacing of the points in a Path


def wrap(angle: float) -> float:
    return atan2(sin(angle), cos(angle))


@dataclass(frozen=True)
class LqrConfig:
    """Weights, limits and tolerances (see config/navigator.yaml)."""

    q_lateral: float = 4.0
    q_heading: float = 1.0
    r_turn: float = 1.0
    max_speed: float = 0.22
    min_speed: float = 0.04
    max_turn: float = 1.2
    bend_turn: float = 0.6
    accel: float = 0.4
    decel: float = 0.15
    turn_accel: float = 1.5
    spin_start: float = 0.8
    spin_stop: float = 0.1
    goal_yaw_tolerance: float = 0.05


def lqr_gains(cfg: LqrConfig, speed: float) -> tuple[float, float]:
    """Return the gains [1/(m s), 1/s] on the lateral and the heading error."""
    lateral = sqrt(cfg.q_lateral / cfg.r_turn)
    return lateral, sqrt(cfg.q_heading / cfg.r_turn + 2.0 * speed * lateral)


class Path:
    """A smooth line with evenly spaced points, and its heading and curvature."""

    def __init__(self, points: np.ndarray, smoothing: float = 0.15) -> None:
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        keep = np.r_[True, np.hypot(*np.diff(points, axis=0).T) > 1e-6]
        points = self._resample(points[keep])
        if len(points) >= 4 and smoothing > 0.0:
            points = self._resample(self._smooth(points, smoothing / STEP))
        self.points = points
        steps = np.diff(points, axis=0)
        self.s = np.r_[0.0, np.cumsum(np.hypot(*steps.T))]
        if len(points) < 2:
            self.heading = self.curvature = np.zeros(len(points))
            return
        middle = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
        self.heading = np.r_[middle[0], (middle[:-1] + middle[1:]) / 2.0, middle[-1]]
        self.curvature = np.gradient(self.heading, self.s)

    @property
    def length(self) -> float:
        return float(self.s[-1])

    @staticmethod
    def _resample(points: np.ndarray) -> np.ndarray:
        if len(points) < 2:
            return points
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(points, axis=0).T))]
        at = np.linspace(0.0, s[-1], max(2, int(round(s[-1] / STEP)) + 1))
        return np.c_[np.interp(at, s, points[:, 0]), np.interp(at, s, points[:, 1])]

    @staticmethod
    def _smooth(points: np.ndarray, sigma: float) -> np.ndarray:
        """Gaussian average along the line; mirroring at the ends keeps them in place."""
        n = min(int(3 * sigma), len(points) - 1)
        weights = np.exp(-0.5 * (np.arange(-n, n + 1) / sigma) ** 2)
        padded = np.r_[2 * points[0] - points[n:0:-1], points,
                       2 * points[-1] - points[-2:-n - 2:-1]]
        return np.c_[tuple(np.convolve(padded[:, i], weights / weights.sum(), 'valid')
                           for i in range(2))]


@dataclass(frozen=True)
class Tracking:
    """What the controller did in one step."""

    speed: float
    turn: float
    lateral: float
    heading: float
    remaining: float
    at_end: bool


class PathFollower:
    """Follow one path from its start to its end."""

    def __init__(self, path: Path, cfg: LqrConfig, speed: float = 0.0, turn: float = 0.0) -> None:
        self.path = path
        self.cfg = cfg
        self._index = 0
        self._spinning = False
        self._speed, self._turn = speed, turn
        # Fastest speed at each point that keeps the turn rate in bends, with time to brake.
        limit = np.minimum(cfg.max_speed, cfg.bend_turn / np.maximum(abs(path.curvature), 1e-6))
        for i in range(len(limit) - 2, -1, -1):
            ds = path.s[i + 1] - path.s[i]
            limit[i] = min(limit[i], sqrt(limit[i + 1] ** 2 + 2.0 * cfg.decel * ds))
        self._limit = np.maximum(limit, cfg.min_speed)

    @property
    def progress(self) -> float:
        """Distance along the path so far [m]."""
        return float(self.path.s[self._index])

    def step(self, x: float, y: float, yaw: float, dt: float,
             speed_limit: float = float('inf')) -> Tracking:
        """Return the command for the robot's pose; speed_limit = 0 stops it on the spot."""
        path, cfg = self.path, self.cfg
        # Look only a little way ahead, so a path that passes close to itself is not cut short.
        window = path.points[self._index:self._index + 21]
        self._index += int(np.argmin(np.hypot(window[:, 0] - x, window[:, 1] - y)))
        i = self._index
        tangent = path.heading[i]
        dx, dy = x - path.points[i, 0], y - path.points[i, 1]
        along = dx * cos(tangent) + dy * sin(tangent)
        lateral = -dx * sin(tangent) + dy * cos(tangent)
        curvature = path.curvature[i]
        heading = wrap(yaw - tangent - curvature * along)
        remaining = max(0.0, path.length - path.s[i] - along)
        at_end = i == len(path.points) - 1 and along >= -0.02

        if abs(heading) > cfg.spin_start:
            self._spinning = True
        elif abs(heading) < cfg.spin_stop:
            self._spinning = False

        if at_end or speed_limit <= 0.0:
            speed, turn = 0.0, 0.0
        elif self._spinning:
            speed, turn = 0.0, self._spin(heading)
        else:
            speed = min(self._limit[i], sqrt(2.0 * cfg.decel * remaining), speed_limit)
            speed = max(speed * max(0.3, cos(heading)), min(cfg.min_speed, speed_limit))
            speed = min(speed, self._speed + cfg.accel * dt)
            k_lateral, k_heading = lqr_gains(cfg, speed)
            turn = speed * curvature - k_lateral * lateral - k_heading * heading
        return self._output(speed, turn, dt, lateral, heading, remaining, at_end)

    def align(self, yaw: float, goal_yaw: float, dt: float) -> tuple[float, bool]:
        """Turn on the spot to goal_yaw. Return the turn rate and whether it is reached."""
        error = wrap(yaw - goal_yaw)
        done = abs(error) < self.cfg.goal_yaw_tolerance
        out = self._output(0.0, 0.0 if done else self._spin(error), dt, 0.0, error, 0.0, True)
        return out.turn, done

    def _spin(self, error: float) -> float:
        rate = min(self.cfg.max_turn, sqrt(abs(error) * self.cfg.turn_accel), 2.0 * abs(error))
        return -max(rate, 0.1) * (1.0 if error > 0.0 else -1.0)

    def _output(self, speed: float, turn: float, dt: float, lateral: float, heading: float,
                remaining: float, at_end: bool) -> Tracking:
        turn = min(max(turn, -self.cfg.max_turn), self.cfg.max_turn)
        step = 2.0 * self.cfg.turn_accel * dt
        if turn != 0.0:
            turn = min(max(turn, self._turn - step), self._turn + step)
        self._speed, self._turn = speed, turn
        return Tracking(speed, turn, lateral, heading, remaining, at_end)


def path_clearance(path: Path, start: float, length: float, obstacles: np.ndarray,
                   half_width: float) -> float:
    """
    Return how far along the path the robot can go before it touches an obstacle.

    Only the stretch from `start` to `start + length` [m] is checked; inf means it is free.
    """
    on = (path.s >= start) & (path.s <= start + length)
    if not on.any() or len(obstacles) == 0:
        return float('inf')
    points, s = path.points[on], path.s[on]
    gap = np.hypot(points[:, None, 0] - obstacles[None, :, 0],
                   points[:, None, 1] - obstacles[None, :, 1]).min(axis=1)
    hit = np.nonzero(gap < half_width)[0]
    return float(s[hit[0]] - start) if len(hit) else float('inf')
