"""
Joystick -> multi-robot command logic, free of ROS so it can be unit-tested.

The node feeds it /joy samples and timer ticks (with a monotonic time in seconds) and
publishes whatever Commands come back.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

ALL = 'all'


@dataclass(frozen=True)
class Mapping:
    """Controller mapping and speed limits (all indices may be -1 = disabled)."""

    axis_linear: int = 1
    axis_angular: int = 0
    axis_linear_sign: float = 1.0
    axis_angular_sign: float = 1.0
    deadzone: float = 0.1
    normal_linear: float = 0.13
    normal_angular: float = 0.9
    turbo_linear: float = 0.26
    turbo_angular: float = 1.8
    button_deadman: int = 9
    button_turbo: int = 10
    button_select: tuple[int, ...] = (0, 1, 2)
    button_all: int = 3
    button_cycle_prev: int = 13
    button_cycle_next: int = 14
    axis_dpad_x: int = -1
    button_estop: int = 4
    button_estop_release: int = 6
    joy_timeout_s: float = 0.5
    zero_burst: int = 3


@dataclass(frozen=True)
class Command:
    """Velocity for one robot."""

    robot: str
    linear: float
    angular: float

    @property
    def is_zero(self) -> bool:
        return self.linear == 0.0 and self.angular == 0.0


def apply_deadzone(value: float, deadzone: float) -> float:
    """Zero inside the deadzone, rescaled so the output still spans [-1, 1]."""
    if abs(value) <= deadzone:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    return sign * min(1.0, (abs(value) - deadzone) / (1.0 - deadzone))


class TeleopCore:
    """State machine for one controller driving one robot, or all of them, at a time."""

    def __init__(self, robots: Sequence[str], mapping: Mapping) -> None:
        if not robots:
            raise ValueError('need at least one robot')
        self.robots = list(robots)
        self.m = mapping
        self._target: Optional[int] = 0      # robot index, or None = all robots
        self.estop = False
        self._last_joy: Optional[float] = None
        self.joy_lost = False
        self._deadman = False
        self._disarmed = False               # after e-stop / joy loss: LB must be re-pressed
        self._turbo = False
        self._lin = 0.0
        self._ang = 0.0
        self._prev_buttons: list[int] = []
        self._prev_dpad = 0
        self._pending_zero: dict[str, int] = {}
        self.events: list[str] = []          # human-readable log lines, drained by the node

    # ------------------------------------------------------------------ public state
    @property
    def selection(self) -> str:
        """Name of the driven robot, or 'all'."""
        return ALL if self._target is None else self.robots[self._target]

    @property
    def targets(self) -> list[str]:
        return list(self.robots) if self._target is None else [self.robots[self._target]]

    @property
    def driving(self) -> bool:
        return (self._deadman and not self._disarmed and not self.estop
                and not self.joy_lost)

    # ------------------------------------------------------------------ inputs
    def on_joy(self, axes: Sequence[float], buttons: Sequence[int], now: float) -> list[Command]:
        cmds: list[Command] = []
        self._last_joy = now
        if self.joy_lost:
            self.joy_lost = False
            self.events.append('joystick back')

        def held(i: int) -> bool:
            return 0 <= i < len(buttons) and bool(buttons[i])

        def pressed(i: int) -> bool:
            was = 0 <= i < len(self._prev_buttons) and bool(self._prev_buttons[i])
            return held(i) and not was

        # Emergency stop first: it wins over everything else in the same sample.
        if pressed(self.m.button_estop) and not self.estop:
            self.estop = True
            self._disarmed = True
            cmds += self._stop(self.robots)
            self.events.append('EMERGENCY STOP: all robots stopped (press Start to release)')
        elif pressed(self.m.button_estop_release) and self.estop:
            self.estop = False
            self.events.append('emergency stop released')

        new_target = self._target
        for idx, button in enumerate(self.m.button_select):
            if idx < len(self.robots) and pressed(button):
                new_target = idx
        if pressed(self.m.button_all):
            new_target = None
        step = 0
        if pressed(self.m.button_cycle_next):
            step = 1
        elif pressed(self.m.button_cycle_prev):
            step = -1
        dpad = self._dpad_axis(axes)
        if dpad != self._prev_dpad and dpad != 0:
            step = -dpad        # axis convention: left = +1
        self._prev_dpad = dpad
        if step:
            new_target = self._cycle(new_target, step)
        if new_target != self._target:
            cmds += self._select(new_target)

        deadman = held(self.m.button_deadman)
        if self._deadman and not deadman:
            cmds += self._stop(self.targets)       # released: stop immediately
        self._deadman = deadman
        if not deadman:
            self._disarmed = False
        self._turbo = held(self.m.button_turbo)
        self._lin = self._axis(axes, self.m.axis_linear) * self.m.axis_linear_sign
        self._ang = self._axis(axes, self.m.axis_angular) * self.m.axis_angular_sign
        self._prev_buttons = list(buttons)
        return cmds

    def on_tick(self, now: float) -> list[Command]:
        """Advance one publish period; return drive commands and pending zero bursts."""
        cmds: list[Command] = []
        if (self._last_joy is not None and not self.joy_lost
                and now - self._last_joy > self.m.joy_timeout_s):
            self.joy_lost = True
            self._deadman = False
            self._disarmed = True
            cmds += self._stop(self.robots)
            self.events.append(
                f'no /joy for {self.m.joy_timeout_s:.1f} s: all robots stopped')
            return cmds

        driven: set[str] = set()
        if self.driving:
            lin, ang = self.velocity()
            for robot in self.targets:
                cmds.append(Command(robot, lin, ang))
                self._pending_zero.pop(robot, None)
                driven.add(robot)

        for robot in list(self._pending_zero):
            if robot in driven:
                continue
            cmds.append(Command(robot, 0.0, 0.0))
            self._pending_zero[robot] -= 1
            if self._pending_zero[robot] <= 0:
                del self._pending_zero[robot]
        return cmds

    def velocity(self) -> tuple[float, float]:
        lin_max = self.m.turbo_linear if self._turbo else self.m.normal_linear
        ang_max = self.m.turbo_angular if self._turbo else self.m.normal_angular
        return (apply_deadzone(self._lin, self.m.deadzone) * lin_max,
                apply_deadzone(self._ang, self.m.deadzone) * ang_max)

    # ------------------------------------------------------------------ helpers
    def _stop(self, robots: Sequence[str]) -> list[Command]:
        """One zero now; the rest of the burst goes out on the next ticks."""
        out = []
        for robot in robots:
            out.append(Command(robot, 0.0, 0.0))
            if self.m.zero_burst > 1:
                self._pending_zero[robot] = self.m.zero_burst - 1
        return out

    def _select(self, new_target: Optional[int]) -> list[Command]:
        old = set(self.targets)
        self._target = new_target
        lost = [r for r in self.robots if r in old and r not in set(self.targets)]
        self.events.append(f'driving {self.selection}')
        return self._stop(lost)

    def _cycle(self, target: Optional[int], step: int) -> Optional[int]:
        """Cycle robot_1 -> robot_2 -> ... -> all -> robot_1."""
        slots: list[Optional[int]] = list(range(len(self.robots))) + [None]
        return slots[(slots.index(target) + step) % len(slots)]

    def _dpad_axis(self, axes: Sequence[float]) -> int:
        i = self.m.axis_dpad_x
        if not 0 <= i < len(axes):
            return 0
        return 1 if axes[i] > 0.5 else (-1 if axes[i] < -0.5 else 0)

    @staticmethod
    def _axis(axes: Sequence[float], i: int) -> float:
        return float(axes[i]) if 0 <= i < len(axes) else 0.0
