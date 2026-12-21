"""Load and validate config/robots.yaml, the single source of truth for the swarm."""

from __future__ import annotations

from dataclasses import dataclass
import os
import re
from typing import Any

import yaml

RGBA = tuple[float, float, float, float]

_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')


@dataclass(frozen=True)
class RobotSpec:
    """One robot: its namespace/model name, spawn pose in `map`, and role."""

    name: str
    x: float
    y: float
    yaw: float
    role: str


@dataclass(frozen=True)
class Fleet:
    """Everything robots.yaml says."""

    robots: tuple[RobotSpec, ...]
    cmd_vel_stamped: bool
    scan_rate_hz: float
    role_colors: dict[str, RGBA]

    @property
    def names(self) -> list[str]:
        return [r.name for r in self.robots]

    def robot(self, name: str) -> RobotSpec:
        for r in self.robots:
            if r.name == name:
                return r
        raise KeyError(f'robot {name!r} is not in robots.yaml (have: {self.names})')

    def color(self, role: str) -> RGBA:
        if role not in self.role_colors:
            raise KeyError(f'role {role!r} has no entry in role_colors')
        return self.role_colors[role]


def default_robots_file() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('hospital_swarm_bringup'),
                        'config', 'robots.yaml')


def parse_fleet(data: dict[str, Any]) -> Fleet:
    """Validate the parsed YAML and build a Fleet. Raises ValueError on bad input."""
    colors_raw = data.get('role_colors') or {}
    colors: dict[str, RGBA] = {}
    for role, rgba in colors_raw.items():
        if not isinstance(rgba, (list, tuple)) or len(rgba) != 4:
            raise ValueError(f'role_colors.{role} must be [r, g, b, a]')
        colors[str(role)] = tuple(float(c) for c in rgba)  # type: ignore[assignment]

    robots: list[RobotSpec] = []
    for i, entry in enumerate(data.get('robots') or []):
        try:
            spec = RobotSpec(name=str(entry['name']), x=float(entry['x']), y=float(entry['y']),
                             yaw=float(entry.get('yaw', 0.0)), role=str(entry['role']))
        except (KeyError, TypeError) as exc:
            raise ValueError(f'robots[{i}] needs name, x, y, role (yaw optional): {exc}') from exc
        if not _NAME_RE.match(spec.name):
            raise ValueError(f'robots[{i}].name {spec.name!r} is not a valid ROS namespace token')
        if spec.role not in colors:
            raise ValueError(f'robots[{i}].role {spec.role!r} has no colour in role_colors')
        robots.append(spec)

    if not robots:
        raise ValueError('robots.yaml lists no robots')
    names = [r.name for r in robots]
    if len(set(names)) != len(names):
        raise ValueError(f'duplicate robot names in robots.yaml: {names}')

    return Fleet(robots=tuple(robots),
                 cmd_vel_stamped=bool(data.get('cmd_vel_stamped', True)),
                 scan_rate_hz=float(data.get('scan_rate_hz', 5.0)),
                 role_colors=colors)


def load_fleet(path: str | None = None) -> Fleet:
    path = path or default_robots_file()
    with open(path, encoding='utf-8') as f:
        return parse_fleet(yaml.safe_load(f) or {})
