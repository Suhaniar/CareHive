"""Load config/places.yaml: the named places a robot can be sent to."""

from __future__ import annotations

from dataclasses import dataclass
from math import radians
import os

import yaml


@dataclass(frozen=True)
class Place:
    """A named pose in the `map` frame: metres and radians."""

    name: str
    x: float
    y: float
    yaw: float


def default_places_file() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('hospital_swarm_navigation'), 'config',
                        'places.yaml')


def load_places(path: str | None = None) -> dict[str, Place]:
    with open(path or default_places_file(), encoding='utf-8') as f:
        data = (yaml.safe_load(f) or {}).get('places') or {}
    places = {}
    for name, pose in data.items():
        if not isinstance(pose, list) or len(pose) != 3:
            raise ValueError(f'places.{name} must be [x, y, yaw_deg]')
        places[str(name)] = Place(str(name), float(pose[0]), float(pose[1]),
                                  radians(float(pose[2])))
    if not places:
        raise ValueError('places.yaml lists no places')
    return places


def find_place(places: dict[str, Place], name: str) -> Place:
    """Look a place up by its name on the sign; upper or lower case does not matter."""
    wanted = ' '.join(name.split()).upper()
    if wanted not in places:
        raise KeyError(f'no place called {name!r}. Places: {", ".join(places)}')
    return places[wanted]
