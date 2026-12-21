#!/usr/bin/env python3
"""Generate the hospital floor world (SDF) and its sign textures.

The floor is described once, as data, in this file. Running it rewrites:

  worlds/hospital_floor.sdf
  models/hospital_signs/materials/textures/*.png

Run from anywhere:  python3 tools/generate_world.py
The generated files are committed, so the simulation never needs this script at runtime.

Layout (top view, x to the right, y up, origin at the floor centre, 30 m x 20 m), following
slide 13 of the project deck:

  +-----------+----------------+--------------------------+  y = 10
  | Pharmacy  |    Ward A      |  Isolation 1 | Isolation 2|
  |           |  (6 beds)      |--------------+------------|
  |           |                |      Anteroom             |
  +---D-------+--D-------------+----------D----------------+  y = 1.7
  |                    Main corridor (3.4 m)               |
  +--OPEN-----+------D-----+  T  +----------DOOR-----------+  y = -1.7
  | Nurse     |    Lab     |  |  |   Charging bay          |
  | station   |            |  |  |   (3 docks, spawn)      |
  |           |            |Lift |                         |
  +-----------+------------+-----+-------------------------+  y = -10
 x=-15       x=-5         x=3  x=6                        x=15
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable

from PIL import Image, ImageDraw, ImageFont
import yaml

PKG_DIR = Path(__file__).resolve().parent.parent
WORLD_FILE = PKG_DIR / 'worlds' / 'hospital_floor.sdf'
LAYOUT_FILE = PKG_DIR / 'worlds' / 'hospital_floor_layout.yaml'
TEXTURE_DIR = PKG_DIR / 'models' / 'hospital_signs' / 'materials' / 'textures'
TEXTURE_URI = 'model://hospital_signs/materials/textures'
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'

WALL_T = 0.15          # wall thickness [m]
WALL_H = 2.5           # wall height [m]
X_MIN, X_MAX = -15.0, 15.0
Y_MIN, Y_MAX = -10.0, 10.0
CORR = 1.7             # main corridor spans y in [-CORR, CORR] (3.4 m between wall centres)
# Floor friction. DART takes min(wheel mu, floor mu); TB3 wheels are 1e5, so this IS the wheel
# grip. At 1.0 the wheels skid when turning in place (odometry heading off by 6 deg after one
# fast left/right turn sequence); at 2.0 the error is < 1 deg. Casters are frictionless anyway.
FLOOR_MU = 2.0

RGBA = tuple[float, float, float, float]


def hex_rgba(code: str, alpha: float = 1.0) -> RGBA:
    code = code.lstrip('#')
    r, g, b = (int(code[i:i + 2], 16) / 255.0 for i in (0, 2, 4))
    return (round(r, 3), round(g, 3), round(b, 3), alpha)


# Palette (deck colours: amber E8A33D, teal 0E8C98, navy 1F3A5F, red C0392B).
WALL = hex_rgba('F4F1EA')
WALL_TRIM = hex_rgba('B8C2CC')
BED_FRAME = hex_rgba('DADFE4')
MATTRESS = hex_rgba('9CC9E8')
WOOD = hex_rgba('B98B5E')
STEEL = hex_rgba('9AA3AD')
DARK = hex_rgba('3A3F45')
WHITE = hex_rgba('FAFAFA')
CURTAIN = hex_rgba('7FB7B0', 0.85)
SHELF = hex_rgba('C9B79C')
COUNTER = hex_rgba('1F3A5F')
BENCH = hex_rgba('E3E7EA')
RED = hex_rgba('C0392B')
AMBER = hex_rgba('E8A33D')
TEAL = hex_rgba('0E8C98')
LIFT = hex_rgba('8E99A4')


# --------------------------------------------------------------------------------------------
# Small SDF building blocks
# --------------------------------------------------------------------------------------------

def _fmt(values: Iterable[float]) -> str:
    return ' '.join(f'{v:.4g}' for v in values)


def _material(rgba: RGBA, texture: str | None = None) -> str:
    amb = (rgba[0] * 0.6, rgba[1] * 0.6, rgba[2] * 0.6, rgba[3])
    tex = ''
    if texture:
        tex = (f'<pbr><metal><albedo_map>{TEXTURE_URI}/{texture}</albedo_map>'
               '<metalness>0</metalness><roughness>1</roughness></metal></pbr>')
    return (f'<material><ambient>{_fmt(amb)}</ambient><diffuse>{_fmt(rgba)}</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular>{tex}</material>')


@dataclass
class Shape:
    """One primitive: a box, cylinder or plane with an optional collision."""

    name: str
    pose: tuple[float, float, float, float, float, float]
    geometry: str
    rgba: RGBA
    collide: bool = True
    texture: str | None = None
    shadows: bool = True

    def sdf(self) -> str:
        out = (f'<visual name="{self.name}_v"><pose>{_fmt(self.pose)}</pose>'
               f'<geometry>{self.geometry}</geometry>{_material(self.rgba, self.texture)}'
               + ('' if self.shadows else '<cast_shadows>false</cast_shadows>')
               + '</visual>')
        if self.collide:
            out += (f'<collision name="{self.name}_c"><pose>{_fmt(self.pose)}</pose>'
                    f'<geometry>{self.geometry}</geometry></collision>')
        return out


def box(name: str, x: float, y: float, z: float, sx: float, sy: float, sz: float,
        rgba: RGBA, yaw: float = 0.0, collide: bool = True, **kw) -> Shape:
    """Box whose centre is at (x, y, z)."""
    return Shape(name, (x, y, z, 0, 0, yaw), f'<box><size>{_fmt((sx, sy, sz))}</size></box>',
                 rgba, collide, **kw)


def cyl(name: str, x: float, y: float, z: float, r: float, length: float, rgba: RGBA,
        roll: float = 0.0, pitch: float = 0.0, collide: bool = True) -> Shape:
    return Shape(name, (x, y, z, roll, pitch, 0),
                 f'<cylinder><radius>{r:.4g}</radius><length>{length:.4g}</length></cylinder>',
                 rgba, collide)


def floor_patch(name: str, x0: float, y0: float, x1: float, y1: float, rgba: RGBA,
                layer: int = 0) -> Shape:
    """Flat, visual-only coloured floor area. `layer` lifts it slightly to avoid z-fighting."""
    z = 0.0015 + 0.0015 * layer
    return box(name, (x0 + x1) / 2, (y0 + y1) / 2, z, x1 - x0, y1 - y0, 0.001, rgba,
               collide=False, shadows=False)


def label(name: str, x: float, y: float, width: float, texture: str, yaw: float = 0.0) -> Shape:
    """Text decal lying on the floor, readable from the top view (text baseline along +x)."""
    height = width / 4.0
    return Shape(name, (x, y, 0.008, 0, 0, yaw),
                 f'<plane><normal>0 0 1</normal><size>{width:.4g} {height:.4g}</size></plane>',
                 WHITE, collide=False, texture=texture, shadows=False)


def wall_sign(name: str, x: float, y: float, facing: str, width: float, texture: str) -> Shape:
    """Text sign on a wall, 2.0 m up. `facing` is the direction the sign looks: '+y' or '-y'."""
    height = width / 4.0
    off = WALL_T / 2 + 0.01
    if facing == '-y':
        return Shape(name, (x, y - off, 2.0, math.pi / 2, 0, 0),
                     f'<plane><normal>0 0 1</normal><size>{width:.4g} {height:.4g}</size></plane>',
                     WHITE, collide=False, texture=texture, shadows=False)
    return Shape(name, (x, y + off, 2.0, -math.pi / 2, 0, math.pi),
                 f'<plane><normal>0 0 1</normal><size>{width:.4g} {height:.4g}</size></plane>',
                 WHITE, collide=False, texture=texture, shadows=False)


# --------------------------------------------------------------------------------------------
# Walls
# --------------------------------------------------------------------------------------------

@dataclass
class Walls:
    shapes: list[Shape] = field(default_factory=list)

    def _seg(self, x0: float, y0: float, x1: float, y1: float) -> None:
        horizontal = abs(y1 - y0) < 1e-9
        length = abs(x1 - x0) if horizontal else abs(y1 - y0)
        if length < 0.05:
            return
        sx, sy = (length, WALL_T) if horizontal else (WALL_T, length)
        n = len(self.shapes)
        self.shapes.append(box(f'wall_{n}', (x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2,
                               sx, sy, WALL_H, WALL))

    def h(self, y: float, x0: float, x1: float, doors: Iterable[tuple[float, float]] = ()) -> None:
        """Horizontal wall at y from x0 to x1, with door openings (xa, xb)."""
        cur = x0
        for a, b in sorted(doors):
            self._seg(cur, y, a, y)
            cur = b
        self._seg(cur, y, x1, y)

    def v(self, x: float, y0: float, y1: float, doors: Iterable[tuple[float, float]] = ()) -> None:
        """Vertical wall at x from y0 to y1, with door openings (ya, yb)."""
        cur = y0
        for a, b in sorted(doors):
            self._seg(x, cur, x, a)
            cur = b
        self._seg(x, cur, x, y1)


def build_walls() -> list[Shape]:
    w = Walls()
    half = WALL_T / 2
    # Outer shell (extended by half a thickness so the corners close).
    w.h(Y_MAX, X_MIN - half, X_MAX + half)
    w.h(Y_MIN, X_MIN - half, X_MAX + half)
    w.v(X_MIN, Y_MIN, Y_MAX)
    w.v(X_MAX, Y_MIN, Y_MAX)
    # Corridor north side: pharmacy, ward A and isolation anteroom doors.
    w.h(CORR, X_MIN, X_MAX, doors=[(-10.5, -9.0), (-6.0, -4.4), (8.6, 10.0)])
    # Corridor south side: open nurse station, lab door, branch corridor (T), charging bay door.
    w.h(-CORR, X_MIN, X_MAX, doors=[(-13.5, -6.5), (-1.2, 0.2), (3.0, 6.0), (9.0, 12.0)])
    # North row dividers.
    w.v(-7.0, CORR, Y_MAX)                     # pharmacy | ward A
    w.v(3.5, CORR, Y_MAX)                      # ward A | isolation
    # Isolation: anteroom wall with a door into each room, and the room divider.
    w.h(4.7, 3.5, X_MAX, doors=[(5.6, 6.8), (11.6, 12.8)])
    w.v(9.25, 4.7, Y_MAX)
    # South row dividers: nurse | lab | branch corridor + lift lobby | charging.
    w.v(-5.0, Y_MIN, -CORR)
    w.v(3.0, Y_MIN, -CORR)
    w.v(6.0, Y_MIN, -CORR)
    return w.shapes


# --------------------------------------------------------------------------------------------
# Props (all static; simple primitives so the LiDAR has things to see)
# --------------------------------------------------------------------------------------------

def bed(name: str, x: float, y: float, head: str) -> list[Shape]:
    """Hospital bed 0.95 x 2.0 m; `head` is the wall side of the headboard: 'n' or 's'."""
    s = 1.0 if head == 'n' else -1.0
    hy = y + s * 0.97
    return [
        box(f'{name}_base', x, y, 0.25, 0.95, 2.0, 0.5, BED_FRAME),
        box(f'{name}_mattress', x, y, 0.56, 0.9, 1.92, 0.12, MATTRESS),
        box(f'{name}_pillow', x, y + s * 0.75, 0.65, 0.6, 0.3, 0.08, WHITE, collide=False),
        box(f'{name}_head', x, hy, 0.5, 0.95, 0.06, 1.0, STEEL),
        box(f'{name}_table', x + 0.78, y + s * 0.7, 0.375, 0.45, 0.45, 0.75, WOOD),
    ]


def iv_pole(name: str, x: float, y: float) -> list[Shape]:
    return [
        cyl(f'{name}_base', x, y, 0.03, 0.25, 0.06, STEEL),
        cyl(f'{name}_pole', x, y, 1.0, 0.018, 1.9, STEEL),
        box(f'{name}_bag', x + 0.08, y, 1.75, 0.12, 0.04, 0.2, hex_rgba('DDEEFF', 0.8),
            collide=False),
    ]


def wheelchair(name: str, x: float, y: float, yaw: float) -> list[Shape]:
    """Wheelchair facing `yaw`; big wheels on both sides, seat at 0.5 m."""
    c, s = math.cos(yaw), math.sin(yaw)

    def at(fx: float, fy: float) -> tuple[float, float]:
        return x + c * fx - s * fy, y + s * fx + c * fy

    out = []
    sx, sy = at(0, 0)
    out.append(box(f'{name}_seat', sx, sy, 0.5, 0.45, 0.45, 0.06, DARK, yaw=yaw))
    bx, by = at(-0.22, 0)
    out.append(box(f'{name}_back', bx, by, 0.75, 0.05, 0.45, 0.5, DARK, yaw=yaw))
    for side, tag in ((0.28, 'l'), (-0.28, 'r')):
        wx, wy = at(-0.05, side)
        out.append(Shape(f'{name}_wheel_{tag}', (wx, wy, 0.3, math.pi / 2, 0, yaw),
                         '<cylinder><radius>0.3</radius><length>0.03</length></cylinder>',
                         STEEL))
        fx, fy = at(0.25, side * 0.7)
        out.append(cyl(f'{name}_caster_{tag}', fx, fy, 0.06, 0.06, 0.12, DARK))
    return out


def cart(name: str, x: float, y: float, yaw: float = 0.0, rgba: RGBA = WHITE) -> list[Shape]:
    """Two-shelf trolley 1.0 x 0.5 m on four thin legs (the LiDAR sees only the legs)."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = [box(f'{name}_top', x, y, 0.9, 1.0, 0.5, 0.04, rgba, yaw=yaw),
           box(f'{name}_shelf', x, y, 0.3, 1.0, 0.5, 0.03, rgba, yaw=yaw)]
    for i, (fx, fy) in enumerate(((0.47, 0.22), (0.47, -0.22), (-0.47, 0.22), (-0.47, -0.22))):
        out.append(cyl(f'{name}_leg{i}', x + c * fx - s * fy, y + s * fx + c * fy, 0.45,
                       0.015, 0.9, STEEL))
    return out


def curtain(name: str, x: float, y0: float, y1: float) -> Shape:
    """Privacy curtain between beds: hangs from 2.1 m down to 0.3 m (LiDAR passes under it)."""
    return box(name, x, (y0 + y1) / 2, 1.2, 0.03, abs(y1 - y0), 1.8, CURTAIN)


def build_props() -> list[Shape]:
    p: list[Shape] = []

    # Ward A: four beds on the north wall, two on the south wall, curtains between them.
    north_y = Y_MAX - WALL_T / 2 - 1.0
    south_y = CORR + WALL_T / 2 + 1.0
    for i, x in enumerate((-5.6, -3.1, -0.6, 1.9)):
        p += bed(f'ward_bed_n{i}', x, north_y, 'n')
    for i, x in enumerate((-0.6, 1.9)):
        p += bed(f'ward_bed_s{i}', x, south_y, 's')
    for i, x in enumerate((-4.35, -1.85, 0.65)):
        p.append(curtain(f'ward_curtain_n{i}', x, Y_MAX - 0.1, Y_MAX - 2.4))
    p.append(curtain('ward_curtain_s0', 0.65, CORR + 0.1, CORR + 2.4))
    p += iv_pole('ward_iv0', -2.35, 7.3)
    p += iv_pole('ward_iv1', 2.95, 4.2)
    p += wheelchair('ward_wheelchair', -5.6, 4.0, math.pi / 2)

    # Pharmacy: wall shelving, an island shelf and the pickup counter near the door.
    for i, x in enumerate((-13.6, -11.4, -9.2)):
        p.append(box(f'pharm_shelf_n{i}', x, Y_MAX - 0.35, 1.0, 2.0, 0.5, 2.0, SHELF))
    for i, y in enumerate((7.2, 5.0)):
        p.append(box(f'pharm_shelf_w{i}', X_MIN + 0.35, y, 1.0, 0.5, 2.0, 2.0, SHELF))
    p.append(box('pharm_island', -11.0, 6.4, 0.8, 3.0, 0.6, 1.6, SHELF))
    p.append(box('pharm_counter', -12.8, 3.0, 0.5, 2.6, 0.6, 1.0, COUNTER))
    p.append(box('pharm_counter_top', -12.8, 3.0, 1.02, 2.7, 0.7, 0.04, WOOD, collide=False))

    # Isolation: PPE cabinet + hand-wash sink in the anteroom, one bed + IV pole per room.
    p.append(box('iso_ppe_cabinet', 4.1, 3.2, 0.9, 0.8, 1.6, 1.8, WHITE))
    p.append(box('iso_sink', 14.55, 3.2, 0.45, 0.6, 1.0, 0.9, STEEL))
    p.append(box('iso_bin', 7.6, 2.15, 0.35, 0.5, 0.5, 0.7, RED))
    p += bed('iso_bed_1', 6.4, Y_MAX - WALL_T / 2 - 1.0, 'n')
    p += iv_pole('iso_iv_1', 5.2, 8.5)
    p += bed('iso_bed_2', 12.2, Y_MAX - WALL_T / 2 - 1.0, 'n')
    p += iv_pole('iso_iv_2', 11.0, 8.5)

    # Nurse station (open bay): L-shaped counter in the middle, chairs, a parked wheelchair.
    p.append(box('ns_counter', -10.0, -4.4, 0.525, 4.0, 0.7, 1.05, COUNTER))
    p.append(box('ns_counter_ret', -12.35, -5.4, 0.525, 0.7, 2.7, 1.05, COUNTER))
    p.append(box('ns_counter_top', -10.0, -4.4, 1.07, 4.1, 0.8, 0.04, WOOD, collide=False))
    p.append(box('ns_monitor0', -10.8, -4.55, 1.3, 0.5, 0.05, 0.35, DARK, collide=False))
    p.append(box('ns_monitor1', -9.2, -4.55, 1.3, 0.5, 0.05, 0.35, DARK, collide=False))
    for i, x in enumerate((-10.8, -9.2)):
        p.append(cyl(f'ns_chair{i}', x, -5.4, 0.25, 0.25, 0.5, TEAL))
    p.append(box('ns_med_cabinet', -8.0, Y_MIN + 0.35, 0.9, 2.4, 0.5, 1.8, WHITE))
    p += wheelchair('ns_wheelchair', -6.0, -8.6, math.pi)
    p += cart('ns_med_cart', -13.8, -8.8, math.pi / 2, hex_rgba('E3F1F3'))

    # Lab: wall bench, two island benches, sample fridge.
    p.append(box('lab_bench_wall', -1.0, Y_MIN + 0.425, 0.45, 7.7, 0.7, 0.9, BENCH))
    p.append(box('lab_island0', -1.5, -5.0, 0.45, 3.5, 0.8, 0.9, BENCH))
    p.append(box('lab_island1', -1.5, -7.2, 0.45, 3.5, 0.8, 0.9, BENCH))
    p.append(box('lab_centrifuge', -2.5, -5.0, 1.02, 0.4, 0.4, 0.25, WHITE, collide=False))
    p.append(box('lab_microscope', -0.5, -7.2, 1.07, 0.25, 0.3, 0.35, DARK, collide=False))
    p.append(box('lab_fridge', 2.45, -2.6, 0.95, 0.8, 0.7, 1.9, WHITE))
    p.append(box('lab_fridge_handle', 2.03, -2.6, 1.1, 0.04, 0.4, 0.04, STEEL, collide=False))

    # Lift lobby at the end of the branch corridor: two lift doors in the south wall, a bench.
    for i, x in enumerate((3.95, 5.05)):
        p.append(box(f'lift_door{i}', x, Y_MIN + WALL_T / 2 + 0.02, 1.05, 0.95, 0.04, 2.1, LIFT))
        p.append(box(f'lift_frame{i}', x, Y_MIN + WALL_T / 2 + 0.01, 2.17, 1.05, 0.03, 0.08,
                     DARK, collide=False))
        p.append(box(f'lift_button{i}', x + 0.52, Y_MIN + WALL_T / 2 + 0.02, 1.2, 0.06, 0.03,
                     0.12, AMBER, collide=False))
    p.append(box('lift_bench', 3.35, -6.0, 0.22, 0.4, 1.6, 0.45, WOOD))

    # Charging bay: one charger box against the south wall behind each dock.
    for i, x in enumerate((8.5, 10.5, 12.5)):
        p.append(box(f'charger{i}', x, Y_MIN + 0.15, 0.2, 0.45, 0.15, 0.4, DARK))
        p.append(box(f'charger{i}_led', x, Y_MIN + 0.23, 0.33, 0.25, 0.01, 0.04, TEAL,
                     collide=False))

    # Corridor obstacles along the walls (not blocking: >= 2.5 m stays clear).
    p += cart('corr_cart', 0.0, CORR - WALL_T / 2 - 0.27, 0.0, hex_rgba('F2E3C4'))
    p += iv_pole('corr_iv', -3.0, -CORR + WALL_T / 2 + 0.3)
    p.append(box('corr_bench', -13.0, CORR - WALL_T / 2 - 0.22, 0.22, 1.6, 0.4, 0.45, WOOD))
    return p


# --------------------------------------------------------------------------------------------
# Floor zones and labels
# --------------------------------------------------------------------------------------------

AREAS = [
    # key, text, sub-text, (x0, y0, x1, y1), floor colour, label colour
    ('corridor', 'MAIN CORRIDOR', '', (X_MIN, -CORR, X_MAX, CORR), 'D7DDE4', '5B6B7C'),
    ('branch', '', '', (3.0, -6.5, 6.0, -CORR), 'D7DDE4', '5B6B7C'),
    ('pharmacy', 'PHARMACY', 'pickup', (-15, CORR, -7, 10), 'E6DDF4', '6A4C9C'),
    ('ward_a', 'WARD A', 'clean zone', (-7, CORR, 3.5, 10), 'DDF0E3', '2E7D4F'),
    ('anteroom', 'ANTEROOM', 'PPE', (3.5, CORR, 15, 4.7), 'F6C27D', 'B4561A'),
    ('iso_1', 'ISOLATION 1', 'contaminated', (3.5, 4.7, 9.25, 10), 'EE9A8E', 'C0392B'),
    ('iso_2', 'ISOLATION 2', 'contaminated', (9.25, 4.7, 15, 10), 'EE9A8E', 'C0392B'),
    ('nurse', 'NURSE STATION', 'task source', (-15, -10, -5, -CORR), 'D6E4F2', '1F3A5F'),
    ('lab', 'LAB', 'samples', (-5, -10, 3, -CORR), 'D5EEF3', '1B6F80'),
    ('lift', 'LIFT', 'lobby', (3.0, -10, 6.0, -6.5), 'C5CDD3', '4B5560'),
    ('charging', 'CHARGING BAY', 'robots spawn here', (6, -10, 15, -CORR), 'FBF0C8', 'A0701A'),
]

# Where each floor label sits (centre x, y, width).
LABEL_POS = {
    'corridor': (-3.0, 0.0, 4.0), 'pharmacy': (-11.0, 4.6, 3.2), 'ward_a': (-1.8, 5.6, 3.2),
    'anteroom': (11.5, 3.25, 2.8), 'iso_1': (6.4, 6.0, 2.8), 'iso_2': (12.2, 6.0, 2.8),
    'nurse': (-10.0, -2.9, 3.6), 'lab': (-1.5, -3.4, 2.4), 'lift': (4.5, -7.0, 2.4),
    'charging': (10.5, -4.0, 3.6),
}

# Wall signs above doors, facing the corridor: key, x, y of the wall, facing.
WALL_SIGNS = [
    ('pharmacy', -9.75, CORR, '-y'), ('ward_a', -5.2, CORR, '-y'),
    ('anteroom', 9.3, CORR, '-y'), ('lab', -0.5, -CORR, '+y'),
    ('charging', 10.5, -CORR, '+y'), ('nurse', -12.0, -CORR, '+y'),
]

DOCKS = [(8.5, -8.6), (10.5, -8.6), (12.5, -8.6)]   # must match config/robots.yaml spawn poses


def make_texture(path: Path, text: str, sub: str, colour: str) -> None:
    """White text on a coloured rounded panel, 1024 x 256 px (4:1)."""
    w, h = 1024, 256
    img = Image.new('RGB', (w, h), '#FFFFFF')
    d = ImageDraw.Draw(img)
    d.rounded_rectangle((6, 6, w - 6, h - 6), radius=40, fill=f'#{colour}')
    size = 120 if not sub else 104
    font = ImageFont.truetype(FONT, size)
    while d.textlength(text, font=font) > w - 80:
        size -= 6
        font = ImageFont.truetype(FONT, size)
    y = (h - size) // 2 - (26 if sub else 8)
    d.text(((w - d.textlength(text, font=font)) / 2, y), text, font=font, fill='white')
    if sub:
        f2 = ImageFont.truetype(FONT, 44)
        d.text(((w - d.textlength(sub, font=f2)) / 2, y + size + 8), sub, font=f2,
               fill='#FFFFFFCC')
    img.save(path)


def build_zones() -> list[Shape]:
    out: list[Shape] = []
    TEXTURE_DIR.mkdir(parents=True, exist_ok=True)
    for key, text, sub, (x0, y0, x1, y1), floor, lab in AREAS:
        out.append(floor_patch(f'zone_{key}', x0, y0, x1, y1, hex_rgba(floor)))
        if text:
            make_texture(TEXTURE_DIR / f'{key}.png', text, sub, lab)
        if key in LABEL_POS:
            lx, ly, lw = LABEL_POS[key]
            out.append(label(f'label_{key}', lx, ly, lw, f'{key}.png'))
    for key, x, y, facing in WALL_SIGNS:
        out.append(wall_sign(f'sign_{key}', x, y, facing, 1.6, f'{key}.png'))
    # Charging docks: dark slate pad with a yellow border so the three bays are obvious from above.
    for i, (x, y) in enumerate(DOCKS):
        out.append(floor_patch(f'dock{i}_border', x - 0.45, y - 0.55, x + 0.45, y + 0.45,
                               hex_rgba('F2C94C'), layer=1))
        out.append(floor_patch(f'dock{i}_pad', x - 0.37, y - 0.47, x + 0.37, y + 0.37,
                               hex_rgba('4B5560'), layer=2))
    # Isolation boundary: red line on the corridor floor in front of the anteroom door.
    out.append(floor_patch('iso_line', 8.3, CORR - 0.25, 10.3, CORR - 0.1, RED, layer=1))
    return out


# --------------------------------------------------------------------------------------------
# World
# --------------------------------------------------------------------------------------------

def static_model(name: str, shapes: list[Shape]) -> str:
    body = ''.join(s.sdf() for s in shapes)
    return (f'<model name="{name}"><static>true</static><pose>0 0 0 0 0 0</pose>'
            f'<link name="{name}_link">{body}</link></model>')


def world_sdf() -> str:
    walls = build_walls()
    props = build_props()
    zones = build_zones()
    header = f'''<?xml version="1.0" ?>
<!-- GENERATED by tools/generate_world.py - edit that script, not this file. -->
<sdf version="1.9">
  <world name="hospital_floor">
    <physics name="2ms" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.82 0.86 0.9 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
    <light type="directional" name="fill">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.35 0.35 0.35 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>0.4 -0.3 -1</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="ground_link">
        <collision name="ground_c">
          <geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>
          <surface><friction><ode><mu>{FLOOR_MU}</mu><mu2>{FLOOR_MU}</mu2></ode></friction></surface>
        </collision>
        <visual name="ground_v">
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>
          {_material(hex_rgba('EDEDED'))}
        </visual>
      </link>
    </model>
'''
    body = '\n    '.join([
        static_model('walls', walls),
        static_model('furniture', props),
        static_model('floor_zones', zones),
    ])
    return header + '    ' + body + '\n  </world>\n</sdf>\n'


def layout_yaml() -> dict:
    """2-D floor plan for RViz (walls + coloured areas + labels), same data as the SDF."""
    walls = []
    for w in build_walls():
        x, y, z = w.pose[:3]
        sx, sy, sz = (float(v) for v in w.geometry.split('<size>')[1].split('<')[0].split())
        walls.append([round(x, 3), round(y, 3), round(sx, 3), round(sy, 3), round(sz, 3)])
    areas = []
    for key, text, _sub, (x0, y0, x1, y1), floor, _lab in AREAS:
        lx, ly, _lw = LABEL_POS.get(key, ((x0 + x1) / 2, (y0 + y1) / 2, 0))
        areas.append({'key': key, 'text': text, 'rect': [x0, y0, x1, y1],
                      'rgba': list(hex_rgba(floor)), 'label_xy': [lx, ly]})
    return {'frame_id': 'map', 'wall_height': WALL_H, 'walls_xy_size': walls, 'areas': areas,
            'docks': [list(d) for d in DOCKS]}


def main() -> None:
    sdf = world_sdf()
    WORLD_FILE.parent.mkdir(parents=True, exist_ok=True)
    WORLD_FILE.write_text(sdf)
    header = '# GENERATED by tools/generate_world.py. walls_xy_size: [cx, cy, sx, sy, height]\n'
    LAYOUT_FILE.write_text(header + yaml.safe_dump(layout_yaml(), sort_keys=False,
                                                   default_flow_style=None))
    print(f'wrote {WORLD_FILE} ({len(sdf) / 1024:.0f} KiB) and textures in {TEXTURE_DIR}')


if __name__ == '__main__':
    main()
