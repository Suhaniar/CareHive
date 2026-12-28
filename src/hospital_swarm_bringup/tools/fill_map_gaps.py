#!/usr/bin/env python3
"""
Fill unscanned open floor in a saved occupancy map, using the Gazebo world as the reference.

Each unknown region is compared with the collision shapes in the world file:

  FILL    open floor: no shape within --margin of any cell
  RESCAN  open floor, but connected to cells at a wall or furniture
  KEEP    at or inside a shape, or outside the building

Only the classes in --classes become free. Occupied cells never change, and the original map is
never overwritten. The world file must have its shapes directly in the world (no <include>).

  python3 fill_map_gaps.py --map maps/my_map.yaml --world hospital_floor.sdf \
      --output maps/my_map_clean.yaml --classes FILL --diff before_after.png

--transform DX DY YAW_DEG is the map -> world correction [m, m, deg] for a map that drifted. Check
the "wall misfit" line first: do not fill a map whose misfit is larger than --margin.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ElementTree

import cv2
import numpy as np
import yaml

UNKNOWN, FREE, OCCUPIED = -1, 0, 1
FILL, KEEP, RESCAN = 1, 2, 3
CODES = {'FILL': FILL, 'RESCAN': RESCAN}


def load_map(path: Path) -> tuple[dict, np.ndarray, np.ndarray]:
    """Return the YAML data, the raw image and the state of every cell."""
    meta = yaml.safe_load(path.read_text(encoding='utf-8'))
    if meta.get('mode', 'trinary') != 'trinary':
        raise ValueError(f'only trinary maps are supported, not {meta["mode"]}')
    image = cv2.imread(str(path.parent / meta['image']), cv2.IMREAD_UNCHANGED)
    if image is None or image.ndim != 2 or image.dtype != np.uint8:
        raise ValueError(f'{meta["image"]} is not an 8-bit greyscale image')
    level = image / 255.0 if meta['negate'] else (255.0 - image) / 255.0
    state = np.full(image.shape, UNKNOWN)
    state[level > meta['occupied_thresh']] = OCCUPIED
    state[level < meta['free_thresh']] = FREE
    return meta, image, state


def world_xy(meta: dict, shape: tuple[int, int], transform: list[float]) -> np.ndarray:
    """Return the world position of every cell centre, row by row."""
    rows, cols = np.indices(shape)
    res, origin = meta['resolution'], meta['origin']
    if abs(origin[2]) > 1e-9:
        raise ValueError('maps with a rotated origin are not supported')
    xy = np.c_[origin[0] + (cols.ravel() + 0.5) * res,
               origin[1] + (shape[0] - rows.ravel() - 0.5) * res]
    c, s = math.cos(math.radians(transform[2])), math.sin(math.radians(transform[2]))
    return xy @ np.array([[c, s], [-s, c]]) + transform[:2]


def load_shapes(path: Path) -> list[dict]:
    """Return every box and cylinder collision, whatever its height."""
    world = ElementTree.parse(path).getroot().find('world')
    if world.find('include') is not None:
        raise ValueError('the world uses <include>: its models would be missed')
    shapes = []
    for model in world.findall('model'):
        for part in [model, *model.findall('link')]:
            if any(float(v) for v in (part.findtext('pose') or '0').split()):
                raise ValueError(f'model or link pose in {model.get("name")} is not supported')
        for collision in model.iter('collision'):
            geometry = collision.find('geometry')[0]
            if geometry.tag == 'plane':
                continue
            pose = [float(v) for v in (collision.findtext('pose') or '0 0 0 0 0 0').split()]
            if geometry.tag == 'box':
                size = [float(v) for v in geometry.findtext('size').split()]
            elif geometry.tag == 'cylinder':
                diameter = 2.0 * float(geometry.findtext('radius'))
                size = [diameter, diameter, float(geometry.findtext('length'))]
            else:
                raise ValueError(f'unsupported collision shape: {geometry.tag}')
            tilted = abs(pose[3]) + abs(pose[4]) > 1e-6
            if tilted and geometry.tag == 'box':
                raise ValueError(f'tilted box {collision.get("name")} is not supported')
            if tilted:  # a wheel on its side: use its outline seen from above
                size = [size[2], size[0]] if abs(pose[4]) > 0.1 else [size[0], size[2]]
            shapes.append({'x': pose[0], 'y': pose[1], 'yaw': pose[5], 'size': size,
                           'round': geometry.tag == 'cylinder' and not tilted,
                           'wall': model.get('name') == 'walls'})
    return shapes


def distance(shape: dict, xy: np.ndarray) -> np.ndarray:
    """Return the distance to the shape's outline, negative inside."""
    c, s = math.cos(shape['yaw']), math.sin(shape['yaw'])
    d = xy - [shape['x'], shape['y']]
    u, v = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
    if shape['round']:
        return np.hypot(u, v) - shape['size'][0] / 2.0
    qx, qy = abs(u) - shape['size'][0] / 2.0, abs(v) - shape['size'][1] / 2.0
    return (np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
            + np.minimum(np.maximum(qx, qy), 0.0))


def classify(state: np.ndarray, xy: np.ndarray, shapes: list[dict],
             margin: float) -> np.ndarray:
    """Return FILL, KEEP or RESCAN for every unknown cell and 0 for the others."""
    nearest = np.min([distance(s, xy) for s in shapes], axis=0)
    walls = [s for s in shapes if s['wall']]
    (x0, y0), (x1, y1) = (f([[s['x'], s['y']] for s in walls], axis=0) for f in (np.min, np.max))
    inner = [min(s['size'][:2]) / 2.0 for s in walls][0]
    outside = ((xy[:, 0] < x0 + inner) | (xy[:, 0] > x1 - inner)
               | (xy[:, 1] < y0 + inner) | (xy[:, 1] > y1 - inner))
    solid = ((nearest <= margin) | outside).reshape(state.shape)
    unknown = state == UNKNOWN
    _, labels = cv2.connectedComponents(unknown.astype(np.uint8), connectivity=8)
    touching = np.isin(labels, np.unique(labels[unknown & solid]))
    classes = np.zeros(state.shape, np.uint8)
    classes[unknown] = FILL
    classes[unknown & touching] = RESCAN
    classes[unknown & solid] = KEEP
    return classes


def save_diff(path: Path, before: np.ndarray, after: np.ndarray) -> None:
    """Save before, after and after-with-changes-in-green, stacked."""
    marked = cv2.cvtColor(after, cv2.COLOR_GRAY2BGR)
    marked[before != after] = (80, 200, 80)
    panels = []
    for title, img in (('BEFORE', cv2.cvtColor(before, cv2.COLOR_GRAY2BGR)),
                       ('AFTER', cv2.cvtColor(after, cv2.COLOR_GRAY2BGR)),
                       ('CHANGED CELLS (green)', marked)):
        img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        bar = np.full((36, img.shape[1], 3), 255, np.uint8)
        cv2.putText(bar, title, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
        panels += [bar, img]
    cv2.imwrite(str(path), np.vstack(panels))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--map', type=Path, required=True, help='YAML of the map to fill')
    parser.add_argument('--world', type=Path, required=True, help='Gazebo world (.sdf)')
    parser.add_argument('--output', type=Path, required=True, help='YAML to write')
    parser.add_argument('--classes', nargs='+', choices=sorted(CODES), default=['FILL'])
    parser.add_argument('--transform', nargs=3, type=float, default=[0.0, 0.0, 0.0],
                        metavar=('DX', 'DY', 'YAW_DEG'))
    parser.add_argument('--margin', type=float, default=0.15, help='safety distance [m]')
    parser.add_argument('--diff', type=Path, help='before/after picture to write')
    args = parser.parse_args()

    image_out = args.output.with_suffix('.pgm')
    for path in (args.output, image_out):
        if path.exists():
            parser.error(f'{path} exists: choose another --output or delete it first')

    meta, before, state = load_map(args.map)
    xy = world_xy(meta, state.shape, args.transform)
    shapes = load_shapes(args.world)
    occupied = xy[(state == OCCUPIED).ravel()]
    misfit = np.min([abs(distance(s, occupied)) for s in shapes], axis=0)
    print(f'wall misfit: median {100 * np.median(misfit):.1f} cm, '
          f'95 % below {100 * np.percentile(misfit, 95):.1f} cm (margin {100 * args.margin:.0f})')

    classes = classify(state, xy, shapes, args.margin)
    change = np.isin(classes, [CODES[c] for c in args.classes])
    values, counts = np.unique(before[state == FREE], return_counts=True)
    after = before.copy()
    after[change] = values[counts.argmax()]  # the value this map already uses for free
    for name, code in (('FILL', FILL), ('RESCAN', RESCAN), ('KEEP', KEEP)):
        cells = int((classes == code).sum())
        action = 'now free' if name in args.classes else 'unchanged'
        print(f'{name:6s} {cells:6d} cells {cells * meta["resolution"] ** 2:6.2f} m2  {action}')

    cv2.imwrite(str(image_out), after)
    text = args.map.read_text(encoding='utf-8')
    args.output.write_text(re.sub(r'(?m)^image:.*$', f'image: {image_out.name}', text, count=1),
                           encoding='utf-8')
    if args.diff:
        save_diff(args.diff, before, after)
    print(f'wrote {args.output} and {image_out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
