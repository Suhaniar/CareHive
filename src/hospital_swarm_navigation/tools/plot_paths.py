#!/usr/bin/env python3
"""
Draw planned against driven paths in the XY plane, from the files of record_paths.py.

  python3 plot_paths.py test_results/data/<folder> [--plan 8] [--map maps/hospital_floor.yaml]

Writes PNG files into the folder: plan_<N>_<place>.png for one drive (default: the last), and
all_drives.png with every drive. "Actual" is the robot's true position in Gazebo.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402, I100, I202
import numpy as np  # noqa: E402
import yaml  # noqa: E402

PLANNED, ACTUAL = '#257de0', '#f47230'
INK, MUTED, GRID = '#191919', '#666666', '#e6e6e6'
HERE = Path(__file__).resolve().parents[2]
DEFAULT_MAP = HERE / 'hospital_swarm_bringup/maps/hospital_floor.yaml'


def load(folder: Path) -> dict[int, dict]:
    """Return the drives by plan number."""
    drives: dict[int, dict] = {}
    for key, name in (('planned', 'planned.csv'), ('driven', 'driven.csv')):
        with open(folder / name, encoding='utf-8') as f:
            for row in csv.DictReader(f):
                drive = drives.setdefault(int(row['plan']), {
                    'robot': row['robot'], 'goal': row['goal'], 'planned': [], 'driven': []})
                drive[key].append([float(row[c]) for c in (
                    ('x', 'y') if key == 'planned' else
                    ('time', 'true_x', 'true_y', 'est_x', 'est_y'))])
    for drive in drives.values():
        drive['planned'] = np.array(drive['planned'])
        drive['driven'] = np.array(drive['driven']).reshape(-1, 5)
    return {n: d for n, d in sorted(drives.items()) if len(d['driven']) > 1}


def deviation(points: np.ndarray, path: np.ndarray) -> np.ndarray:
    """Return the distance from every point to the path line [cm]."""
    if len(path) < 2:
        return 100.0 * np.hypot(*(points - path[0]).T)
    a, step = path[:-1], np.diff(path, axis=0)
    offset = points[:, None] - a[None]
    t = np.clip((offset * step).sum(-1) / np.maximum((step ** 2).sum(-1), 1e-12), 0.0, 1.0)
    return 100.0 * np.linalg.norm(offset - t[..., None] * step, axis=-1).min(axis=1)


def draw_map(ax, file: Path) -> None:
    meta = yaml.safe_load(file.read_text(encoding='utf-8'))
    image = plt.imread(file.parent / meta['image'])
    shade = np.full((*image.shape, 3), 255, np.uint8)
    shade[image < 250] = (238, 238, 238)
    shade[image < 50] = (150, 150, 150)
    (x, y), res = meta['origin'][:2], meta['resolution']
    ax.imshow(shade, extent=(x, x + image.shape[1] * res, y, y + image.shape[0] * res),
              interpolation='nearest', zorder=0)


def draw_paths(ax, drive: dict, width: float = 2.0) -> None:
    ax.plot(*drive['planned'].T, color=PLANNED, lw=width, label='Planned path', zorder=3,
            solid_capstyle='round')
    ax.plot(*drive['driven'][:, 1:3].T, color=ACTUAL, lw=width, label='Actual path (Gazebo)',
            zorder=4, solid_capstyle='round')


def style(ax, x_label: str = '', y_label: str = '') -> None:
    ax.set_xlabel(x_label, color=MUTED)
    ax.set_ylabel(y_label, color=MUTED)
    ax.tick_params(colors=MUTED, length=0, labelsize=9)
    for side in ax.spines.values():
        side.set_color(GRID)


def frame(ax, points: np.ndarray, margin: float) -> None:
    low, high = points.min(axis=0) - margin, points.max(axis=0) + margin
    ax.set_xlim(low[0], high[0])
    ax.set_ylim(low[1], high[1])
    ax.set_aspect('equal', adjustable='box')


def plot_drive(number: int, drive: dict, map_file: Path, out: Path) -> None:
    planned, driven = drive['planned'], drive['driven']
    true, believed = (deviation(driven[:, c], planned) for c in ([1, 2], [3, 4]))
    worst = int(true.argmax())
    spot = driven[worst, 1:3]

    fig = plt.figure(figsize=(13, 10), facecolor='white', layout='constrained')
    grid = fig.add_gridspec(2, 2, width_ratios=(1.75, 1), height_ratios=(2.1, 1))
    main, zoom, error = (fig.add_subplot(g) for g in (grid[0, 0], grid[0, 1], grid[1, :]))
    fig.suptitle(f'{drive["robot"]} to {drive["goal"]}: planned and actual path', fontsize=16,
                 color=INK, ha='left', x=0.01)

    draw_map(main, map_file)
    draw_paths(main, drive)
    frame(main, np.vstack([planned, driven[:, 1:3]]), 1.5)
    ends = (('Start', planned[0], 'o'), ('Goal', planned[-1], 's'))
    for text, at, marker in ends:
        main.plot(*at, marker, ms=9, color=INK, mec='white', mew=2, zorder=5)
        main.annotate(text, at, xytext=(10, 8), textcoords='offset points', color=INK, zorder=6,
                      fontsize=11, bbox={'fc': 'white', 'ec': 'none', 'alpha': 0.8, 'pad': 1})
    half = 0.5
    main.add_patch(plt.Rectangle(spot - half, 2 * half, 2 * half, fill=False, ec=INK, lw=1.2,
                                 zorder=5))
    main.legend(loc='best', frameon=True, facecolor='white', edgecolor=GRID, labelcolor=INK)
    main.set_title('XY plane, in map coordinates', loc='left', color=INK, fontsize=11)
    style(main, 'x [m]', 'y [m]')

    draw_map(zoom, map_file)
    draw_paths(zoom, drive, 2.5)
    zoom.set(xlim=(spot[0] - half, spot[0] + half), ylim=(spot[1] - half, spot[1] + half),
             aspect='equal')
    zoom.set_title(f'Boxed area: largest gap, {true[worst]:.0f} cm', loc='left', color=INK,
                   fontsize=11)
    style(zoom, 'x [m]', 'y [m]')

    seconds = driven[:, 0] - driven[0, 0]
    error.grid(axis='y', color=GRID, lw=1)
    error.set_axisbelow(True)
    error.plot(seconds, true, color=ACTUAL, lw=2,
               label=f'Actual position (average {true.mean():.1f} cm)')
    error.plot(seconds, believed, color='#00b894', lw=2,
               label=f"Robot's own estimate, used by the LQR (average {believed.mean():.1f} cm)")
    error.set_xlim(0, seconds[-1])
    error.set_ylim(0, max(true.max(), believed.max()) * 1.3)
    error.legend(loc='upper left', frameon=False, labelcolor=INK, ncols=2)
    error.set_title('Distance from the planned path', loc='left', color=INK, fontsize=11)
    style(error, 'time [s]', 'distance [cm]')
    fig.savefig(out, dpi=130)
    plt.close(fig)


def plot_all(drives: dict[int, dict], map_file: Path, out: Path) -> None:
    columns = min(2, len(drives))
    rows = -(-len(drives) // columns)
    fig, axes = plt.subplots(rows, columns, figsize=(7.5 * columns, 5.5 * rows + 0.8),
                             facecolor='white', layout='constrained', squeeze=False)
    fig.suptitle('Planned and actual paths, every recorded drive', fontsize=16, color=INK, y=0.995)
    fig.get_layout_engine().set(rect=(0, 0, 1, 0.94))
    for ax in axes.flat[len(drives):]:
        ax.axis('off')
    for ax, (number, drive) in zip(axes.flat, drives.items()):
        gap = deviation(drive['driven'][:, 1:3], drive['planned'])
        draw_map(ax, map_file)
        draw_paths(ax, drive)
        ax.plot(*drive['planned'][0], 'o', ms=8, color=INK, mec='white', mew=2, zorder=5)
        ax.plot(*drive['planned'][-1], 's', ms=8, color=INK, mec='white', mew=2, zorder=5)
        ax.set_title(f'{number}. to {drive["goal"]}   (gap: average {gap.mean():.0f} cm, '
                     f'largest {gap.max():.0f} cm)', loc='left', color=INK, fontsize=11)
        style(ax, 'x [m]', 'y [m]')
    handles, labels = axes.flat[0].get_legend_handles_labels()
    handles += [plt.Line2D([], [], marker=m, color=INK, ls='', ms=8) for m in 'os']
    fig.legend(handles, [*labels, 'Start', 'Goal'], loc='upper center', ncols=4,
               bbox_to_anchor=(0.5, 0.965), frameon=False, labelcolor=INK)
    fig.savefig(out, dpi=110)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description='Plot planned against driven paths.')
    parser.add_argument('folder', type=Path)
    parser.add_argument('--plan', type=int, help='number of the drive (default: the last)')
    parser.add_argument('--map', type=Path, default=DEFAULT_MAP)
    args = parser.parse_args()
    drives = load(args.folder)
    number = args.plan or max(drives)
    place = drives[number]['goal'].lower().replace(' ', '_')
    one = args.folder / f'plan_{number}_{place}.png'
    plot_drive(number, drives[number], args.map, one)
    plot_all(drives, args.map, args.folder / 'all_drives.png')
    print(f'wrote {one} and {args.folder / "all_drives.png"}')
    for n, d in drives.items():
        true, own = (deviation(d['driven'][:, c], d['planned']) for c in ([1, 2], [3, 4]))
        print(f'{n:3d} {d["goal"]:14s} actual: average {true.mean():4.1f} largest '
              f'{true.max():4.1f} cm | own estimate: average {own.mean():4.1f} largest '
              f'{own.max():4.1f} cm')


if __name__ == '__main__':
    main()
