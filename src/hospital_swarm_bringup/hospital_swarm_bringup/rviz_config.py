"""Build the RViz config from rviz/swarm.rviz plus per-robot displays from robots.yaml."""

from __future__ import annotations

import copy
from typing import Any

from hospital_swarm_bringup.fleet import Fleet

# Scan / trail colours per robot index (RViz "R; G; B"), cycled if there are more robots.
PALETTE = ['232; 163; 61', '14; 140; 152', '220; 80; 70', '120; 150; 230', '150; 200; 90',
           '200; 120; 200']


def _topic(name: str, reliability: str = 'Reliable', durability: str = 'Volatile') -> dict:
    return {'Value': name, 'Depth': 5, 'History Policy': 'Keep Last',
            'Reliability Policy': reliability, 'Durability Policy': durability}


def robot_displays(name: str, color: str) -> list[dict[str, Any]]:
    return [
        {
            'Class': 'rviz_default_plugins/RobotModel', 'Name': f'{name} model',
            'Enabled': True, 'Description Source': 'Topic',
            'Description Topic': _topic(f'/{name}/robot_description',
                                        durability='Transient Local'),
            'TF Prefix': name, 'Visual Enabled': True, 'Collision Enabled': False,
            'Alpha': 1,
        },
        {
            'Class': 'rviz_default_plugins/LaserScan', 'Name': f'{name} scan', 'Enabled': True,
            'Topic': _topic(f'/{name}/scan', reliability='Best Effort'),
            'Color Transformer': 'FlatColor', 'Color': color, 'Style': 'Flat Squares',
            'Size (m)': 0.06, 'Alpha': 1, 'Decay Time': 0, 'Use Fixed Frame': True,
        },
        {
            'Class': 'rviz_default_plugins/Odometry', 'Name': f'{name} odom trail',
            'Enabled': True, 'Topic': _topic(f'/{name}/odom'), 'Keep': 400,
            'Position Tolerance': 0.1, 'Angle Tolerance': 0.5,
            'Shape': {'Value': 'Arrow', 'Color': color, 'Alpha': 0.8, 'Shaft Length': 0.25,
                      'Shaft Radius': 0.02, 'Head Length': 0.08, 'Head Radius': 0.05},
            'Covariance': {'Value': False},
        },
    ]


def slam_map_display() -> dict[str, Any]:
    return {
        'Class': 'rviz_default_plugins/Map', 'Name': 'SLAM map', 'Enabled': True,
        'Topic': _topic('/map', durability='Transient Local'),
        'Update Topic': _topic('/map_updates'),
        'Color Scheme': 'map', 'Alpha': 1, 'Draw Behind': True,
    }


def navigation_displays(robot: str) -> list[dict[str, Any]]:
    grid = slam_map_display()
    grid['Name'] = 'Navigation map'
    return [grid, {
        'Class': 'rviz_default_plugins/Path', 'Name': f'{robot} path', 'Enabled': True,
        'Topic': _topic(f'/{robot}/nav_path', durability='Transient Local'),
        'Color': '30; 160; 60', 'Line Style': 'Billboards', 'Line Width': 0.06, 'Alpha': 1,
    }]


def build_rviz_config(base: dict[str, Any], fleet: Fleet, slam: bool = False,
                      navigator: str = '') -> dict[str, Any]:
    cfg = copy.deepcopy(base)
    displays = cfg['Visualization Manager']['Displays']
    if slam or navigator:
        # The floor plan would cover the robot's own map. Tick it in RViz to compare.
        for display in displays:
            if display['Name'] == 'Floor plan':
                display['Enabled'] = False
        displays += navigation_displays(navigator) if navigator else [slam_map_display()]
    for i, robot in enumerate(fleet.robots):
        displays.extend(robot_displays(robot.name, PALETTE[i % len(PALETTE)]))
    return cfg
