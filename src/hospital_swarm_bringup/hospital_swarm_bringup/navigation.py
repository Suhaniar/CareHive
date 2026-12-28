"""Fill in hospital_swarm_navigation/config/nav2.yaml for the robot that navigates."""

from __future__ import annotations

import re

from hospital_swarm_bringup.fleet import RobotSpec


def render_nav2_params(template: str, robot: RobotSpec, map_file: str) -> str:
    body = '\n'.join(line for line in template.splitlines() if not line.startswith('#'))
    values = {'@NS@': robot.name, '@X@': f'{robot.x:.6f}', '@Y@': f'{robot.y:.6f}',
              '@YAW@': f'{robot.yaw:.6f}', '@MAP@': map_file}
    for key, value in values.items():
        body = body.replace(key, value)
    leftover = re.findall(r'@[A-Z_]+@', body)
    if leftover:
        raise ValueError(f'unfilled placeholders in nav2.yaml: {sorted(set(leftover))}')
    return body + '\n'
