"""The Nav2 parameters are complete for any robot in robots.yaml, and RViz shows the path."""

from pathlib import Path

from hospital_swarm_bringup.fleet import load_fleet
from hospital_swarm_bringup.navigation import render_nav2_params
from hospital_swarm_bringup.rviz_config import build_rviz_config
import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]
FLEET = load_fleet(str(SRC / 'hospital_swarm_bringup/config/robots.yaml'))
TEMPLATE = (SRC / 'hospital_swarm_navigation/config/nav2.yaml').read_text(encoding='utf-8')


@pytest.mark.parametrize('name', FLEET.names)
def test_nav2_params_belong_to_the_robot(name):
    text = render_nav2_params(TEMPLATE, FLEET.robot(name), '/maps/floor.yaml')
    params = yaml.safe_load(text)
    amcl = params['/**/amcl']['ros__parameters']
    assert amcl['odom_frame_id'] == f'{name}/odom_imu'
    assert amcl['initial_pose']['x'] == FLEET.robot(name).x
    assert params['/**/map_server']['ros__parameters']['yaml_filename'] == '/maps/floor.yaml'
    assert not [other for other in FLEET.names if other != name and other in text]


def test_rviz_shows_the_map_and_the_path():
    base = yaml.safe_load((SRC / 'hospital_swarm_bringup/rviz/swarm.rviz').read_text())
    displays = build_rviz_config(base, FLEET, navigator='robot_1')[
        'Visualization Manager']['Displays']
    topics = {d['Topic']['Value'] for d in displays if isinstance(d.get('Topic'), dict)}
    assert {'/map', '/robot_1/nav_path'} <= topics
