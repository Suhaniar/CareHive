"""robots.yaml parsing and per-robot file generation."""

import os
import xml.etree.ElementTree as ET

from hospital_swarm_bringup.fleet import load_fleet, parse_fleet
from hospital_swarm_bringup.robot_model import bridge_entries, render_sdf, render_urdf
from hospital_swarm_bringup.rviz_config import build_rviz_config
import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.dirname(PKG)
ROBOTS_YAML = os.path.join(PKG, 'config', 'robots.yaml')
TEMPLATE = os.path.join(SRC, 'hospital_swarm_gazebo', 'models', 'turtlebot3_waffle_swarm',
                        'model.sdf.template')
TB3_URDF = '/opt/ros/jazzy/share/turtlebot3_gazebo/urdf/turtlebot3_waffle.urdf'


def test_shipped_robots_yaml():
    fleet = load_fleet(ROBOTS_YAML)
    assert fleet.names == ['robot_1', 'robot_2', 'robot_3']
    assert [r.role for r in fleet.robots] == ['master', 'slave', 'slave']
    assert fleet.cmd_vel_stamped is True


def test_one_line_adds_a_robot():
    with open(ROBOTS_YAML) as f:
        data = yaml.safe_load(f)
    data['robots'].append({'name': 'robot_4', 'x': 6.8, 'y': -8.6, 'role': 'slave'})
    assert parse_fleet(data).names[-1] == 'robot_4'


@pytest.mark.parametrize('bad', [
    {'robots': []},
    {'role_colors': {'slave': [0, 0, 0, 1]},
     'robots': [{'name': 'a', 'x': 0, 'y': 0, 'role': 'master'}]},
    {'role_colors': {'slave': [0, 0, 0, 1]},
     'robots': [{'name': 'a', 'x': 0, 'y': 0, 'role': 'slave'},
                {'name': 'a', 'x': 1, 'y': 0, 'role': 'slave'}]},
    {'role_colors': {'slave': [0, 0, 0, 1]},
     'robots': [{'name': '1bad', 'x': 0, 'y': 0, 'role': 'slave'}]},
])
def test_rejects_bad_fleets(bad):
    with pytest.raises(ValueError):
        parse_fleet(bad)


def test_sdf_is_namespaced_and_coloured():
    fleet = load_fleet(ROBOTS_YAML)
    with open(TEMPLATE) as f:
        sdf = render_sdf(f.read(), fleet.robot('robot_2'), fleet)
    root = ET.fromstring(sdf)
    topics = {t.text for t in root.iter('topic')}
    assert {'/robot_2/cmd_vel', '/robot_2/scan', '/robot_2/imu',
            '/robot_2/joint_states'} <= topics
    assert root.find('.//odom_topic').text == '/robot_2/odom'
    assert root.find('.//child_frame_id').text == 'robot_2/base_footprint'
    assert '0.055 0.549 0.596' in sdf and 'robot_1' not in sdf
    # braking and turning must be acceleration-limited, or the wheels skid and odometry drifts
    for limit in ('min_linear_acceleration', 'max_angular_acceleration',
                  'min_angular_acceleration', 'max_linear_velocity', 'max_angular_velocity'):
        assert root.find(f'.//{limit}') is not None, limit
    # casters are frictionless (ideal swivel casters)
    for caster in ('caster_back_left_link', 'caster_back_right_link'):
        mu = root.find(f".//link[@name='{caster}']/collision/surface/friction/ode/mu")
        assert mu is not None and float(mu.text) == 0.0, caster


def test_floor_grips_the_wheels():
    # DART uses min(wheel mu, floor mu): at floor mu 1.0 the wheels skid in fast in-place turns
    # and odometry heading drifts ~6 deg per turn sequence; 2.0 keeps it within 1 deg
    world = os.path.join(SRC, 'hospital_swarm_gazebo', 'worlds', 'hospital_floor.sdf')
    root = ET.parse(world).getroot()
    ground = root.find(".//model[@name='ground']")
    assert ground is not None
    for tag in ('mu', 'mu2'):
        mu = ground.find(f'.//collision/surface/friction/ode/{tag}')
        assert mu is not None and float(mu.text) >= 2.0, tag


@pytest.mark.skipif(not os.path.exists(TB3_URDF), reason='turtlebot3_gazebo not installed')
def test_urdf_gets_role_colour_and_beacon():
    fleet = load_fleet(ROBOTS_YAML)
    with open(TB3_URDF) as f:
        urdf = render_urdf(f.read(), fleet.robot('robot_1'), fleet)
    root = ET.fromstring(urdf)
    assert root.find("link[@name='role_beacon']") is not None
    base = root.find("link[@name='base_link']")
    assert base.find('visual/material').get('name') == 'role_colour'


def test_bridge_has_every_topic_and_no_clock():
    fleet = load_fleet(ROBOTS_YAML)
    entries = bridge_entries(fleet.robot('robot_3'), fleet)
    ros = {e['ros_topic_name'] for e in entries}
    assert ros == {'/robot_3/cmd_vel', '/robot_3/odom', '/tf', '/robot_3/scan',
                   '/robot_3/imu', '/robot_3/joint_states'}
    cmd = next(e for e in entries if e['ros_topic_name'] == '/robot_3/cmd_vel')
    assert cmd['ros_type_name'] == 'geometry_msgs/msg/TwistStamped'


def test_rviz_gets_three_displays_per_robot():
    fleet = load_fleet(ROBOTS_YAML)
    with open(os.path.join(PKG, 'rviz', 'swarm.rviz')) as f:
        base = yaml.safe_load(f)
    n_base = len(base['Visualization Manager']['Displays'])
    cfg = build_rviz_config(base, fleet)
    assert len(cfg['Visualization Manager']['Displays']) == n_base + 3 * len(fleet.robots)


def test_floor_plan_markers_from_generated_layout():
    from hospital_swarm_bringup.floor_plan_publisher import build_markers
    layout_file = os.path.join(SRC, 'hospital_swarm_gazebo', 'worlds',
                               'hospital_floor_layout.yaml')
    with open(layout_file) as f:
        layout = yaml.safe_load(f)
    msg = build_markers(layout)
    namespaces = {m.ns for m in msg.markers}
    assert namespaces == {'areas', 'labels', 'walls', 'docks'}
    assert sum(m.ns == 'walls' for m in msg.markers) == len(layout['walls_xy_size'])
    assert all(m.scale.x > 0 and m.scale.y > 0 for m in msg.markers if m.ns == 'areas')
    assert all(isinstance(m.scale.x, float) for m in msg.markers)
