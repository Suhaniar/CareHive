"""SLAM: odometry, frame names, tuning that must match the robot, and the RViz map."""

from math import cos, pi, radians, sin
import os
import xml.etree.ElementTree as ET

from hospital_swarm_bringup.fleet import load_fleet
from hospital_swarm_bringup.imu_odometry import ImuOdometry, Pose2
from hospital_swarm_bringup.robot_model import render_sdf
from hospital_swarm_bringup.rviz_config import build_rviz_config
from hospital_swarm_bringup.slam import slam_frames
import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEMPLATE = os.path.join(os.path.dirname(PKG), 'hospital_swarm_gazebo', 'models',
                        'turtlebot3_waffle_swarm', 'model.sdf.template')


@pytest.fixture
def fleet():
    return load_fleet(os.path.join(PKG, 'config', 'robots.yaml'))


@pytest.fixture
def tuning():
    with open(os.path.join(PKG, 'config', 'slam.yaml')) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def drive(moves, yaw_error=0.0):
    """
    Drive (distance, turn) steps from the origin; return [(true pose, wheel odometry)].

    yaw_error is how much of every turn the wheels miss, as a fraction.
    """
    true = wheel = Pose2(0.0, 0.0, 0.0)
    steps = [(true, wheel)]
    for distance, turn in moves:
        true = true * Pose2(distance * cos(turn / 2), distance * sin(turn / 2), turn)
        seen = turn * (1.0 - yaw_error)
        wheel = wheel * Pose2(distance * cos(seen / 2), distance * sin(seen / 2), seen)
        steps.append((true, wheel))
    return steps


def assert_pose(actual, expected, tol=1e-6):
    assert (actual.x, actual.y) == pytest.approx((expected.x, expected.y), abs=tol)
    assert cos(actual.yaw - expected.yaw) == pytest.approx(1.0, abs=tol)


# Forwards, a turn on the spot, an arc through +-180 deg, and backwards.
ROUTE = [(0.1, 0.0)] * 20 + [(0.0, 0.1)] * 10 + [(0.1, 0.1)] * 30 + [(-0.1, -0.02)] * 25


@pytest.mark.parametrize('wheels_miss', [0.0, 0.05])
def test_odometry_follows_the_imu_heading(wheels_miss):
    spawn, compass = Pose2(8.5, -8.6, radians(90)), 0.7  # the IMU's zero is arbitrary
    odometry = ImuOdometry(spawn)
    steps = drive(ROUTE, wheels_miss)
    for true, wheel in steps:
        pose = odometry.update(wheel, true.yaw + compass)
        # what the node publishes, chained with Gazebo's wheel odometry, must be the fused pose
        assert_pose((pose * wheel.inverse()) * wheel, pose)
        assert_pose(pose, spawn * true)
    drift = steps[-1][1] * steps[-1][0].inverse()
    assert (abs(drift.yaw) > radians(5)) == (wheels_miss > 0)  # the wheels alone are wrong


def test_odometry_started_late_continues_from_the_wheels():
    # As if the node came up when the robot had already moved.
    spawn, wheel = Pose2(1.0, 2.0, pi / 2), Pose2(3.0, 0.5, 0.2)
    assert_pose(ImuOdometry(spawn).update(wheel, imu_yaw=-2.0), spawn * wheel)


def test_frames_follow_the_robot_name(tuning):
    frames = slam_frames('robot_7')
    assert frames['map_frame'] == 'map'
    assert frames['odom_frame'] == 'robot_7/odom_imu'
    assert frames['base_frame'] == 'robot_7/base_footprint'
    assert frames['scan_topic'] == '/robot_7/scan'
    assert not set(frames) & set(tuning), 'slam.yaml must not name a robot'


def test_laser_range_matches_the_robot(fleet, tuning):
    with open(TEMPLATE) as f:
        root = ET.fromstring(render_sdf(f.read(), fleet.robots[0], fleet))
    lidar = root.find(".//sensor[@type='gpu_lidar']/lidar/range")
    assert tuning['max_laser_range'] == float(lidar.find('max').text)
    assert tuning['min_laser_range'] == float(lidar.find('min').text)


def test_search_grid_contains_the_odometry_guess(tuning):
    # Otherwise every match is biased and the map falls apart (seen with an offset of 0.2 rad).
    coarse = tuning['coarse_angle_resolution']
    steps = {
        'coarse heading': tuning['coarse_search_angle_offset'] / coarse,
        'fine heading': coarse / 2 / tuning['fine_search_angle_offset'],
        'position': tuning['correlation_search_space_dimension'] / 2
        / (2 * tuning['correlation_search_space_resolution']),
    }
    for name, n in steps.items():
        assert n == pytest.approx(round(n), abs=0.01), name


def test_smear_is_in_the_range_karto_accepts(tuning):
    # Karto throws outside 0.5 .. 10 cells, which kills the node when the first scan arrives.
    for prefix in ('correlation', 'loop'):
        cells = (tuning[f'{prefix}_search_space_smear_deviation']
                 / tuning[f'{prefix}_search_space_resolution'])
        assert 0.5 <= cells <= 10.0 + 1e-9, prefix


def test_rviz_shows_the_map_only_while_mapping(fleet):
    with open(os.path.join(PKG, 'rviz', 'swarm.rviz')) as f:
        base = yaml.safe_load(f)

    def displays(slam):
        cfg = build_rviz_config(base, fleet, slam=slam)
        return {d['Name']: d for d in cfg['Visualization Manager']['Displays']}

    assert 'SLAM map' not in displays(False)
    assert displays(False)['Floor plan']['Enabled'] is True
    mapping = displays(True)
    assert mapping['SLAM map']['Topic']['Value'] == slam_frames('robot_1')['map_name']
    assert mapping['SLAM map']['Topic']['Durability Policy'] == 'Transient Local'
    assert mapping['Floor plan']['Enabled'] is False
