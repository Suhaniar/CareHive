"""The LiDAR geometry behind the safety check."""

from math import inf, nan, pi

from hospital_swarm_navigation.navigator import move, scan_points
import pytest
from sensor_msgs.msg import LaserScan


def test_scan_points_skips_beams_without_a_hit():
    scan = LaserScan(angle_min=0.0, angle_increment=pi / 2, range_min=0.12, range_max=3.5,
                     ranges=[1.0, inf, nan, 2.0])
    points = scan_points(scan)
    assert points[0] == pytest.approx((1.0, 0.0), abs=1e-6)
    assert points[1] == pytest.approx((0.0, -2.0), abs=1e-6)
    assert len(points) == 2


def test_move_turns_and_shifts():
    scan = LaserScan(angle_min=0.0, angle_increment=0.1, range_min=0.12, range_max=3.5,
                     ranges=[1.0])
    assert move(scan_points(scan), 5.0, 2.0, pi / 2)[0] == pytest.approx((5.0, 3.0), abs=1e-6)
