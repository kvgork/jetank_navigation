"""Tests for the pure helpers of scripts/scan_sector_filter.py."""

import importlib.util
import math
import os

_PATH = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'scan_sector_filter.py')
_spec = importlib.util.spec_from_file_location('scan_sector_filter', _PATH)
ssf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ssf)


def test_in_sectors_plain_and_wrapping():
    assert ssf.in_sectors(0.0, [(-40.0, 40.0)])
    assert ssf.in_sectors(40.0, [(-40.0, 40.0)])
    assert not ssf.in_sectors(41.0, [(-40.0, 40.0)])
    assert ssf.in_sectors(-179.0, [(170.0, -170.0)])
    assert not ssf.in_sectors(0.0, [(170.0, -170.0)])


def test_mask_front_with_laser_rotated_180():
    # 360 beams, laser angle -180..179 deg; laser yaw 180 in the robot frame.
    n = 360
    ranges = [1.0] * n
    out = ssf.mask_ranges(ranges, math.radians(-180.0), math.radians(1.0), 180.0,
                          [(-40.0, 40.0)])
    for i, r in enumerate(out):
        laser_deg = -180 + i
        robot_deg = ssf.wrap_deg(laser_deg + 180.0)
        if -40.0 <= robot_deg <= 40.0:
            assert math.isnan(r), (laser_deg, robot_deg)
        else:
            assert r == 1.0, (laser_deg, robot_deg)
    # robot front (0 deg) = laser 180 deg, robot left (+90) = laser -90 deg
    assert sum(math.isnan(r) for r in out) == 81


def test_input_not_modified():
    ranges = [2.0, 2.0]
    ssf.mask_ranges(ranges, 0.0, math.pi, 0.0, [(-1.0, 1.0)])
    assert ranges == [2.0, 2.0]
