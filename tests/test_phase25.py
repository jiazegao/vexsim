"""Regression checks for the Phase 25 log experiments."""

import math

import pytest

from examples.scripts.mcl_motion import backing, lateral_x
from vexsim.mcllog import STATS, MclLog, Update


def test_sideways_travel_is_projected_in_the_robot_frame():
    # Facing north, back up ten inches and slide eight east. Then drive straight.
    rows = [(0, "", 2, 30, 90), (1, "", 10, 20, 90), (2, "", 10, 12, 90)]
    assert lateral_x(rows) == pytest.approx(8)
    # The midpoint of a turn through south is -90, even with wrapped headings.
    assert lateral_x([(0, "", 0, 0, 269), (1, "", 1, 0, -89)]) == pytest.approx(1)


def test_backing_uses_the_wall_independently_of_the_estimate():
    updates = []
    for i in range(75):
        stats = [0.0] * len(STATS)
        stats[STATS.index("d_vert")] = -1.5 if 36 <= i <= 40 else 0.0
        stats[STATS.index("imu_theta")] = math.pi / 2
        # The sensor is 5 inches to the left of center. MCL thinks x=4.
        # A 75.2 in reading to the -70.2 wall puts the center at x=10.
        x = 0 if i < 40 else 4
        ray = (75.2 * 25.4 if i >= 45 else 9999, x - 5, 0, math.pi)
        updates.append(
            Update(9 + i * 0.03, (), (), (x, 0, math.pi / 2), (0, 0), (ray,) * 5, tuple(stats))
        )
    segment, report = backing(MclLog("turn", updates))
    assert segment.updates[-1] == updates[49]
    assert report["peak_in_s"] == pytest.approx(-50)
    assert report["wall_gap_in"] == pytest.approx(10)
    assert report["estimate_x"] == 4
    with pytest.raises(ValueError, match="near-normal"):
        backing(MclLog("cut", updates[:44]))
    with pytest.raises(ValueError, match="increasing"):
        backing(MclLog("out of order", updates[::-1]))
