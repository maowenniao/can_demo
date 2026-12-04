import math

import pytest

from gimbal_hmi.geometry import gap_mm_from_theta, theta_deg_from_gap, theta_to_counts


def test_endpoints():
    assert theta_deg_from_gap(120, 0) == pytest.approx(90)
    assert theta_deg_from_gap(120, 120) == pytest.approx(0)
    assert theta_deg_from_gap(120, 60) == pytest.approx(30)


def test_round_trip():
    length = 87.5
    theta = theta_deg_from_gap(length, 20)
    assert gap_mm_from_theta(length, theta) == pytest.approx(20)


def test_rejects_unphysical_gap():
    with pytest.raises(ValueError):
        theta_deg_from_gap(10, 10.1)
    with pytest.raises(ValueError):
        gap_mm_from_theta(10, 90.1)
    with pytest.raises(ValueError):
        theta_deg_from_gap(0, 0)


def test_counts_need_calibration():
    assert theta_to_counts(90, zero_counts=1000, counts_per_rev=3600) == 1900
    with pytest.raises(ValueError):
        theta_to_counts(10, 0, 0)
    assert math.isfinite(theta_deg_from_gap(1, 1))
