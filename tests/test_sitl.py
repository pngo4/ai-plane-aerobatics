"""Field geometry used for the SITL geofence, without SITL."""

import pytest

from sitl import angle_diff, distance_m, field_rectangle

HOME = (33.64311, -117.82610)


def test_field_rectangle_has_requested_size_and_center():
    a, b, c, d = field_rectangle(HOME, 120, 300, 160, 0)
    assert distance_m(a, b) == pytest.approx(160, abs=0.5)
    assert distance_m(b, c) == pytest.approx(300, abs=0.5)
    assert distance_m(a, c) == pytest.approx(340, abs=0.5)   # diagonal
    center = ((a[0] + c[0]) / 2, (a[1] + c[1]) / 2)
    assert distance_m(HOME, center) < 0.5


def test_angle_diff_wraps_around_north():
    assert angle_diff(350, 10) == 20
    assert angle_diff(120, 300) == 180
