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


class FakePlane:
    """Replays (time_boot_s, rel_alt) samples; dist_home stays inside the circle."""

    def __init__(self, samples):
        self.samples = iter(samples)
        self.time_boot_s, self.rel_alt, self.dist_home = 0.0, 0.0, 10.0

    def now(self):
        self.update()
        return self.time_boot_s

    def update(self, timeout=0.05):
        self.time_boot_s, self.rel_alt = next(self.samples)


def test_circling_home_waits_for_a_descent_to_reach_the_altitude():
    from sitl import circling_home
    descending = [(t, 60.0 - t) for t in range(0, 31)] + [(t, 30.0) for t in range(31, 60)]
    plane = FakePlane(descending)
    assert circling_home(plane, alt_m=30, radius_m=25, seconds=5)
    assert plane.time_boot_s > 33   # not while still above 33 m
