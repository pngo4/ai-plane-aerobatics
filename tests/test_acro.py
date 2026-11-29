"""ACRO stick mapping (sim/tools/acro.py)."""

import pytest

from acro import Axis


def rate_from_pwm(a: Axis, pwm: int) -> float:
    """ArduPlane's ACRO: deadzone, expo, times ACRO_*_RATE (the forward mapping)."""
    if abs(pwm - a.trim_us) <= a.deadzone_us:
        return 0.0
    if pwm > a.trim_us:
        stick = (pwm - a.trim_us - a.deadzone_us) / (a.max_us - a.trim_us - a.deadzone_us)
    else:
        stick = -(a.trim_us - a.deadzone_us - pwm) / (a.trim_us - a.deadzone_us - a.min_us)
    sign = -1 if (stick < 0) != a.reversed else 1
    return sign * a.stick_to_rate(abs(stick)) * a.full_rate_deg_s


@pytest.mark.parametrize("expo", [0.0, 0.25])
@pytest.mark.parametrize("reversed_", [False, True])
@pytest.mark.parametrize("rate", [-300.0, -45.0, 10.0, 200.0])
def test_pwm_inverts_acro_mapping(expo, reversed_, rate):
    a = Axis(1, 1000, 1500, 2000, 20, reversed_, 360.0, expo)
    assert rate_from_pwm(a, a.pwm(rate)) == pytest.approx(rate, abs=2.0)


def test_pwm_clamps_to_acro_rate_and_centres_at_zero():
    a = Axis(1, 1000, 1500, 2000, 20, False, 360.0, 0.0)
    assert a.pwm(1000.0) == 2000
    assert a.pwm(-1000.0) == 1000
    assert a.pwm(0.0) == 1500
