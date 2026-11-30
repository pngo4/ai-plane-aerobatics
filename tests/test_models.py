"""Airframe model checks without SITL: settings validation, table shapes, and
flight sanity of the built JSBSim model.

    pytest tests/
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "tools"))

import build_model as bm  # noqa: E402

FT3D_INI = bm.MODELS_DIR / "ft3d" / "ft3d.ini"


def test_ft3d_settings_parse():
    s = bm.read_settings(FT3D_INI)
    assert s["mass_g"] > 0
    assert s["propeller"] == "apc_10x47sf"


def test_unknown_key_rejected(tmp_path):
    bad = tmp_path / "x.ini"
    bad.write_text(FT3D_INI.read_text().replace("[mass]", "[mass]\nmass_lb = 1"))
    with pytest.raises(ValueError, match="unknown keys"):
        bm.read_settings(bad)


def test_non_positive_mass_rejected(tmp_path):
    bad = tmp_path / "x.ini"
    bad.write_text(FT3D_INI.read_text().replace(f"mass_g = {bm.read_settings(FT3D_INI)['mass_g']:g}", "mass_g = 0"))
    with pytest.raises(ValueError, match="mass_g"):
        bm.read_settings(bad)


def test_lift_table_peaks_at_stall_and_is_odd():
    t = bm.lift_table(4.6, 13)
    xs = [x for x, _ in t]
    assert xs == sorted(xs) and xs[0] == pytest.approx(-math.pi) and xs[-1] == pytest.approx(math.pi)
    cl = dict(t)
    peak_x = max(t, key=lambda r: r[1])[0]
    assert math.degrees(peak_x) == pytest.approx(13)
    for x, y in t:
        assert cl[-x] == pytest.approx(-y)


def test_drag_table_minimum_at_zero_alpha():
    t = bm.drag_table(4.6, 13, 0.05, 0.8, 5.0)
    assert min(y for _, y in t) == pytest.approx(0.05)
    assert dict(t)[0.0] == pytest.approx(0.05)


def test_effectiveness_is_monotonic():
    t = bm.effectiveness_table(30, 0.63)
    ys = [y for _, y in t]
    assert ys == sorted(ys)


def test_render_fills_every_placeholder():
    xml = bm.render("ft3d", bm.read_settings(FT3D_INI))
    assert "$" not in xml


jsbsim = pytest.importorskip("jsbsim")


@pytest.fixture(scope="module")
def check():
    import check_model
    return check_model


def test_ft3d_static_thrust_allows_vertical_flight(check):
    fdm = check.load("ft3d")
    thrust, _ = check.static_thrust_n(fdm)
    assert thrust / (check.mass_kg(fdm) * 9.81) > 1.3


def test_ft3d_level_flight_at_cruise(check):
    t = check.trim_level(check.load("ft3d"), 12.0)
    assert 2 < t.alpha_deg < 12
    assert t.throttle < 0.6
    assert abs(t.elevator_norm) < 0.5


def test_ft3d_roll_rate_is_3d_like(check):
    p = check.roll_rate_dps(check.load("ft3d"), 12.0)
    assert 360 < p < 1440
