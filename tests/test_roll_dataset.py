"""Condition draws, entry sticks and clean-roll checks for the roll dataset, without SITL."""

import math

import numpy as np
import pytest

from fly_roll import Entry, StickLimits, entry_sticks_us, throttle_us
from log_to_csv import Trick
from roll_dataset import (NOMINAL, RANGES, Conditions, classify, draw_conditions, roll_turned,
                          latin_hypercube, match_trick, roll_params, rtl_radius_m,
                          sim_wind_dir_deg)


def test_latin_hypercube_has_one_point_per_slice_in_every_dimension():
    u = latin_hypercube(np.random.default_rng(0), 10, 3)
    assert u.shape == (10, 3)
    for dim in range(3):
        assert sorted(np.floor(u[:, dim] * 10).astype(int)) == list(range(10))


def test_draws_are_reproducible_in_range_with_spread_nominals():
    a = draw_conditions(seed=1, n_rolls=60, n_nominal=5)
    assert a == draw_conditions(seed=1, n_rolls=60, n_nominal=5)
    assert a != draw_conditions(seed=2, n_rolls=60, n_nominal=5)
    assert [i for i, c in enumerate(a) if c == NOMINAL] == [0, 12, 24, 36, 48]
    varied = [c for c in a if not c.nominal]
    for name, (lo, hi) in RANGES.items():
        values = [getattr(c, name) for c in varied]
        assert lo <= min(values) and max(values) <= hi, name
    assert {c.turbulence for c in varied} == {0, 1}
    with pytest.raises(ValueError):
        draw_conditions(1, 3, 4)


def test_rtl_radius_grows_with_speed_from_25_m():
    assert rtl_radius_m(12) == 25
    assert rtl_radius_m(20) == 41   # 45 deg bank: 40.8 m, rounded up (RTL_RADIUS is an integer)


def test_roll_params_set_the_conditions():
    c = Conditions(15, 50, 3, 270, 1, 0.1, 10, 5)
    params = roll_params(c)
    assert (params["AIRSPEED_CRUISE"], params["RTL_ALTITUDE"]) == (15, 50)
    # JSBSim gets SIM_WIND_DIR as the direction the wind blows to
    assert (params["SIM_WIND_SPD"], params["SIM_WIND_DIR"], params["SIM_WIND_TURB"]) == (3, 90, 1)
    assert sim_wind_dir_deg(200) == 20
    assert params["SIM_SERVO_SPEED"] == 0.1
    assert params["RTL_RADIUS"] == params["WP_LOITER_RAD"] == 25


def test_entry_sticks_map_attitude_to_fbwa_stick():
    limits = StickLimits(roll_deg=70, pitch_up_deg=25, pitch_down_deg=-20, elevator_reversed=False)
    assert entry_sticks_us(Entry(0, 0), limits) == (1500, 1500)
    assert entry_sticks_us(Entry(35, 12.5), limits) == (1750, 1750)
    assert entry_sticks_us(Entry(-70, -10), limits) == (1000, 1250)
    reversed_ = StickLimits(70, 25, -20, elevator_reversed=True)
    assert entry_sticks_us(Entry(0, 12.5), reversed_) == (1500, 1250)
    with pytest.raises(ValueError, match="bank"):
        entry_sticks_us(Entry(80, 0), limits)


def test_throttle_us_clamps_percent():
    assert (throttle_us(0), throttle_us(45), throttle_us(120)) == (1000, 1450, 2000)


def test_match_trick_takes_the_start_just_after_the_switch():
    tricks = [Trick("Axial Roll", 100.2, 102, "finished"), Trick("Axial Roll", 150.5, 152, "aborted")]
    assert match_trick(tricks, 100.0) == 0
    assert match_trick(tricks, 150.0) == 1
    assert match_trick(tricks, 120.0) is None
    assert match_trick(tricks, None) is None


GOOD = {"param_mismatch": "", "clamped": "", "roll_turns": 1, "alt_loss_m": 3.0,
        "exit_bank_deg": 4.0}


@pytest.mark.parametrize("trick, completed, change, status", [
    (Trick("Axial Roll", 1, 2, "finished"), True, {}, "clean"),
    (None, False, {}, "no_trick"),
    (Trick("Axial Roll", 1, 2, "aborted"), True, {}, "aborted"),
    (Trick("Axial Roll", 1, math.inf, "unfinished"), True, {}, "unfinished"),
    (Trick("Axial Roll", 1, 2, "finished"), False, {}, "fence_or_timeout"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"param_mismatch": "SIM_WIND_SPD=0"},
     "param_mismatch"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"clamped": "ACRO_ROLL_RATE"}, "clamped"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"roll_turns": 0}, "roll_angle"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"roll_turns": 2}, "roll_angle"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"roll_turns": -1}, "clean"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"alt_loss_m": 12.0}, "alt_loss"),
    (Trick("Axial Roll", 1, 2, "finished"), True, {"exit_bank_deg": -25.0}, "exit_bank"),
])
def test_classify_reports_the_first_failed_check(trick, completed, change, status):
    assert classify(trick, completed, {**GOOD, **change}) == status


def write_flights(path, with_log):
    from roll_dataset import FLIGHT_FIELDS
    fields_ = [f for f in FLIGHT_FIELDS if with_log or f != "log"]
    row = {"roll": 1, "nominal": 1, **{k: getattr(NOMINAL, k) for k in RANGES},
           "log": "00000002.BIN", "fired_t_s": 100.5, "completed": 1}
    with (path / "flights.csv").open("w") as handle:
        handle.write(",".join(fields_) + "\n" + ",".join(str(row[f]) for f in fields_) + "\n")


def test_read_flights_takes_each_rolls_log_or_the_only_log(tmp_path):
    from roll_dataset import read_flights
    (tmp_path / "logs").mkdir()
    for name in ("00000001.BIN", "00000002.BIN"):
        (tmp_path / "logs" / name).write_bytes(b"")
    write_flights(tmp_path, with_log=True)
    assert read_flights(tmp_path) == [(1, NOMINAL, "00000002.BIN", 100.5, True)]
    write_flights(tmp_path, with_log=False)       # older single-session flight
    with pytest.raises(ValueError, match="no log column"):
        read_flights(tmp_path)
    (tmp_path / "logs" / "00000001.BIN").unlink()
    assert read_flights(tmp_path)[0][2] == "00000002.BIN"


def ramp(start_deg, turned_deg, n=50):
    """ATT.Roll samples (-180..180) for a steady roll turning turned_deg from start_deg."""
    return [(start_deg + turned_deg * k / (n - 1) + 180) % 360 - 180 for k in range(n)]


def test_roll_turned_counts_full_turns_from_a_banked_entry():
    assert roll_turned(ramp(0, 360)) == (pytest.approx(360), 1)
    assert roll_turned(ramp(17, 343)) == (pytest.approx(343), 1)   # banked entry, level exit
    assert roll_turned(ramp(-15, -320)) == (pytest.approx(-320), -1)
    assert roll_turned(ramp(0, 200))[1] == 1      # ends inverted: exit bank check rejects it
    assert roll_turned(ramp(0, 120))[1] == 0
    assert roll_turned(ramp(0, 700))[1] == 2


def test_hold_turn_is_the_level_turn_during_the_entry_hold():
    from fly_roll import hold_turn_deg
    assert hold_turn_deg(0, 12, 1.5) == 0
    assert hold_turn_deg(-20, 11.8, 1.5) == pytest.approx(-26.0, abs=0.5)   # roll 6, seed 3
    assert hold_turn_deg(20, 15, 1.5) == pytest.approx(20.5, abs=0.5)
