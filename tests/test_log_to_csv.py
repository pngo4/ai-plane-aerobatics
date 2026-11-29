"""Tests for sim/tools/log_to_csv.py and log_io.py (no log or pymavlink needed)."""

import csv
import math
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest

import log_to_csv
from log_io import iter_log_messages
from log_to_csv import (FIELDS, Trick, build_rows, collect, file_names, find_tricks, low_pass,
                        mode_span, slug, windows)


def msg(kind, t_s, **fields):
    return SimpleNamespace(get_type=lambda: kind, TimeUS=round(t_s * 1e6), **fields)


def flight(start_s=1.0, finish_s=1.2, name="Axial Roll"):
    """25 Hz state/action records from 0 to 2 s around one Lua trick."""
    records = [msg("MODE", 0, ModeNum=5),
               msg("MSG", start_s, Message=f"Trick 1 started ({name})"),
               msg("MSG", finish_s, Message=f"Finishing {name}!")]
    for k in range(51):
        t = k * 0.04
        records += [msg("IMU", t, I=0, GyrX=0.1, GyrY=0.2, GyrZ=0.3),
                    msg("IMU", t, I=1, GyrX=9, GyrY=9, GyrZ=9),
                    msg("ARSP", t, I=0, Airspeed=12),
                    msg("POS", t, RelHomeAlt=40),
                    msg("RCIN", t, C1=1500, C2=1500, C3=1600, C4=1500),
                    msg("RCOU", t, C1=1000 + k, C2=1500, C3=1600, C4=1500),
                    msg("ATT", t, Roll=90, Pitch=0, Yaw=180)]
        if start_s <= t + 0.01 < finish_s:   # Lua command, just after each ATT sample
            records.append(msg("AEXP", t + 0.01, Thr=55, R=180, P=0, Y=-90))
    return sorted(records, key=lambda m: m.TimeUS)


def test_find_tricks_finished_aborted_unfinished():
    texts = [(1, "Trick 1 selected (Axial Roll)"),
             (2, "Trick 1 started (Axial Roll)"), (3, "Finishing Axial Roll!"),
             (4, "Trick 2 started (Loop)"), (5, "Trick aborted"),
             (6, "Trick 1 started (Axial Roll)")]
    assert find_tricks(texts) == [Trick("Axial Roll", 2, 3, "finished"),
                                  Trick("Loop", 4, 5, "aborted"),
                                  Trick("Axial Roll", 6, math.inf, "unfinished")]


def test_find_tricks_reads_policy_messages_relayed_from_the_gcs():
    texts = [(1, "GCS:Trick 1 started (Policy Roll)"), (2, "GCS:Finishing Policy Roll!"),
             (3, "SRC=255/0:Trick 1 started (Policy Roll)"), (4, "SRC=255/0:Trick aborted")]
    assert find_tricks(texts) == [Trick("Policy Roll", 1, 2, "finished"),
                                  Trick("Policy Roll", 3, 4, "aborted")]


def test_script_abort_message_marks_the_next_finish_aborted():
    texts = [(1, "Trick 1 started (Axial Roll)"), (2, "Too low altitude, aborting"),
             (2, "Finishing Axial Roll!"),
             (3, "Trick 1 started (Axial Roll)"), (4, "Finishing Axial Roll!")]
    assert find_tricks(texts) == [Trick("Axial Roll", 1, 2, "aborted"),
                                  Trick("Axial Roll", 3, 4, "finished")]


def test_slug_and_file_names_number_per_maneuver():
    assert slug("Axial Roll") == "axial_roll"
    assert slug("Half Cuban-Eight") == "half_cuban_eight"
    tricks = [Trick(n, 0, 1, "finished") for n in ("Roll", "Loop", "Roll")]
    assert file_names(tricks) == ["roll_01.csv", "loop_01.csv", "roll_02.csv"]


def test_mode_span_covers_repeated_records_of_one_mode():
    modes = [(0, 11), (5, 5), (6, 5), (9, 11)]
    assert mode_span(modes, 7) == (5, 9)
    assert mode_span(modes, 10) == (9, math.inf)
    with pytest.raises(ValueError, match="no MODE"):
        mode_span(modes, -1)


def test_windows_pad_then_clip_to_mode_and_neighbours():
    tricks = [Trick("Roll", 10, 11, "finished"), Trick("Roll", 12, 13, "aborted"),
              Trick("Loop", 20, 22, "finished")]
    modes = [(0, 11), (8.5, 5), (25, 11)]
    assert windows(tricks, modes, 2) == [(8.5, 12), (11, 15), (18, 24)]
    assert windows(tricks, modes, 0) == [(10, 11), (12, 13), (20, 22)]
    with pytest.raises(ValueError, match="pad-s"):
        windows(tricks, modes, -1)


def test_padding_rows_are_flagged_zero():
    log = collect(flight())
    (trick,) = find_tricks(log.texts)
    (window,) = windows([trick], log.modes, 0.1)
    rows = build_rows(log.series, trick, window)
    assert [(round(r["t_s"], 2), r["trick"]) for r in rows] == [
        (0.92, 0), (0.96, 0), (1.0, 1), (1.04, 1), (1.08, 1), (1.12, 1), (1.16, 1),
        (1.2, 0), (1.24, 0), (1.28, 0)]


def test_rows_cover_trick_window_with_units_and_both_actions():
    log = collect(flight())
    (trick,) = find_tricks(log.texts)
    rows = build_rows(log.series, trick, (trick.start_s, trick.end_s))
    assert [round(r["t_s"], 2) for r in rows] == [1.0, 1.04, 1.08, 1.12, 1.16]
    first = rows[0]
    assert list(first) == list(FIELDS)
    assert (first["maneuver"], first["trick"]) == ("axial_roll", 1)
    assert first["roll_rad"] == pytest.approx(math.pi / 2)
    assert first["yaw_rad"] == pytest.approx(math.pi)
    assert (first["roll_rate_rad_s"], first["yaw_rate_rad_s"]) == (0.1, 0.3)   # IMU instance 0
    assert (first["airspeed_m_s"], first["alt_rel_home_m"]) == (12, 40)
    assert (first["rcin3_us"], first["rcou1_us"]) == (1600, 1025)
    # no Lua command yet at the start message; then the latest one, in rad/s
    assert first["throttle_cmd_pct"] == first["roll_rate_cmd_rad_s"] == ""
    second = rows[1]
    assert second["roll_rate_cmd_rad_s"] == pytest.approx(math.pi)
    assert second["yaw_rate_cmd_rad_s"] == pytest.approx(-math.pi / 2)
    assert (second["pitch_rate_cmd_rad_s"], second["throttle_cmd_pct"]) == (0, 55)


def test_commands_are_blank_in_the_padding():
    log = collect(flight())
    (trick,) = find_tricks(log.texts)
    rows = build_rows(log.series, trick, (0.9, 1.3))
    assert all(r["throttle_cmd_pct"] == "" for r in rows if not r["trick"])
    assert [r["throttle_cmd_pct"] for r in rows if r["trick"]] == ["", 55, 55, 55, 55]


def test_rows_hold_latest_sample_never_a_future_one():
    records = [m for m in flight() if m.get_type() != "RCOU"]
    records += [msg("RCOU", 0.0, C1=1100, C2=1500, C3=1500, C4=1500),
                msg("RCOU", 1.05, C1=1900, C2=1500, C3=1500, C4=1500)]
    log = collect(sorted(records, key=lambda m: m.TimeUS))
    (trick,) = find_tricks(log.texts)
    window = (trick.start_s, trick.end_s)
    with pytest.raises(ValueError, match="no RCOU"):   # 1.0 s sample is 1 s old
        build_rows(log.series, trick, window)
    log.series["RCOU"][0][0] = 0.9
    rows = build_rows(log.series, trick, window)
    assert [r["rcou1_us"] for r in rows] == [1100, 1100, 1900, 1900, 1900]


def test_collect_fails_on_missing_topic_and_time_reset():
    with pytest.raises(ValueError, match="no ARSP"):
        collect([m for m in flight() if m.get_type() != "ARSP"])
    with pytest.raises(ValueError, match="no MODE"):
        collect([m for m in flight() if m.get_type() != "MODE"])
    with pytest.raises(ValueError, match="no AEXP.*aero setup"):
        collect([m for m in flight() if m.get_type() != "AEXP"])
    with pytest.raises(ValueError, match="backwards"):
        collect(flight() + [msg("ATT", 0.5, Roll=0, Pitch=0, Yaw=0)])


def test_main_writes_one_csv_per_finished_trick(tmp_path):
    records = flight() + [msg("MSG", 1.5, Message="Trick 1 started (Axial Roll)"),
                          msg("MSG", 1.6, Message="Trick aborted"),
                          msg("MSG", 1.7, Message="Trick 1 started (Axial Roll)"),
                          msg("MSG", 1.9, Message="Finishing Axial Roll!")]
    records += [msg("AEXP", 1.71 + 0.04 * k, Thr=50, R=90, P=0, Y=0) for k in range(5)]
    records.sort(key=lambda m: m.TimeUS)
    argv = ["log_to_csv.py", str(tmp_path / "00000002.BIN"), "--pad-s", "0.1",
            "--out-dir", str(tmp_path)]
    with patch.object(sys, "argv", argv), \
         patch.object(log_to_csv, "iter_log_messages", return_value=iter(records)):
        log_to_csv.main()
    assert sorted(p.name for p in tmp_path.glob("*.csv")) == ["axial_roll_01.csv",
                                                             "axial_roll_02.csv"]
    with (tmp_path / "axial_roll_02.csv").open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    # 0.1 s before would reach into the aborted trick (ends 1.6 s), so it is clipped there
    assert [(round(float(r["t_s"]), 2), r["trick"]) for r in rows] == [
        (1.6, "0"), (1.64, "0"), (1.68, "0"), (1.72, "1"), (1.76, "1"),
        (1.8, "1"), (1.84, "1"), (1.88, "1"), (1.92, "0"), (1.96, "0")]
    assert rows[0]["maneuver"] == "axial_roll"


def test_main_fails_without_finished_tricks(tmp_path):
    records = [m for m in flight() if m.get_type() != "MSG"]
    argv = ["log_to_csv.py", str(tmp_path / "x.BIN"), "--out-dir", str(tmp_path)]
    with patch.object(sys, "argv", argv), \
         patch.object(log_to_csv, "iter_log_messages", return_value=iter(records)), \
         pytest.raises(SystemExit, match="no finished Lua tricks"):
        log_to_csv.main()


def test_shared_reader_closes_after_success_and_decode_error(tmp_path):
    source = tmp_path / "flight.BIN"
    source.write_bytes(b"mock")
    connection = MagicMock()
    fake = SimpleNamespace(mavutil=SimpleNamespace(
        mavlink_connection=MagicMock(return_value=connection)))
    first = msg("MODE", 0)
    with patch.dict(sys.modules, {"pymavlink": fake}):
        connection.recv_match.side_effect = [first, None]
        assert list(iter_log_messages(source, ["MODE"])) == [first]
        connection.close.assert_called_once()
        connection.reset_mock()
        connection.recv_match.side_effect = ValueError("bad record")
        with pytest.raises(ValueError, match="bad record"):
            list(iter_log_messages(source, ["MODE"]))
        connection.close.assert_called_once()


def test_main_skips_a_trick_with_a_sensor_gap(tmp_path, monkeypatch, capsys):
    good = flight(start_s=0.4, finish_s=0.6)
    bad = [msg("MSG", 1.4, Message="Trick 1 started (Axial Roll)"),
           msg("MSG", 1.6, Message="Finishing Axial Roll!")]
    records = [m for m in good if not (m.get_type() == "ARSP" and m.TimeUS > 1.0e6)] + bad
    monkeypatch.setattr(log_to_csv, "iter_log_messages",
                        lambda path, types: sorted(records, key=lambda m: m.TimeUS))
    monkeypatch.setattr(sys, "argv", ["log_to_csv.py", str(tmp_path / "f.BIN"),
                                      "--pad-s", "0", "--out-dir", str(tmp_path)])
    log_to_csv.main()
    assert sorted(p.name for p in tmp_path.glob("*.csv")) == ["axial_roll_01.csv"]
    assert "Skipping Axial Roll at 1.4" in capsys.readouterr().out


def test_low_pass_starts_at_the_first_sample_and_smooths_a_zig_zag():
    times = [0.03 * k for k in range(40)]
    zig = [(100.0 + (60 if k % 2 else -60),) for k in range(40)]
    out = low_pass(times, zig, 5.0)
    assert out[0] == (40.0,)
    assert all(abs(v[0] - 100) < 20 for v in out[20:])          # +-60 swing down to under +-20
    step = low_pass([0.0, 0.1, 10.0], [(0.0,), (1.0,), (1.0,)], 5.0)
    assert step[1][0] == pytest.approx(0.1 / (0.1 + 1 / (2 * math.pi * 5)))
    assert step[2][0] == pytest.approx(1.0, abs=1e-3)
    with pytest.raises(ValueError):
        low_pass(times, zig, 0)


def test_low_passed_labels_follow_the_commands_on_trick_rows():
    log = collect(flight())
    (trick,) = find_tricks(log.texts)
    rows = build_rows(log.series, trick, (0.9, 1.3))
    cmd = [r for r in rows if r["trick"] and r["throttle_cmd_pct"] != ""]
    assert all(r["throttle_cmd_lp_pct"] == pytest.approx(55) for r in cmd)       # constant input
    assert all(r["roll_rate_cmd_lp_rad_s"] == pytest.approx(math.pi) for r in cmd)
    assert all(r["throttle_cmd_lp_pct"] == "" for r in rows if not r["trick"])
