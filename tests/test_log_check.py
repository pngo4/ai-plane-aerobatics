"""Tests for the pure logic in sim/tools/log_check.py (no log or pymavlink needed)."""

import pytest

from log_check import PRESENT_TYPES, RATE_TYPES, channel_ranges, check, type_stats


def even_times(rate_hz: float, duration_s: float) -> list[float]:
    n = int(rate_hz * duration_s) + 1
    return [i / rate_hz for i in range(n)]


def passing_stats() -> dict:
    stats = {name: type_stats(name, even_times(25, 10)) for name in RATE_TYPES}
    stats.update({name: type_stats(name, [0.0]) for name in PRESENT_TYPES})
    return stats


def test_type_stats_rate_and_gap():
    s = type_stats("ATT", even_times(25, 10))
    assert s.count == 251
    assert s.rate_hz == pytest.approx(25)
    assert s.max_gap_s == pytest.approx(0.04)


def test_type_stats_finds_dropout():
    t = even_times(25, 10)
    t = t[:100] + t[110:]   # 10 samples missing
    assert type_stats("ATT", t).max_gap_s == pytest.approx(0.44)


def test_type_stats_single_sample():
    s = type_stats("MODE", [3.0])
    assert (s.count, s.rate_hz, s.max_gap_s) == (1, 0.0, 0.0)


def test_type_stats_rejects_empty():
    with pytest.raises(ValueError):
        type_stats("ATT", [])


def test_check_passes():
    assert check(passing_stats(), min_rate_hz=20, max_gap_s=0.2) == []


def test_check_slow_rate():
    stats = passing_stats()
    stats["RCIN"] = type_stats("RCIN", even_times(10, 10))
    failures = check(stats, min_rate_hz=20, max_gap_s=0.2)
    assert failures == ["RCIN at 10.0 Hz, need 20 Hz or more"]


def test_check_missing_types():
    stats = passing_stats()
    del stats["ATT"], stats["ARSP"]
    assert check(stats, min_rate_hz=20, max_gap_s=0.2) == ["ATT missing", "ARSP missing"]


def test_check_gap():
    stats = passing_stats()
    t = even_times(25, 10)
    stats["RCOU"] = type_stats("RCOU", t[:50] + t[60:])
    assert check(stats, min_rate_hz=20, max_gap_s=0.2) == ["RCOU has a 440 ms gap, limit 200 ms"]


def test_channel_ranges_skips_empty():
    assert channel_ranges({"C1": [1500, 1100, 1900], "C9": []}) == {"C1": (1100, 1900)}
