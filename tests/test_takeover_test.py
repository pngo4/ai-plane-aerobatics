"""Takeover timing from the log (sim/tools/takeover_test.py)."""

from takeover_test import PILOT_STICKS_US, switch_edge_s, takeover

AI = (1700, 1400, 1800, 1550)


def test_takeover_latency_and_held():
    rcin = [(0.0, AI), (0.1, AI), (0.2, AI), (0.3, PILOT_STICKS_US), (0.4, PILOT_STICKS_US)]
    latency, held = takeover(rcin, 0.05, 1.0)
    assert abs(latency - 0.25) < 1e-9 and held


def test_takeover_not_held_if_ai_comes_back():
    rcin = [(0.0, AI), (0.2, PILOT_STICKS_US), (0.4, AI), (0.6, PILOT_STICKS_US)]
    assert takeover(rcin, 0.0, 1.0) == (0.2, False)


def test_takeover_never():
    assert takeover([(0.0, AI), (1.0, AI)], 0.0, 2.0) == (None, False)


def test_switch_edge_needs_high_first():
    assert switch_edge_s([(0.0, 0), (0.1, 1000), (0.2, 2000), (0.3, 2000), (0.4, 1000)]) == 0.4
    assert switch_edge_s([(0.0, 1000), (0.1, 1000)]) is None
