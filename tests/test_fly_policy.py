"""Policy timing summary (sim/tools/fly_policy.py)."""

from fly_policy import percentile, timing_summary


def test_percentile_nearest_rank():
    values = list(range(1, 101))
    assert percentile(values, 50) == 50
    assert percentile(values, 99) == 99
    assert percentile(values, 100) == 100
    assert percentile([7.0], 99) == 7.0


def test_timing_summary_rate_and_rolls():
    # two rolls at 20 Hz, 2 s apart: the gap between rolls is not a step interval
    starts = [i * 0.05 for i in range(10)] + [10 + i * 0.05 for i in range(10)]
    compute = [0.001] * 19 + [0.060]
    text = timing_summary(starts, compute)
    assert "20.0 Hz mean" in text
    assert "max 60.00 ms" in text
    assert "95.0% under 50 ms" in text


def test_timing_summary_too_few_steps():
    assert "fewer than 2" in timing_summary([0.0], [0.001])
