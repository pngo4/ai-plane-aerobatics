#!/usr/bin/env python3
"""Check that a dataflash log (.BIN) has the messages the training data needs.

Prints the count, mean rate and largest gap of the types it checks. Fails (exit 1) if
ATT, RCIN or RCOU are slower than --min-rate-hz or have a gap over --max-gap-s,
or if POS, CTUN, ARSP, BARO or MODE are missing.

    python3 sim/tools/log_check.py ~/ardupilot/ArduPlane/logs/00000012.BIN
    ./aero logcheck                  # newest SITL log
"""

import argparse
import os
import sys
from dataclasses import dataclass
from typing import Mapping, Sequence

RATE_TYPES = ("ATT", "RCIN", "RCOU")
PRESENT_TYPES = ("POS", "CTUN", "ARSP", "BARO", "MODE")


@dataclass(frozen=True)
class TypeStats:
    name: str
    count: int
    rate_hz: float
    max_gap_s: float


def type_stats(name: str, t_s: Sequence[float]) -> TypeStats:
    """Count, mean rate and largest gap for one message type's timestamps (s, ascending)."""
    if not t_s:
        raise ValueError(f"{name}: no timestamps")
    duration_s = t_s[-1] - t_s[0]
    if len(t_s) < 2 or duration_s <= 0:
        return TypeStats(name, len(t_s), 0.0, 0.0)
    max_gap_s = max(b - a for a, b in zip(t_s, t_s[1:]))
    return TypeStats(name, len(t_s), (len(t_s) - 1) / duration_s, max_gap_s)


def check(stats: Mapping[str, TypeStats], min_rate_hz: float, max_gap_s: float) -> list[str]:
    """Failure messages for the required types; empty list means the log passes."""
    failures = []
    for name in RATE_TYPES:
        s = stats.get(name)
        if s is None:
            failures.append(f"{name} missing")
            continue
        if s.rate_hz < min_rate_hz:
            failures.append(f"{name} at {s.rate_hz:.1f} Hz, need {min_rate_hz:.0f} Hz or more")
        if s.max_gap_s > max_gap_s:
            failures.append(f"{name} has a {s.max_gap_s * 1000:.0f} ms gap, "
                            f"limit {max_gap_s * 1000:.0f} ms")
    failures += [f"{name} missing" for name in PRESENT_TYPES if name not in stats]
    return failures


def read_times(path: str) -> dict[str, list[float]]:
    """Timestamps (s) per message type."""
    from pymavlink import mavutil   # imported here so the tests run without it

    mlog = mavutil.mavlink_connection(path, robust_parsing=True)
    times: dict[str, list[float]] = {}
    while (m := mlog.recv_msg()) is not None:
        time_us = getattr(m, "TimeUS", None)
        if time_us is not None:   # FMT, UNIT, MULT and other headers have no timestamp
            times.setdefault(m.get_type(), []).append(time_us * 1e-6)
    if not times:
        sys.exit(f"{path}: no timestamped messages. Is it a dataflash .BIN log?")
    return times


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", help="dataflash log (.BIN)")
    p.add_argument("--min-rate-hz", type=float, default=20.0, help="default 20")
    p.add_argument("--max-gap-s", type=float, default=0.2, help="default 0.2")
    args = p.parse_args()
    if not os.path.isfile(args.log):
        sys.exit(f"No such log: {args.log}")

    stats = {name: type_stats(name, t) for name, t in read_times(args.log).items()}
    print(f"{'type':<6} {'count':>8} {'rate Hz':>8} {'max gap ms':>11}")
    for s in (stats[n] for n in RATE_TYPES + PRESENT_TYPES if n in stats):
        print(f"{s.name:<6} {s.count:>8} {s.rate_hz:>8.1f} {s.max_gap_s * 1000:>11.0f}")
    failures = check(stats, args.min_rate_hz, args.max_gap_s)
    if failures:
        sys.exit("\nFAIL\n  " + "\n  ".join(failures))
    print("\nPASS")


if __name__ == "__main__":
    main()
