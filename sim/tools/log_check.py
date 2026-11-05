#!/usr/bin/env python3
"""Check that a dataflash log (.BIN) has what the demonstration dataset needs.

Lists every message type in the log with its count, mean rate and largest gap
between samples, then checks the types the dataset is built from:

  * ATT, RCIN, RCOU (attitude, stick inputs, servo outputs) at the control rate
    or faster, with no gap longer than --max-gap-s
  * POS, CTUN, ARSP, BARO, MODE present

Also prints the min/max of RCIN channels 1-4 and 9, to confirm the sticks and
the trick switch reached the autopilot. Exits 1 if any check fails.

    python3 sim/tools/log_check.py ~/ardupilot/ArduPlane/logs/00000012.BIN
    python3 sim/tools/log_check.py LOG.BIN --min-rate-hz 25 --max-gap-s 0.1
    ./aero logcheck                  # newest SITL log
"""

import argparse
import os
import sys
from dataclasses import dataclass
from typing import Mapping, Sequence

RATE_TYPES = ("ATT", "RCIN", "RCOU")
PRESENT_TYPES = ("POS", "CTUN", "ARSP", "BARO", "MODE")
RCIN_CHANNELS = ("C1", "C2", "C3", "C4", "C9")   # roll, pitch, throttle, yaw, trick switch
CONTROL_RATE_HZ = 20.0                           # policy loop rate (Proposal Update #2, A1)
MAX_GAP_S = 0.2                                  # longest allowed command gap (A1)


@dataclass(frozen=True)
class TypeStats:
    name: str
    count: int
    duration_s: float
    rate_hz: float
    max_gap_s: float


# ---------------------------------------------------------------- pure logic

def type_stats(name: str, t_s: Sequence[float]) -> TypeStats:
    """Count, mean rate and largest gap for one message type's timestamps (s, ascending)."""
    if not t_s:
        raise ValueError(f"{name}: no timestamps")
    count = len(t_s)
    duration_s = t_s[-1] - t_s[0]
    if count < 2 or duration_s <= 0:
        return TypeStats(name, count, 0.0, 0.0, 0.0)
    max_gap_s = max(b - a for a, b in zip(t_s, t_s[1:]))
    return TypeStats(name, count, duration_s, (count - 1) / duration_s, max_gap_s)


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


def channel_ranges(values: Mapping[str, Sequence[int]]) -> dict[str, tuple[int, int]]:
    """(min, max) PWM in us for each RCIN channel that has samples."""
    return {ch: (min(v), max(v)) for ch, v in values.items() if v}


# ---------------------------------------------------------------- log reading

def read_log(path: str) -> tuple[dict[str, list[float]], dict[str, list[int]]]:
    """Timestamps (s) per message type, and RCIN PWM values (us) per channel."""
    from pymavlink import mavutil   # imported here so the pure logic tests run without it

    mlog = mavutil.mavlink_connection(path, robust_parsing=True)
    times: dict[str, list[float]] = {}
    rcin: dict[str, list[int]] = {ch: [] for ch in RCIN_CHANNELS}
    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        time_us = getattr(m, "TimeUS", None)
        if time_us is None:
            continue   # FMT, UNIT, MULT and other headers have no timestamp
        name = m.get_type()
        times.setdefault(name, []).append(time_us * 1e-6)
        if name == "RCIN":
            for ch in RCIN_CHANNELS:
                rcin[ch].append(getattr(m, ch))
    if not times:
        sys.exit(f"{path}: no timestamped messages. Is it a dataflash .BIN log?")
    return times, rcin


# ---------------------------------------------------------------- output

def print_report(stats: Mapping[str, TypeStats], ranges: Mapping[str, tuple[int, int]]) -> None:
    print(f"{'type':<6} {'count':>8} {'rate Hz':>8} {'max gap ms':>11}")
    for s in sorted(stats.values(), key=lambda s: s.name):
        print(f"{s.name:<6} {s.count:>8} {s.rate_hz:>8.1f} {s.max_gap_s * 1000:>11.0f}")
    if ranges:
        print("\nRCIN range (us): " + ", ".join(f"{ch} {lo}-{hi}" for ch, (lo, hi) in ranges.items()))


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", help="dataflash log (.BIN)")
    p.add_argument("--min-rate-hz", type=float, default=CONTROL_RATE_HZ,
                   help=f"minimum rate for {', '.join(RATE_TYPES)} (default {CONTROL_RATE_HZ:.0f})")
    p.add_argument("--max-gap-s", type=float, default=MAX_GAP_S,
                   help=f"largest allowed gap for those types, s (default {MAX_GAP_S})")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    if not os.path.isfile(args.log):
        sys.exit(f"No such log: {args.log}")
    times, rcin = read_log(args.log)
    stats = {name: type_stats(name, t) for name, t in times.items()}
    print_report(stats, channel_ranges(rcin))
    failures = check(stats, args.min_rate_hz, args.max_gap_s)
    if failures:
        print("\nFAIL\n  " + "\n  ".join(failures))
        sys.exit(1)
    print("\nPASS")


if __name__ == "__main__":
    main()
