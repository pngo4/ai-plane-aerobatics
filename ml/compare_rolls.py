#!/usr/bin/env python3
"""Compare two `./aero dataset` runs flown from the same conditions, e.g. Lua vs the policy.

Pairs rolls by number (same --seed, --rolls and --nominal give the same
conditions) and prints, per run: how many rolls were clean and why the others
were not, then altitude loss, duration and exit bank over the rolls both runs
flew clean. Columns: data/README.md.

    python3 ml/compare_rolls.py data/processed/roll_dataset_test data/processed/policy_eval
"""

from __future__ import annotations

import argparse
from collections import Counter
import csv
from pathlib import Path
import statistics
import sys

METRICS = (("alt_loss_m", "altitude lost, m"), ("duration_s", "roll duration, s"),
           ("exit_bank_deg", "|exit bank|, deg"))
CONDITIONS = ("airspeed_set_m_s", "alt_set_m", "wind_spd_m_s", "wind_dir_deg", "turbulence",
              "servo_speed_s", "bank_set_deg", "pitch_set_deg")


def read_manifest(folder: Path) -> dict[int, dict[str, str]]:
    path = folder / "manifest.csv"
    if not path.is_file():
        sys.exit(f"{path} not found")
    with path.open(newline="") as f:
        return {int(r["roll"]): r for r in csv.DictReader(f)}


def same_conditions(a: dict[str, str], b: dict[str, str]) -> bool:
    return all(abs(float(a[k]) - float(b[k])) < 1e-6 for k in CONDITIONS)


def summary(values: list[float]) -> str:
    if not values:
        return "-"
    return (f"median {statistics.median(values):5.1f}  mean {statistics.fmean(values):5.1f}  "
            f"max {max(values):5.1f}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("a", type=Path, help="first run (e.g. Lua test set)")
    p.add_argument("b", type=Path, help="second run (e.g. policy on the same seed)")
    args = p.parse_args()
    names = (args.a.name, args.b.name) if args.a.name != args.b.name else (str(args.a), str(args.b))
    runs = {names[0]: read_manifest(args.a), names[1]: read_manifest(args.b)}
    (name_a, ma), (name_b, mb) = runs.items()
    common = sorted(set(ma) & set(mb))
    differ = [r for r in common if not same_conditions(ma[r], mb[r])]
    if differ:
        sys.exit(f"Rolls {differ[:5]} have different conditions: not the same seed/rolls/nominal?")
    print(f"{len(common)} rolls flown from the same conditions\n")
    for name, m in runs.items():
        status = Counter(m[r]["status"] for r in common)
        others = ", ".join(f"{n} {s}" for s, n in status.most_common() if s != "clean")
        print(f"{name}: {status['clean']}/{len(common)} clean" + (f" ({others})" if others else ""))
    both = [r for r in common if ma[r]["status"] == mb[r]["status"] == "clean"]
    print(f"\nOver the {len(both)} rolls clean in both:")
    for key, label in METRICS:
        print(f"  {label}")
        for name, m in runs.items():
            values = [abs(float(m[r][key])) if key == "exit_bank_deg" else float(m[r][key])
                      for r in both]
            print(f"    {name:28s} {summary(values)}")


if __name__ == "__main__":
    main()
