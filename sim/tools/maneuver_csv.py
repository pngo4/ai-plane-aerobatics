"""Export DataFlash logs with Python bank markers or the existing Lua tricks.

    ./aero csv flight.BIN
"""

import argparse
from pathlib import Path
import sys

from log_io import iter_log_messages
import log_to_csv as csv

BANK_START = b"Aero bank-left start"
BANK_FINISH = b"Aero bank-left finish"
BANK_ABORT = b"Aero bank-left abort"
ACRO_MODE = 4
RTL_MODE = 11
START_MESSAGE, FINISH_MESSAGE, ABORT_MESSAGE = (
    "GCS:" + marker.decode() for marker in (BANK_START, BANK_FINISH, BANK_ABORT)
)


def bank_tricks(log: csv.Log) -> list[csv.Trick]:
    """Find completed bank windows delimited by Python's DataFlash markers."""
    start_s = None
    tricks = []
    for t_s, message in log.texts:
        if message == START_MESSAGE:
            start_s = t_s
        elif message == ABORT_MESSAGE:
            start_s = None
        elif message == FINISH_MESSAGE and start_s is not None:
            mode = next((mode for mode_time, mode in reversed(log.modes) if mode_time <= start_s), None)
            next_mode = next(((mode_time, mode) for mode_time, mode in log.modes
                              if start_s < mode_time <= t_s and mode != ACRO_MODE), None)
            if mode == ACRO_MODE and next_mode is not None and next_mode[1] == RTL_MODE:
                tricks.append(csv.Trick("Bank Left", start_s, next_mode[0], "finished"))
            start_s = None
    return tricks


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="DataFlash log (.BIN)")
    parser.add_argument("--pad-s", type=float, default=csv.PAD_S,
                        help=f"flight kept before and after each maneuver (default {csv.PAD_S})")
    parser.add_argument("--out-dir", type=Path,
                        help="default: data/processed/<log name>/ (gitignored)")
    args = parser.parse_args()
    try:
        if args.log.suffix.lower() not in {".bin", ".log"}:
            raise ValueError("expected a DataFlash .BIN or .log file")
        log = csv.collect(iter_log_messages(args.log, ("MSG", "MODE", *csv.TOPICS)))
        tricks = sorted([*csv.find_tricks(log.texts), *bank_tricks(log)],
                        key=lambda trick: trick.start_s)
        kept = []
        for trick, span in zip(tricks, csv.windows(tricks, log.modes, args.pad_s)):
            if trick.status != "finished":
                print(f"Skipping {trick.status} {trick.name} at {trick.start_s:.1f} s")
                continue
            try:
                kept.append((trick, span, csv.build_rows(log.series, trick, span)))
            except ValueError as error:
                print(f"Skipping {error}")
        if not kept:
            raise ValueError("no usable completed maneuvers in the log")
        out_dir = args.out_dir or csv.REPO / "data" / "processed" / args.log.stem
        out_dir.mkdir(parents=True, exist_ok=True)
        for filename, (trick, (lo_s, hi_s), rows) in zip(
                csv.file_names([trick for trick, _, _ in kept]), kept):
            csv.write_csv(out_dir / filename, rows)
            print(f"{out_dir / filename}: {trick.name} at {trick.start_s:.1f} s, "
                  f"padded {trick.start_s - lo_s:.1f} s before, {hi_s - trick.end_s:.1f} s after, "
                  f"{len(rows)} rows")
    except (ValueError, OSError) as error:
        sys.exit(f"{args.log}: {error}")


if __name__ == "__main__":
    main()
