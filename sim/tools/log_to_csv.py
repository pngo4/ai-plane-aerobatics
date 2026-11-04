#!/usr/bin/env python3
r"""Convert labeled DataFlash attempts to causal state/action training rows.

    ./aero data flight.BIN --attempts attempts.csv --actions rcin \
      --channels 1,2,4,3 --pwm-min 1000,1000,1000,1000 \
      --pwm-trim 1500,1500,1500,1500 --pwm-max 2000,2000,2000,2000 \
      --out data/processed/flight.csv

The authoritative schemas and units are in data/README.md. No vehicle is opened.
"""

import argparse
from bisect import bisect_right
from collections import Counter
from dataclasses import dataclass
import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any, Iterable

from log_io import iter_log_messages

AXES = ("aileron", "elevator", "rudder", "throttle")
FIELDS = ("attempt_id", "maneuver", "split", "t_s", "mode_num",
          "roll_rad", "pitch_rad", "yaw_rad", "roll_rate_rad_s",
          "pitch_rate_rad_s", "yaw_rate_rad_s", "airspeed_m_s", "alt_rel_home_m",
          *(f"{axis}_pwm" for axis in AXES), *AXES, "state_age_s", "action_age_s")


@dataclass(frozen=True)
class Attempt:
    attempt_id: str
    maneuver: str
    start_s: float
    end_s: float
    status: str
    split: str


@dataclass(frozen=True)
class Calibration:
    channels: tuple[int, ...]
    minimum: tuple[float, ...]
    trim: tuple[float, ...]
    maximum: tuple[float, ...]
    reverse: tuple[str, ...] = ()

    def validate(self) -> None:
        """Reject ambiguous channel maps and invalid calibration."""
        if len(self.channels) != 4 or len(set(self.channels)) != 4 or any(
                channel < 1 or channel > 16 for channel in self.channels):
            raise ValueError("channels must be four distinct integers from 1 to 16")
        if any(len(values) != 4 for values in (self.minimum, self.trim, self.maximum)):
            raise ValueError("PWM min/trim/max each need four values")
        for axis, lo, mid, hi in zip(AXES, self.minimum, self.trim, self.maximum):
            interior_trim = lo < mid < hi if axis != "throttle" else lo <= mid <= hi
            if not all(math.isfinite(x) for x in (lo, mid, hi)) or not 0 < lo < hi or not interior_trim:
                raise ValueError("PWM calibration must be finite with 0 < min < max; "
                                 "surface trim must be interior and throttle trim may equal an endpoint")
        if len(set(self.reverse)) != len(self.reverse) or not set(self.reverse) <= set(AXES):
            raise ValueError(f"reverse axes must be unique names from {AXES}")


def read_attempts(path: Path) -> list[Attempt]:
    """Read and validate explicit, non-overlapping attempt labels."""
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        required = {"attempt_id", "maneuver", "start_s", "end_s", "status", "split"}
        if not required <= set(reader.fieldnames or ()):
            raise ValueError(f"attempt labels require columns: {', '.join(sorted(required))}")
        attempts = []
        for line, row in enumerate(reader, 2):
            try:
                attempt = Attempt(*(row[key].strip() for key in ("attempt_id", "maneuver")),
                                  float(row["start_s"]), float(row["end_s"]),
                                  row["status"].strip(), row["split"].strip())
            except (ValueError, AttributeError, TypeError) as error:
                raise ValueError(f"Invalid attempt label on line {line}") from error
            if not attempt.attempt_id or not attempt.maneuver or not (
                    math.isfinite(attempt.start_s) and math.isfinite(attempt.end_s)
                    and 0 <= attempt.start_s < attempt.end_s):
                raise ValueError(f"Invalid attempt identity or time range on line {line}")
            if attempt.status not in {"accepted", "rejected"} or attempt.split not in {
                    "train", "validation", "test"}:
                raise ValueError(f"Invalid status or split on line {line}")
            attempts.append(attempt)
    if len({a.attempt_id for a in attempts}) != len(attempts):
        raise ValueError("Attempt IDs must be unique within the flight")
    attempts.sort(key=lambda a: a.start_s)
    if any(a.end_s > b.start_s for a, b in zip(attempts, attempts[1:])):
        raise ValueError("Attempt windows must not overlap")
    if not any(a.status == "accepted" for a in attempts):
        raise ValueError("No accepted attempts in labels")
    return attempts


def collect_topics(messages: Iterable[Any], action_source: str,
                   calibration: Calibration) -> dict[str, list[tuple[float, tuple[float, ...]]]]:
    """Decode first-instance DataFlash records without interpolation or defaults."""
    if action_source not in {"rcin", "rcou"}:
        raise ValueError("Action source must be rcin or rcou")
    calibration.validate()
    actions = action_source.upper()
    topics: dict[str, list[tuple[float, tuple[float, ...]]]] = {
        key: [] for key in ("ATT", "IMU", "ARSP", "POS", "MODE", actions)}
    fields = {"ATT": ("Roll", "Pitch", "Yaw"), "IMU": ("GyrX", "GyrY", "GyrZ"),
              "ARSP": ("Airspeed",), "POS": ("RelHomeAlt",), "MODE": ("ModeNum",),
              actions: tuple(f"C{channel}" for channel in calibration.channels)}
    for message in messages:
        kind = message.get_type()
        if kind not in topics or (kind in {"IMU", "ARSP"} and getattr(message, "I", 0) != 0):
            continue
        try:
            t_s = float(message.TimeUS) * 1e-6
            values = tuple(float(getattr(message, field)) for field in fields[kind])
        except (AttributeError, TypeError, ValueError) as error:
            raise ValueError(f"{kind} record lacks required numeric fields {fields[kind]}") from error
        if not math.isfinite(t_s) or t_s < 0:
            raise ValueError(f"{kind}: invalid TimeUS")
        if topics[kind] and t_s < topics[kind][-1][0]:
            raise ValueError(f"{kind}: timestamp went backwards; separate flights/boots first")
        if kind == "ATT":
            values = tuple(math.radians(value) for value in values)
        topics[kind].append((t_s, values))
    missing = [kind for kind, records in topics.items() if not records]
    if missing:
        raise ValueError(f"Log is missing required topics: {', '.join(missing)}")
    return topics


def normalize_actions(pwm: tuple[float, ...], calibration: Calibration) -> tuple[float, ...]:
    """Normalize calibrated actions, rejecting rather than clipping invalid PWM."""
    output = []
    for axis, value, lo, mid, hi in zip(AXES, pwm, calibration.minimum,
                                        calibration.trim, calibration.maximum):
        if not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError("invalid_pwm")
        if axis == "throttle":
            normalized = (value - lo) / (hi - lo)
            if axis in calibration.reverse:
                normalized = 1 - normalized
        else:
            normalized = (value - mid) / (hi - mid if value >= mid else mid - lo)
            if axis in calibration.reverse:
                normalized = -normalized
        output.append(normalized)
    return tuple(output)


def build_rows(topics: dict[str, list[tuple[float, tuple[float, ...]]]],
               attempts: list[Attempt], calibration: Calibration, action_source: str,
               rate_hz: float = 20, max_age_s: float = 0.25) -> tuple[list[dict], list[dict]]:
    """Causally pair observed states/actions within whole labeled attempts."""
    calibration.validate()
    if not all(math.isfinite(x) and x > 0 for x in (rate_hz, max_age_s)):
        raise ValueError("rate-hz and max-age-s must be finite and positive")
    action_topic = action_source.upper()
    times = {kind: [record[0] for record in records] for kind, records in topics.items()}
    rows, reports = [], []
    for attempt in attempts:
        report = {"attempt_id": attempt.attempt_id, "status": attempt.status,
                  "split": attempt.split, "kept": 0, "dropped": {}}
        reports.append(report)
        if attempt.status != "accepted":
            continue
        if attempt.start_s < times["ATT"][0] or attempt.end_s > times["ATT"][-1]:
            raise ValueError(f"{attempt.attempt_id}: accepted window outside attitude recording")
        rejected: Counter[str] = Counter()
        last_t_s = -math.inf
        for t_s, attitude in topics["ATT"]:
            if not attempt.start_s <= t_s < attempt.end_s or t_s - last_t_s < 1 / rate_hz - 1e-9:
                continue
            last_t_s = t_s
            held, ages = {}, {}
            reason = None
            for kind in ("IMU", "ARSP", "POS", "MODE", action_topic):
                index = bisect_right(times[kind], t_s) - 1
                if index < 0:
                    reason = f"missing_{kind}"
                    break
                sample_t_s, values = topics[kind][index]
                held[kind], ages[kind] = values, t_s - sample_t_s
                if kind != "MODE" and ages[kind] > max_age_s + 1e-9:
                    reason = f"stale_{kind}"
                    break
            if reason is None and not all(math.isfinite(value) for value in (
                    *attitude, *(value for values in held.values() for value in values))):
                reason = "non_finite"
            if reason is None and (held["ARSP"][0] < 0 or not held["MODE"][0].is_integer()):
                reason = "invalid_state"
            if reason is None:
                try:
                    normalized = normalize_actions(held[action_topic], calibration)
                except ValueError:
                    reason = "invalid_pwm"
            if reason:
                rejected[reason] += 1
                continue
            values = (attempt.attempt_id, attempt.maneuver, attempt.split, t_s,
                      int(held["MODE"][0]), *attitude, *held["IMU"], *held["ARSP"],
                      *held["POS"], *held[action_topic], *normalized,
                      max(ages[key] for key in ("IMU", "ARSP", "POS")), ages[action_topic])
            rows.append(dict(zip(FIELDS, values)))
            report["kept"] += 1
        report["dropped"] = dict(rejected)
        if report["kept"] == 0:
            raise ValueError(f"{attempt.attempt_id}: no usable samples; rejection counts: {dict(rejected)}")
    if not rows:
        raise ValueError("No usable accepted samples")
    return rows, reports


def file_sha256(path: Path) -> str:
    """Hash source bytes for reproducibility without embedding machine paths."""
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def validate_output(path: Path) -> None:
    """Allow generated data outside the repo or under data/processed only."""
    repo = Path(__file__).resolve().parents[2]
    target = path.resolve()
    if target.is_relative_to(repo) and not target.is_relative_to(repo / "data" / "processed"):
        raise ValueError("Inside the repository, output must be under gitignored data/processed/")
    if target.suffix.lower() != ".csv":
        raise ValueError("Output must have a .csv extension")
    if path.exists() or path.with_suffix(".metadata.json").exists():
        raise ValueError("Output CSV or metadata already exists; choose a new output name")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path)
    parser.add_argument("--attempts", required=True, type=Path)
    parser.add_argument("--actions", required=True, choices=("rcin", "rcou"))
    parser.add_argument("--channels", required=True, help="aileron,elevator,rudder,throttle channel IDs")
    for name in ("min", "trim", "max"):
        parser.add_argument(f"--pwm-{name}", required=True, help="four comma-separated PWM values")
    parser.add_argument("--reverse", default="", help="comma-separated axis names to reverse")
    parser.add_argument("--rate-hz", type=float, default=20)
    parser.add_argument("--max-age-s", type=float, default=0.25)
    parser.add_argument("--out", type=Path, required=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    try:
        if args.log.suffix.lower() not in {".bin", ".log"}:
            raise ValueError("Training conversion currently supports DataFlash .BIN/.log only")
        validate_output(args.out)
        if not all(math.isfinite(x) and x > 0 for x in (args.rate_hz, args.max_age_s)):
            raise ValueError("rate-hz and max-age-s must be finite and positive")
        calibration = Calibration(tuple(int(x) for x in args.channels.split(",")),
                                  *(tuple(float(x) for x in value.split(",")) for value in
                                    (args.pwm_min, args.pwm_trim, args.pwm_max)),
                                  tuple(args.reverse.split(",")) if args.reverse else ())
        calibration.validate()
        attempts = read_attempts(args.attempts)
        topics = collect_topics(iter_log_messages(args.log, ("ATT", "IMU", "ARSP", "POS", "MODE",
                                                            args.actions.upper())), args.actions, calibration)
        rows, reports = build_rows(topics, attempts, calibration, args.actions,
                                   args.rate_hz, args.max_age_s)
        metadata = {"schema_version": 1, "source_name": args.log.name,
                    "source_sha256": file_sha256(args.log),
                    "labels_name": args.attempts.name, "labels_sha256": file_sha256(args.attempts),
                    "timebase": "TimeUS / 1e6 (boot seconds)",
                    "first_attitude_boot_s": topics["ATT"][0][0],
                    "viewer_origin_boot_s": min(topics["ATT"][0][0], topics["POS"][0][0]),
                    "labels": [vars(attempt) for attempt in attempts],
                    "action_source": args.actions,
                    "calibration": vars(calibration), "rate_hz": args.rate_hz,
                    "max_age_s": args.max_age_s, "row_count": len(rows), "attempts": reports}
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        metadata_path = args.out.with_suffix(".metadata.json")
        with metadata_path.open("x", encoding="utf-8") as handle:
            json.dump(metadata, handle, indent=2, allow_nan=False)
            handle.write("\n")
        print(f"Wrote {args.out} ({len(rows)} samples) and {metadata_path}")
        for report in reports:
            print(f"  {report['attempt_id']}: {report['status']}, kept={report['kept']}, dropped={report['dropped']}")
    except (ValueError, OSError, ImportError) as error:
        raise SystemExit(f"Training conversion failed: {error}") from error


if __name__ == "__main__":
    main()
