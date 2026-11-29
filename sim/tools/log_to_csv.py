#!/usr/bin/env python3
"""Split a DataFlash log into one training CSV per Lua trick.

A trick runs from the Lua script's "Trick N started (Name)" message to its
"Finishing Name!" message (trick column 1). Each CSV adds up to --pad-s of
flight before and after (trick column 0), so the entry and the complete
recovery are included. Padding stops at a flight-mode change or a neighbouring
trick. Aborted or unfinished tricks (including the script's own "... aborting"
messages, which it follows with "Finishing"), and tricks with a sample gap over
0.25 s, are skipped. Each row is one ATT sample with the latest IMU, ARSP, POS,
RCIN and RCOU at or before it, and the Lua script's latest command (AEXP, added
by ./aero setup) on trick rows. Files are named after
the trick, numbered per log: axial_roll_01.csv, ... Columns: data/README.md.

    ./aero csv                                  # newest SITL log
    python3 sim/tools/log_to_csv.py 00000002.BIN --pad-s 3 --out-dir data/processed/flight2
"""

import argparse
from bisect import bisect_right
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import re
from typing import Any, Iterable

from log_io import iter_log_messages

REPO = Path(__file__).resolve().parents[2]
CHANNELS = (1, 2, 3, 4)
FIELDS = ("maneuver", "t_s", "trick",
          "roll_rad", "pitch_rad", "yaw_rad",
          "roll_rate_rad_s", "pitch_rate_rad_s", "yaw_rate_rad_s",
          "airspeed_m_s", "alt_rel_home_m",
          *(f"rcin{c}_us" for c in CHANNELS), *(f"rcou{c}_us" for c in CHANNELS),
          "roll_rate_cmd_rad_s", "pitch_rate_cmd_rad_s", "yaw_rate_cmd_rad_s",
          "throttle_cmd_pct",
          "roll_rate_cmd_lp_rad_s", "pitch_rate_cmd_lp_rad_s", "yaw_rate_cmd_lp_rad_s",
          "throttle_cmd_lp_pct")
# DataFlash type -> fields read from it, in column order
TOPICS = {"ATT": ("Roll", "Pitch", "Yaw"),
          "IMU": ("GyrX", "GyrY", "GyrZ"),
          "ARSP": ("Airspeed",),
          "POS": ("RelHomeAlt",),
          "RCIN": tuple(f"C{c}" for c in CHANNELS),
          "RCOU": tuple(f"C{c}" for c in CHANNELS),
          "AEXP": ("Thr", "R", "P", "Y")}   # Lua command: throttle %, body rates deg/s
HELD = ("IMU", "ARSP", "POS", "RCIN", "RCOU")   # sampled at each ATT time
# The script's roll command zig-zags ~130 deg/s from one ~30 ms loop to the next, faster
# than the plane can follow; the *_lp labels are its command through this low-pass
LP_CUTOFF_HZ = 5.0
MAX_AGE_S = 0.25
PAD_S = 2.0

START = re.compile(r"Trick \d+ started \((.+)\)")
FINISH = re.compile(r"Finishing (.+)!")
ABORT = "Trick aborted"
GCS_PREFIX = re.compile(r"^(GCS:|SRC=\d+/\d+:)")   # ArduPlane's prefixes on a logged GCS STATUSTEXT
SCRIPT_ABORT = "aborting"   # e.g. "Too low altitude, aborting"; the script then says "Finishing"

Series = tuple[list[float], list[tuple[float, ...]]]   # (t_s, values)


@dataclass(frozen=True)
class Trick:
    name: str        # as logged by Lua, e.g. "Axial Roll"
    start_s: float
    end_s: float     # math.inf if the log ends before the trick does
    status: str      # "finished", "aborted" or "unfinished"


@dataclass(frozen=True)
class Log:
    series: dict[str, Series]
    texts: list[tuple[float, str]]    # MSG (t_s, text)
    modes: list[tuple[float, int]]    # MODE (t_s, ModeNum)


def find_tricks(texts: Iterable[tuple[float, str]]) -> list[Trick]:
    """Trick windows from the Lua script's (t_s, MSG text) pairs."""
    tricks, name, start_s, script_abort = [], None, 0.0, False
    for t_s, text in texts:
        text = GCS_PREFIX.sub("", text)    # fly_policy.py's messages arrive from the GCS
        if m := START.fullmatch(text):
            if name is not None:
                tricks.append(Trick(name, start_s, t_s, "unfinished"))
            name, start_s, script_abort = m.group(1), t_s, False
        elif name is not None and SCRIPT_ABORT in text.lower():
            script_abort = True
        elif name is not None and (FINISH.fullmatch(text) or text == ABORT):
            aborted = text == ABORT or script_abort
            tricks.append(Trick(name, start_s, t_s, "aborted" if aborted else "finished"))
            name = None
    if name is not None:
        tricks.append(Trick(name, start_s, math.inf, "unfinished"))
    return tricks


def mode_span(modes: list[tuple[float, int]], t_s: float) -> tuple[float, float]:
    """(entered_s, left_s) of the flight mode active at t_s; left_s is inf if never left."""
    i = bisect_right([m[0] for m in modes], t_s) - 1
    if i < 0:
        raise ValueError(f"no MODE message before {t_s:.3f} s")
    mode = modes[i][1]
    j = i
    while j > 0 and modes[j - 1][1] == mode:
        j -= 1
    k = i + 1
    while k < len(modes) and modes[k][1] == mode:
        k += 1
    return modes[j][0], modes[k][0] if k < len(modes) else math.inf


def windows(tricks: list[Trick], modes: list[tuple[float, int]],
            pad_s: float) -> list[tuple[float, float]]:
    """Padded [start, end) per trick, clipped to its flight mode and its neighbours."""
    if not math.isfinite(pad_s) or pad_s < 0:
        raise ValueError("pad-s must be a finite number >= 0")
    spans = []
    for i, trick in enumerate(tricks):
        entered_s, left_s = mode_span(modes, trick.start_s)
        prev_end_s = tricks[i - 1].end_s if i > 0 else -math.inf
        next_start_s = tricks[i + 1].start_s if i + 1 < len(tricks) else math.inf
        spans.append((max(trick.start_s - pad_s, entered_s, prev_end_s),
                      min(trick.end_s + pad_s, left_s, next_start_s)))
    return spans


def slug(name: str) -> str:
    """'Axial Roll' -> 'axial_roll'."""
    s = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
    if not s:
        raise ValueError(f"trick name {name!r} has no letters or digits")
    return s


def collect(messages: Iterable[Any], optional: tuple[str, ...] = ()) -> Log:
    """Per-topic time series (first IMU/ARSP instance), MSG texts and MODE changes.

    Raises if a topic not in optional has no messages (AEXP is optional for policy
    flights, where the Lua script does not command).
    """
    series: dict[str, Series] = {kind: ([], []) for kind in TOPICS}
    texts, modes = [], []
    for m in messages:
        kind = m.get_type()
        t_s = m.TimeUS * 1e-6
        if kind == "MSG":
            texts.append((t_s, m.Message))
            continue
        if kind == "MODE":
            modes.append((t_s, int(m.ModeNum)))
            continue
        if kind not in TOPICS or getattr(m, "I", 0) != 0:
            continue
        times, values = series[kind]
        if times and t_s < times[-1]:
            raise ValueError(f"{kind}: time went backwards at {t_s:.3f} s; one boot per log")
        times.append(t_s)
        values.append(tuple(getattr(m, f) for f in TOPICS[kind]))   # PWM stays int
    missing = [kind for kind, (times, _) in series.items() if not times and kind not in optional]
    if not modes:
        missing.append("MODE")
    if missing:
        hint = " (AEXP: run ./aero setup to patch the Lua script)" if "AEXP" in missing else ""
        raise ValueError(f"log has no {', '.join(missing)} messages{hint}")
    return Log(series, texts, modes)


def low_pass(times: list[float], values: list[tuple], cutoff_hz: float) -> list[tuple]:
    """First-order low-pass of each column, starting at the first sample (uneven steps allowed)."""
    if cutoff_hz <= 0:
        raise ValueError("cutoff must be > 0 Hz")
    tau_s = 1.0 / (2.0 * math.pi * cutoff_hz)
    out: list[tuple] = []
    for i, (t_s, v) in enumerate(zip(times, values)):
        if i == 0:
            out.append(tuple(v))
            continue
        alpha = (t_s - times[i - 1]) / (t_s - times[i - 1] + tau_s)
        out.append(tuple(y + alpha * (x - y) for x, y in zip(v, out[-1])))
    return out


def trick_commands(series: dict[str, Series], trick: Trick, cutoff_hz: float) -> Series:
    """The trick's AEXP samples through low_pass, starting fresh at the trick start."""
    times, values = series["AEXP"]
    inside = [(t, v) for t, v in zip(times, values) if trick.start_s <= t < trick.end_s]
    t_in = [t for t, _ in inside]
    return t_in, low_pass(t_in, [v for _, v in inside], cutoff_hz)


def expert_command(commands: Series, trick: Trick, t_s: float) -> tuple:
    """Latest Lua command at t_s as (roll, pitch, yaw rate rad/s, throttle %).

    commands is the AEXP series (or its low-passed copy). Blank outside the trick
    and before the script's first command in it.
    """
    times, values = commands
    i = bisect_right(times, t_s) - 1
    if not trick.start_s <= t_s < trick.end_s or i < 0 or times[i] < trick.start_s:
        return ("", "", "", "")
    if t_s - times[i] > MAX_AGE_S:
        raise ValueError(f"{trick.name} at {t_s:.3f} s: no AEXP sample "
                         f"in the previous {MAX_AGE_S} s")
    throttle_pct, roll_dps, pitch_dps, yaw_dps = values[i]
    return (math.radians(roll_dps), math.radians(pitch_dps), math.radians(yaw_dps),
            throttle_pct)


def build_rows(series: dict[str, Series], trick: Trick,
               window: tuple[float, float]) -> list[dict]:
    """One row per ATT sample in the window, holding the latest other samples."""
    lo_s, hi_s = window
    smooth = trick_commands(series, trick, LP_CUTOFF_HZ)
    rows = []
    for t_s, (roll, pitch, yaw) in zip(*series["ATT"]):
        if not lo_s <= t_s < hi_s:
            continue
        held = []
        for kind in HELD:
            times, values = series[kind]
            i = bisect_right(times, t_s) - 1
            if i < 0 or t_s - times[i] > MAX_AGE_S:
                raise ValueError(f"{trick.name} at {t_s:.3f} s: no {kind} sample "
                                 f"in the previous {MAX_AGE_S} s")
            held.extend(values[i])
        flag = int(trick.start_s <= t_s < trick.end_s)
        rows.append(dict(zip(FIELDS, (slug(trick.name), t_s, flag,
                                      *(math.radians(a) for a in (roll, pitch, yaw)),
                                      *held, *expert_command(series["AEXP"], trick, t_s),
                                      *expert_command(smooth, trick, t_s)))))
    if not any(row["trick"] for row in rows):
        raise ValueError(f"{trick.name} at {trick.start_s:.3f} s: no ATT samples")
    if not any(row["throttle_cmd_pct"] != "" for row in rows):
        raise ValueError(f"{trick.name} at {trick.start_s:.3f} s: no AEXP command")
    return rows


def file_names(tricks: list[Trick]) -> list[str]:
    """roll_01.csv, roll_02.csv, loop_01.csv, ... numbered per maneuver in log order."""
    counts: dict[str, int] = {}
    names = []
    for trick in tricks:
        s = slug(trick.name)
        counts[s] = counts.get(s, 0) + 1
        names.append(f"{s}_{counts[s]:02d}.csv")
    return names


def write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", type=Path, help="DataFlash log (.BIN)")
    p.add_argument("--pad-s", type=float, default=PAD_S,
                   help=f"flight kept before and after each trick (default {PAD_S})")
    p.add_argument("--out-dir", type=Path,
                   help="default: data/processed/<log name>/ (gitignored)")
    args = p.parse_args()
    out_dir = args.out_dir or REPO / "data" / "processed" / args.log.stem
    try:
        if args.log.suffix.lower() not in {".bin", ".log"}:
            raise ValueError("expected a DataFlash .BIN or .log file")
        log = collect(iter_log_messages(args.log, ("MSG", "MODE", *TOPICS)))
        tricks = find_tricks(log.texts)
        spans = windows(tricks, log.modes, args.pad_s)
        for t in tricks:
            if t.status != "finished":
                print(f"Skipping {t.status} {t.name} at {t.start_s:.1f} s")
        done = [(t, w) for t, w in zip(tricks, spans) if t.status == "finished"]
        if not done:
            raise ValueError("no finished Lua tricks in the log")
        kept = []
        for t, w in done:
            try:
                kept.append((t, w, build_rows(log.series, t, w)))
            except ValueError as error:   # e.g. a sensor gap: drop this trick, keep the rest
                print(f"Skipping {error}")
        if not kept:
            raise ValueError("no usable Lua tricks in the log")
        out_dir.mkdir(parents=True, exist_ok=True)
        names = file_names([t for t, _, _ in kept])
        for name, (trick, (lo_s, hi_s), rows) in zip(names, kept):
            write_csv(out_dir / name, rows)
            print(f"{out_dir / name}: {trick.name} at {trick.start_s:.1f} s, "
                  f"padded {trick.start_s - lo_s:.1f} s before, {hi_s - trick.end_s:.1f} s after, "
                  f"{len(rows)} rows")
    except (ValueError, OSError) as error:
        raise SystemExit(f"{args.log}: {error}") from error


if __name__ == "__main__":
    main()
