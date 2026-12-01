#!/usr/bin/env python3
"""Fly many Lua rolls on the FT 3D from varied conditions and turn them into training CSVs.

Starts its own headless SITL (start_sitl.sh --headless: fresh parameters, no
MAVProxy or FlightGear, eeprom and logs in --raw-dir), takes off, and flies
--rolls axial rolls with fly_roll.py. Before each roll it sets a new entry
airspeed, altitude, wind, turbulence and servo speed, and an FBWA entry bank
and pitch, all drawn from RANGES with --seed; a few rolls are flown at NOMINAL.
Then it stops SITL and converts the log: one CSV per clean roll, plus
manifest.csv (conditions, entry state and checks for every roll) and run.json.
Columns: data/README.md. Conditions and checks: sim/README.md.

    ./aero dataset                                     # 60 rolls, seed 1, 8x speed
    ./aero dataset --seed 2 --policy data/models/roll_bc.npz --out-dir data/processed/policy_eval \
        --raw-dir data/raw/policy_eval                 # same conditions, flown by the policy
    python3 sim/tools/roll_dataset.py --rolls 5 --seed 2 --speedup 4 --overwrite
    python3 sim/tools/roll_dataset.py --convert-only   # CSVs again from the last flight

Ctrl+C sends the plane home (RTL), stops SITL and keeps the rolls flown so far.
"""

from __future__ import annotations

import argparse
from bisect import bisect_right
import csv
from dataclasses import asdict, dataclass, fields
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Any, Iterable, Iterator

import numpy as np

from log_check import PRESENT_TYPES, RATE_TYPES, check, type_stats
from fly_roll import MAX_RUN_M, ROLL_LENGTH_M
from log_to_csv import (PAD_S, TOPICS, Log, Trick, build_rows, collect, find_tricks,
                        slug, windows, write_csv)

REPO = Path(__file__).resolve().parents[2]
MODEL = "ft3d"
CONNECT = "tcp:127.0.0.1:5760"   # headless SITL's SERIAL0; nothing else is connected
RAW_DIR = REPO / "data" / "raw" / "roll_dataset"
OUT_DIR = REPO / "data" / "processed" / "roll_dataset"

# Varied before each roll, uniform over [low, high]. Why: sim/README.md.
RANGES = {
    "airspeed_set_m_s": (11.0, 15.0),   # AIRSPEED_CRUISE; stall 8.5, AIRSPEED_MIN 10; team cap 15
    "alt_set_m": (30.0, 60.0),          # RTL_ALTITUDE; Lua aborts 15 m below entry
    "wind_spd_m_s": (0.0, 5.0),         # SIM_WIND_SPD
    "wind_dir_deg": (0.0, 360.0),       # wind from, as flown (SIM_WIND_DIR is set 180 deg off)
    "turbulence": (0, 1),               # SIM_WIND_TURB off/on (JSBSim sets the strength from the wind)
    "servo_speed_s": (0.08, 0.16),      # SIM_SERVO_SPEED, s per 60 deg
    "bank_set_deg": (-20.0, 20.0),      # FBWA bank held before the trick switch
    "pitch_set_deg": (-5.0, 10.0),      # FBWA pitch held before the trick switch
}
# Set once for the whole run
SESSION_PARAMS = {
    "SIM_WIND_T": 1,       # no wind reduction near the ground: the plane feels SIM_WIND_SPD
    "AEROM_KE_RUDD": 0,    # no knife-edge rudder offset: the script commands only rates + throttle
}
HOLD_S = 1.5               # FBWA entry attitude hold before the switch, autopilot s
WIND_SETTLE_S = 15.0       # steady circling after a change; SITL slews wind with SIM_WIND_TC 5 s
AIRSPEED_TOL_M_S = 1.5
LOITER_BANK_DEG = 45.0     # RTL circle radius from speed, so it can be flown at 20 m/s
MATCH_S = 2.0              # Lua start message within this long after the switch
MAX_BOOT_S = 3600.0        # SITL stops at 2^32 us (4295 s) after boot: start a new SITL session
                           # before that (a roll cycle is under 300 s even when it times out)

# Clean-roll checks (sim/README.md)
ALT_LOSS_MAX_M = 10.0
EXIT_BANK_MAX_DEG = 20.0

FLIGHT_FIELDS = ("roll", "nominal", *RANGES, "log", "fired_t_s", "completed")
MANIFEST_FIELDS = ("roll", "csv", "status", "nominal", "log", "fired_t_s", "start_t_s",
                   "end_t_s", *RANGES,
                   "entry_airspeed_m_s", "entry_groundspeed_m_s", "entry_bank_deg",
                   "entry_pitch_deg", "entry_alt_m", "ekf_wind_spd_m_s", "ekf_wind_dir_deg",
                   "duration_s", "roll_angle_deg", "alt_loss_m", "exit_bank_deg",
                   "max_roll_cmd_deg_s", "max_pitch_cmd_deg_s", "max_yaw_cmd_deg_s")
# Parameters whose logged value (PARM) must match roll_params() at the trick start
CHECKED_PARAMS = ("AIRSPEED_CRUISE", "RTL_ALTITUDE", "SIM_WIND_SPD", "SIM_WIND_DIR",
                  "SIM_WIND_TURB", "SIM_SERVO_SPEED")


@dataclass(frozen=True)
class Conditions:
    airspeed_set_m_s: float
    alt_set_m: float
    wind_spd_m_s: float
    wind_dir_deg: float
    turbulence: int
    servo_speed_s: float
    bank_set_deg: float
    pitch_set_deg: float
    nominal: int = 0


NOMINAL = Conditions(12.0, 40.0, 0.0, 0.0, 0, 0.14, 0.0, 0.0, nominal=1)


# ------------------------------------------------------------------ conditions (pure)

def latin_hypercube(rng: np.random.Generator, n: int, dims: int) -> np.ndarray:
    """n points in [0, 1)^dims with exactly one point in each 1/n slice of every dimension."""
    strata = np.stack([rng.permutation(n) for _ in range(dims)], axis=1)
    return (strata + rng.random((n, dims))) / n


def draw_conditions(seed: int, n_rolls: int, n_nominal: int) -> list[Conditions]:
    """n_rolls conditions: n_nominal NOMINAL rolls spread evenly, the rest from RANGES."""
    if n_rolls < 1 or not 0 <= n_nominal <= n_rolls:
        raise ValueError("need rolls >= 1 and 0 <= nominal <= rolls")
    rng = np.random.default_rng(seed)
    varied = []
    for row in latin_hypercube(rng, n_rolls - n_nominal, len(RANGES)):
        values = {}
        for (name, (lo, hi)), u in zip(RANGES.items(), row):
            values[name] = int(u >= 0.5) if name == "turbulence" else round(lo + (hi - lo) * u, 3)
        varied.append(Conditions(**values))
    nominal_at = {round(i * n_rolls / n_nominal) for i in range(n_nominal)} if n_nominal else set()
    it = iter(varied)
    return [NOMINAL if i in nominal_at else next(it) for i in range(n_rolls)]


def rtl_radius_m(airspeed_m_s: float) -> int:
    """RTL circle radius (whole m: RTL_RADIUS is an integer) that needs at most
    LOITER_BANK_DEG of bank, and no less than 25 m."""
    return max(25, math.ceil(airspeed_m_s ** 2 / (9.81 * math.tan(math.radians(LOITER_BANK_DEG)))))


def sim_wind_dir_deg(wind_from_deg: float) -> float:
    """SIM_WIND_DIR that makes JSBSim's wind come from wind_from_deg.

    SITL documents SIM_WIND_DIR as where the wind comes from, but its JSBSim backend
    passes it as JSBSim's wind heading (where it blows to): measured ground minus air
    velocity in SITL comes out 180 deg from SIM_WIND_DIR (sim/README.md).
    """
    return round((wind_from_deg + 180.0) % 360.0, 3)


def roll_params(c: Conditions) -> dict[str, float]:
    """Parameters set before a roll for its conditions."""
    radius = rtl_radius_m(c.airspeed_set_m_s)
    return {"AIRSPEED_CRUISE": c.airspeed_set_m_s, "RTL_ALTITUDE": c.alt_set_m,
            "RTL_RADIUS": radius, "WP_LOITER_RAD": radius,
            "SIM_WIND_SPD": c.wind_spd_m_s, "SIM_WIND_DIR": sim_wind_dir_deg(c.wind_dir_deg),
            "SIM_WIND_TURB": c.turbulence, "SIM_SERVO_SPEED": c.servo_speed_s}


# ------------------------------------------------------------------ checks (pure)

def classify(trick: Trick | None, completed: bool, m: dict[str, Any]) -> str:
    """'clean', or the first check this roll fails."""
    if trick is None:
        return "no_trick"
    if trick.status != "finished":
        return trick.status                     # aborted (incl. script aborts) or unfinished
    if not completed:
        return "fence_or_timeout"
    if m["param_mismatch"]:
        return "param_mismatch"
    if m["clamped"]:
        return "clamped"
    if abs(m["roll_turns"]) != 1:
        return "roll_angle"
    if m["alt_loss_m"] > ALT_LOSS_MAX_M:
        return "alt_loss"
    if abs(m["exit_bank_deg"]) > EXIT_BANK_MAX_DEG:
        return "exit_bank"
    return "clean"


def roll_turned(roll_deg: list[float]) -> tuple[float, int]:
    """(angle turned, full turns) from ATT.Roll samples (deg, -180..180) over a trick.

    The angle is the unwrapped change in bank; it differs from a whole turn by the
    entry and exit bank (a roll from +17 deg bank to level turns 343 deg), so the
    full turns are the angle with that difference taken out.
    """
    if len(roll_deg) < 2:
        raise ValueError("need at least two roll samples")
    angle = 0.0
    for a, b in zip(roll_deg, roll_deg[1:]):
        angle += (b - a + 180.0) % 360.0 - 180.0
    leftover = (angle + 180.0) % 360.0 - 180.0
    return angle, round((angle - leftover) / 360.0)


def latest(series: tuple[list[float], list[tuple]], t_s: float) -> tuple | None:
    times, values = series
    i = bisect_right(times, t_s) - 1
    return values[i] if i >= 0 else None


def trick_metrics(log: Log, extra: dict, trick: Trick, c: Conditions) -> dict[str, Any]:
    """Entry state at the Lua start message and quality measures over the trick."""
    t0, t1 = trick.start_s, trick.end_s
    arsp, att, pos = (latest(log.series[k], t0) for k in ("ARSP", "ATT", "POS"))
    gps, ekf = latest(extra["GPS"], t0), latest(extra["XKF2"], t0)
    roll_deg, turns = roll_turned([v[0] for t, v in zip(*log.series["ATT"]) if t0 <= t <= t1])
    pos_t, pos_v = log.series["POS"]
    alts = [v[0] for t, v in zip(pos_t, pos_v) if t0 <= t < t1]
    cmd = [v for t, v in zip(*log.series["AEXP"]) if t0 <= t < t1]
    mismatch = []
    expected = roll_params(c)
    for param in CHECKED_PARAMS:
        logged = latest(extra["PARM"].get(param, ([], [])), t0)
        if logged is None or abs(logged[0] - expected[param]) > 1e-3 * max(1, abs(logged[0])):
            mismatch.append(f"{param}={logged[0] if logged else None}")
    # ArduPlane clamps the script's rates to ACRO_*_RATE: then the label isn't what was flown
    clamped = []
    for axis, param in ((1, "ACRO_ROLL_RATE"), (2, "ACRO_PITCH_RATE"), (3, "ACRO_YAW_RATE")):
        limit = latest(extra["PARM"].get(param, ([], [])), t0)
        if limit is None:
            raise ValueError(f"log has no {param} parameter")
        if any(abs(v[axis]) > limit[0] for v in cmd):
            clamped.append(param)
    vwn, vwe = (ekf[0], ekf[1]) if ekf else (math.nan, math.nan)
    return {
        "entry_airspeed_m_s": arsp[0], "entry_groundspeed_m_s": gps[0] if gps else math.nan,
        "entry_bank_deg": att[0], "entry_pitch_deg": att[1], "entry_alt_m": pos[0],
        "ekf_wind_spd_m_s": math.hypot(vwn, vwe),
        "ekf_wind_dir_deg": math.degrees(math.atan2(-vwe, -vwn)) % 360,   # from, like SIM_WIND_DIR
        "duration_s": t1 - t0, "roll_angle_deg": roll_deg, "roll_turns": turns,
        "alt_loss_m": (pos[0] - min(alts)) if alts else math.nan,
        "exit_bank_deg": latest(log.series["ATT"], t1)[0],
        "max_roll_cmd_deg_s": max((abs(v[1]) for v in cmd), default=math.nan),
        "max_pitch_cmd_deg_s": max((abs(v[2]) for v in cmd), default=math.nan),
        "max_yaw_cmd_deg_s": max((abs(v[3]) for v in cmd), default=math.nan),
        "param_mismatch": ", ".join(mismatch),
        "clamped": ", ".join(clamped),
    }


def match_trick(tricks: list[Trick], fired_t_s: float | None) -> int | None:
    """Index of the trick the Lua script started within MATCH_S after the switch."""
    if fired_t_s is None:
        return None
    for i, t in enumerate(tricks):
        if fired_t_s - 0.1 <= t.start_s <= fired_t_s + MATCH_S:
            return i
    return None


# ------------------------------------------------------------------ SITL and flying (I/O)

def start_sitl(raw_dir: Path, speedup: int, session: int) -> subprocess.Popen:
    """Headless SITL in raw_dir; returns once it waits for the MAVLink connection."""
    out_path = raw_dir / f"sitl_{session:02d}.out"
    env = dict(os.environ, AERO_PYTHON=sys.executable)
    with out_path.open("w") as out:
        proc = subprocess.Popen([str(REPO / "sim" / "tools" / "start_sitl.sh"), "--model", MODEL,
                                 "--headless", str(raw_dir), "--speedup", str(speedup)],
                                stdout=out, stderr=subprocess.STDOUT, env=env,
                                start_new_session=True)   # own process group, with JSBSim
    deadline = time.time() + 120
    while time.time() < deadline:
        if proc.poll() is not None:
            sys.exit(f"SITL exited at startup. Last lines of {out_path}:\n"
                     + "".join(out_path.read_text().splitlines(True)[-15:]))
        if "Waiting for connection" in out_path.read_text():
            return proc
        time.sleep(0.5)
    stop_sitl(proc)
    sys.exit(f"SITL did not start in 120 s, see {out_path}")


def stop_sitl(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGTERM)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def field_args(c: Conditions, base: argparse.Namespace,
               roll_length_m: float = ROLL_LENGTH_M) -> argparse.Namespace:
    """fly_roll/sitl field options for one roll's conditions."""
    return argparse.Namespace(**{**vars(base), "alt": c.alt_set_m, "speed": c.airspeed_set_m_s,
                                 "radius": rtl_radius_m(c.airspeed_set_m_s),
                                 "roll_length": roll_length_m, "trick_time": 15.0})


def current_log(raw_dir: Path) -> str:
    """Name of the log SITL is writing (logs/LASTLOG.TXT holds its number; it starts at arming)."""
    path = raw_dir / "logs" / "LASTLOG.TXT"
    if not path.is_file():
        sys.exit(f"No {path}: SITL is not logging")
    name = f"{int(path.read_text().strip()):08d}.BIN"
    if not (raw_dir / "logs" / name).is_file():
        sys.exit(f"LASTLOG.TXT names {name}, which does not exist")
    return name


def fly_session(raw_dir: Path, conditions: list[Conditions], start: int, speedup: int,
                session: int, writer: csv.DictWriter, handle: Any,
                policy_path: Path | None = None, dart_rate_deg_s: float = 0.0,
                policy_hz: float = 25.0, roll_length_m: float = ROLL_LENGTH_M) -> int:
    """Boot SITL, take off, and fly conditions[start:] until done or MAX_BOOT_S.

    Each roll is appended to flights.csv as it is flown. Returns the index of the
    next condition to fly. Ctrl+C sends the plane home, stops SITL and is re-raised.
    With policy_path, the learned policy (fly_policy.py) flies each roll instead of Lua.
    dart_rate_deg_s > 0 adds noise to the Lua rate targets (AEROM_DART_RATE, see
    baseline/README.md); the logged labels stay the clean targets.
    """
    import sitl                                          # pymavlink only needed to fly
    from fly_roll import Entry, RollPlane, fly_roll, setup_aerobatics

    parser = argparse.ArgumentParser()
    sitl.add_field_args(parser)
    base = parser.parse_args([])
    print(f"SITL session {session}, from roll {start + 1}")
    proc = start_sitl(raw_dir, speedup, session)
    plane = None
    i = start
    try:
        if policy_path is None:
            plane = RollPlane(CONNECT)
            roll = fly_roll
        else:
            import acro
            from fly_policy import PolicyPlane, Policy, policy_roll
            policy = Policy.load(policy_path)
            plane = PolicyPlane(CONNECT)
            axes = acro.read_axes(plane)
            plane.request_rates(policy_hz)
            plane.find_override_switch()

            def roll(plane, args, entry, limits):
                return policy_roll(plane, args, policy, axes, entry, limits)
        setup_aerobatics(plane)
        for name, value in {**SESSION_PARAMS, "TRIK1_ARG1": roll_length_m,
                            "AEROM_DART_RATE": dart_rate_deg_s}.items():
            plane.ensure_param(name, value)
        if not sitl.setup_field(plane, field_args(conditions[start], base, roll_length_m)):
            sys.exit("The plane never settled into the circle over home.")
        log = current_log(raw_dir)
        limits = plane.stick_limits()
        while i < len(conditions) and plane.now() < MAX_BOOT_S:
            c = conditions[i]
            print(f"Roll {i + 1} of {len(conditions)}: " + ", ".join(
                f"{k} {v}" for k, v in asdict(c).items()))
            for name, value in roll_params(c).items():
                plane.ensure_param(name, value)
            # RTL reads RTL_ALTITUDE and the radius only when it starts
            plane.set_mode("LOITER")
            plane.set_mode("RTL")
            args = field_args(c, base, roll_length_m)
            if not sitl.circling_home(plane, c.alt_set_m, args.radius, seconds=WIND_SETTLE_S):
                if i > start:
                    # e.g. a long climb back after a low abort: restart SITL and retry this roll
                    print("The plane did not get back to circling home; starting a new SITL session")
                    break
                # a fresh session can't settle in these conditions either: log it unflown
                print("  never settled into the circle in these conditions; skipping this roll")
                writer.writerow({"roll": i + 1, **asdict(c), "log": log, "fired_t_s": "",
                                 "completed": 0})
                handle.flush()
                i += 1
                continue
            if not sitl.wait_for(plane, lambda: abs(plane.airspeed - c.airspeed_set_m_s)
                                 < AIRSPEED_TOL_M_S, "entry airspeed", 30):
                print(f"  airspeed {plane.airspeed:.1f} m/s, flying anyway (logged)")
            result = roll(plane, args, Entry(c.bank_set_deg, c.pitch_set_deg, HOLD_S), limits)
            writer.writerow({"roll": i + 1, **asdict(c), "log": log,
                             "fired_t_s": "" if result.fired_t_s is None else result.fired_t_s,
                             "completed": int(result.completed)})
            handle.flush()
            i += 1
        plane.sleep(3)                                   # let the log catch up
    except KeyboardInterrupt:
        if plane is not None:
            plane.m.set_mode("RTL")
        raise
    finally:
        if plane is not None:
            plane.release()
        stop_sitl(proc)
    return i


def fly(raw_dir: Path, conditions: list[Conditions], speedup: int,
        policy_path: Path | None = None, dart_rate_deg_s: float = 0.0,
        policy_hz: float = 25.0, roll_length_m: float = ROLL_LENGTH_M) -> int:
    """Fly one roll per condition over as many SITL sessions as needed; returns rolls flown."""
    flown, session = 0, 1
    with (raw_dir / "flights.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FLIGHT_FIELDS)
        writer.writeheader()
        try:
            while flown < len(conditions):
                before = flown
                flown = fly_session(raw_dir, conditions, flown, speedup, session, writer, handle,
                                    policy_path, dart_rate_deg_s, policy_hz, roll_length_m)
                if flown == before:
                    raise ValueError(f"session {session} flew no rolls; check {raw_dir}")
                session += 1
        except KeyboardInterrupt:
            print("\nStopped: the plane was sent home; rolls flown so far are kept")
    with (raw_dir / "flights.csv").open(newline="") as handle:
        return sum(1 for _ in csv.DictReader(handle))


# ------------------------------------------------------------------ conversion (log I/O)

def read_log(path: Path, no_labels: bool = False) -> tuple[Log, dict, dict]:
    """One pass over the log: log_to_csv's series, GPS/XKF2/PARM, and log_check's timestamps.

    no_labels: the log may lack the Lua commands (AEXP), e.g. policy flights.
    """
    from log_io import iter_log_messages

    extra: dict = {"GPS": ([], []), "XKF2": ([], []), "PARM": {}}
    times: dict[str, list[float]] = {k: [] for k in (*RATE_TYPES, *PRESENT_TYPES)}

    def tee(messages: Iterable[Any]) -> Iterator[Any]:
        for m in messages:
            kind = m.get_type()
            t_s = m.TimeUS * 1e-6
            if kind in times:
                times[kind].append(t_s)
            if kind == "GPS" and getattr(m, "I", 0) == 0:
                extra["GPS"][0].append(t_s)
                extra["GPS"][1].append((m.Spd,))
            elif kind == "XKF2" and m.C == 0:
                extra["XKF2"][0].append(t_s)
                extra["XKF2"][1].append((m.VWN, m.VWE))
            elif kind == "PARM":
                series = extra["PARM"].setdefault(m.Name, ([], []))
                series[0].append(t_s)
                series[1].append((m.Value,))
            if kind in TOPICS or kind in ("MSG", "MODE"):
                yield m

    types = sorted({"MSG", "MODE", "GPS", "XKF2", "PARM", *TOPICS, *RATE_TYPES, *PRESENT_TYPES})
    log = collect(tee(iter_log_messages(path, types)), optional=("AEXP",) if no_labels else ())
    stats = {k: type_stats(k, t) for k, t in times.items() if t}
    return log, extra, stats


def read_flights(raw_dir: Path) -> list[tuple[int, Conditions, str, float | None, bool]]:
    """(roll, conditions, log name, fired_t_s, completed) per row of flights.csv."""
    path = raw_dir / "flights.csv"
    if not path.is_file():
        raise ValueError(f"no {path}: fly first")
    logs = sorted(p.name for p in (raw_dir / "logs").glob("*.BIN"))
    flights = []
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            kw = {f.name: (int if f.type in ("int", int) else float)(row[f.name])
                  for f in fields(Conditions)}
            log = row.get("log")
            if log is None:                 # flown before multi-session runs: a single log
                if len(logs) != 1:
                    raise ValueError(f"{path} has no log column and there are {len(logs)} logs")
                log = logs[0]
            fired = float(row["fired_t_s"]) if row["fired_t_s"] else None
            flights.append((int(row["roll"]), Conditions(**kw), log, fired, row["completed"] == "1"))
    if not flights:
        raise ValueError(f"{path} has no rolls")
    return flights


def convert_log(log_path: Path, flights: list, out_dir: Path, policy: bool = False) -> list[dict]:
    """CSV per clean roll flown in one log; returns their manifest rows.

    policy: the rolls were flown by fly_policy.py (no Lua commands to label), so only
    the manifest is written, for comparing with a Lua run (ml/compare_rolls.py).
    """
    print(f"Reading {log_path}")
    # a session whose only roll was skipped (never settled) has no Lua commands either
    log, extra, stats = read_log(log_path, policy or all(f[3] is None for f in flights))
    failures = check(stats, min_rate_hz=20.0, max_gap_s=0.2)
    if failures:
        raise ValueError(f"{log_path.name}: log check failed: " + "; ".join(failures))
    tricks = find_tricks(log.texts)
    spans = windows(tricks, log.modes, PAD_S)
    rows = []
    for roll, c, _, fired, completed in flights:
        i = match_trick(tricks, fired)
        trick = tricks[i] if i is not None else None
        m = trick_metrics(log, extra, trick, c) if trick and trick.status == "finished" else {}
        status = classify(trick, completed, m)
        name = ""
        if status == "clean" and not policy:
            try:
                data = build_rows(log.series, trick, spans[i])
                name = f"{slug(trick.name)}_{roll:03d}.csv"
                write_csv(out_dir / name, data)
            except ValueError as error:                 # a sensor gap
                status = "data_gap"
                print(f"  {error}")
        if m.get("param_mismatch"):
            print(f"  roll {roll}: logged parameters differ: {m['param_mismatch']}")
        if m.get("clamped"):
            print(f"  roll {roll}: commands above {m['clamped']}")
        print(f"Roll {roll:3d}: {status}{'  -> ' + name if name else ''}")
        rows.append({"roll": roll, "csv": name, "status": status, "nominal": c.nominal,
                     "log": log_path.name, "fired_t_s": fired if fired is not None else "",
                     "start_t_s": trick.start_s if trick else "",
                     "end_t_s": trick.end_s if trick and math.isfinite(trick.end_s) else "",
                     **{k: getattr(c, k) for k in RANGES},
                     **{k: v for k, v in m.items() if k in MANIFEST_FIELDS}})
    return rows


def convert(raw_dir: Path, out_dir: Path) -> None:
    """CSV per clean roll, manifest.csv and run.json from the flight in raw_dir, one log at a time."""
    flights = read_flights(raw_dir)
    policy = "policy" in json.loads((raw_dir / "run.json").read_text())
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in [*out_dir.glob("axial_roll_*.csv"), out_dir / "manifest.csv"]:
        old.unlink(missing_ok=True)                      # generated by an earlier conversion
    rows = []
    for log in sorted({f[2] for f in flights}):
        log_path = raw_dir / "logs" / log
        if not log_path.is_file():
            raise ValueError(f"flights.csv names {log}, which is not in {raw_dir / 'logs'}")
        rows += convert_log(log_path, [f for f in flights if f[2] == log], out_dir, policy)
    rows.sort(key=lambda r: r["roll"])
    with (out_dir / "manifest.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=MANIFEST_FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    shutil.copy(raw_dir / "run.json", out_dir / "run.json")
    counts: dict[str, int] = {}
    for r in rows:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    print(f"\n{counts.get('clean', 0)} clean of {len(rows)} rolls -> {out_dir}")
    for status, n in sorted(counts.items()):
        if status != "clean":
            print(f"  {n} {status}")


# ------------------------------------------------------------------ main

def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(*args: str, cwd: Path = REPO) -> str:
    out = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True)
    return out.stdout.strip() if out.returncode == 0 else "unknown"


def run_info(args: argparse.Namespace) -> dict:
    ardupilot = Path(os.environ.get("ARDUPILOT_DIR", Path.home() / "ardupilot"))
    policy = ({"policy": str(args.policy), "policy_sha256": sha256(args.policy),
               "policy_hz": args.policy_hz} if args.policy else {})
    return {**policy, "dart_rate_deg_s": args.dart_rate, "seed": args.seed, "rolls": args.rolls, "nominal": args.nominal,
            "speedup": args.speedup, "ranges": RANGES, "nominal_conditions": asdict(NOMINAL),
            "session_params": SESSION_PARAMS, "roll_length_m": args.roll_length, "hold_s": HOLD_S,
            "created_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
            "git_commit": git("rev-parse", "HEAD"),
            "git_dirty": bool(git("status", "--porcelain")),
            "ardupilot": git("describe", "--tags", cwd=ardupilot),
            "sha256": {p: sha256(REPO / p) for p in ("sim/models/ft3d/ft3d.ini",
                                                     "sim/params/ft3d.parm",
                                                     "baseline/plane_aerobatics_aexp.patch")}}


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--rolls", type=int, default=60, help="rolls to fly (default 60)")
    p.add_argument("--nominal", type=int, default=5,
                   help="of those, rolls at the nominal conditions (default 5)")
    p.add_argument("--seed", type=int, default=1, help="condition draw seed (default 1)")
    p.add_argument("--speedup", type=int,
                   help="SITL speed-up (default 8; 1 with --policy: the policy runs in Python "
                        "outside the autopilot, so faster than real time delays its commands)")
    p.add_argument("--raw-dir", type=Path, default=RAW_DIR,
                   help="SITL folder: logs, flights.csv (default data/raw/roll_dataset)")
    p.add_argument("--out-dir", type=Path, default=OUT_DIR,
                   help="CSVs and manifest (default data/processed/roll_dataset)")
    p.add_argument("--overwrite", action="store_true",
                   help="replace a previous flight in --raw-dir")
    p.add_argument("--policy", type=Path,
                   help="fly each roll with this trained policy (ml/train_bc.py) instead of Lua")
    p.add_argument("--policy-hz", type=float, default=25.0,
                   help="policy steps per second with --policy (default 25; the Pi target is 20)")
    p.add_argument("--dart-rate", type=float, default=0.0, metavar="DEG_S",
                   help="RMS noise added to the Lua rate targets so the labels show recoveries "
                        "(DART; default 0)")
    p.add_argument("--roll-length", type=float, default=ROLL_LENGTH_M, metavar="M",
                   help=f"distance the Lua roll is flown over, m; shorter rolls faster "
                        f"(TRIK1_ARG1, default {ROLL_LENGTH_M:.0f})")
    p.add_argument("--convert-only", action="store_true",
                   help="skip flying; convert the flight already in --raw-dir")
    args = p.parse_args()
    if args.speedup is None:
        args.speedup = 1 if args.policy else 8
    raw_dir, out_dir = args.raw_dir.resolve(), args.out_dir.resolve()
    try:
        if not args.convert_only:
            if not 1 <= args.speedup <= 20:
                raise ValueError("--speedup must be 1-20")
            if not 0 <= args.dart_rate <= 90:
                raise ValueError("--dart-rate must be 0-90 deg/s")
            if not 10 <= args.roll_length <= MAX_RUN_M - 40:
                raise ValueError(f"--roll-length must be 10-{MAX_RUN_M - 40:.0f} m")
            if args.dart_rate and args.policy:
                raise ValueError("--dart-rate perturbs the Lua expert; it does not apply to --policy")
            conditions = draw_conditions(args.seed, args.rolls, args.nominal)
            if raw_dir.exists() and any(raw_dir.iterdir()):
                if not args.overwrite:
                    raise ValueError(f"{raw_dir} has a previous flight; pass --overwrite "
                                     "to replace it, or --convert-only to convert it")
                shutil.rmtree(raw_dir)
            raw_dir.mkdir(parents=True)
            (raw_dir / "run.json").write_text(json.dumps(run_info(args), indent=2) + "\n")
            start = time.time()
            if args.policy and not args.policy.is_file():
                raise ValueError(f"no policy file {args.policy}")
            flown = fly(raw_dir, conditions, args.speedup, args.policy and args.policy.resolve(),
                        args.dart_rate, args.policy_hz, args.roll_length)
            print(f"Flew {flown} of {len(conditions)} rolls in {(time.time() - start) / 60:.1f} min")
        convert(raw_dir, out_dir)
    except (ValueError, OSError) as error:
        raise SystemExit(f"roll_dataset: {error}") from error


if __name__ == "__main__":
    main()
