#!/usr/bin/env python3
"""Pilot takeover tests in SITL: AI control must end within 0.5 s of a takeover.

Each trial boots a fresh headless FT 3D SITL and runs fly_policy.py (standing in
for the Pi) for one roll. At a random moment in the roll the harness, on a second
MAVLink link and the simulated receiver, either
  switch: flips the pilot's override switch low (RCn_OPTION 46: the autopilot
          ignores RC override while it is low), or
  kill:   sends a marker message and kills the policy process (the Pi goes silent;
          the autopilot drops the stale override after RC_OVERRIDE_TIME).
The simulated pilot holds distinct stick values, so the takeover time is read from
the dataflash log: from the trigger (switch edge in RCIN, or the marker) to the
first RCIN sample where roll, pitch, throttle and yaw are the pilot's. The trial
passes if that is within --limit and the sticks stay the pilot's afterwards.

SITL-only: sets RCn_OPTION and RC_OVERRIDE_TIME in the simulated autopilot.

    python3 sim/tools/takeover_test.py --switch 10 --kill 10 --policy data/models/roll_bc.npz
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import random
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import roll_dataset
import sitl
from log_io import iter_log_messages

REPO = Path(__file__).resolve().parents[2]
OUT_DIR = REPO / "data" / "raw" / "takeover_test"
PI_CONNECT = "tcp:127.0.0.1:5760"        # SERIAL0, the policy (the Pi)
HARNESS_CONNECT = "tcp:127.0.0.1:5762"   # SERIAL1, the test harness
RC_IN = ("127.0.0.1", 5501)              # SITL's simulated receiver (UDP, 16 x uint16 us)
# Simulated pilot: SITL's default receiver values, distinct sticks on 1-4 and the switch high
PILOT_STICKS_US = (1523, 1477, 1611, 1511)   # roll, pitch, throttle, yaw
DEFAULT_RC_US = [1500, 1500, 1000, 1500, 1800, 1000, 1000, 1800] + [0] * 8
SWITCH_HIGH_US, SWITCH_LOW_US = 2000, 1000
ROLL_START_RAD_S = 1.0     # roll rate that marks the roll under way
AFTER_S = 4.0              # how long to watch after the trigger
KILL_TEXT = "Takeover test: Pi killed"


@dataclass
class Trial:
    trial: int
    kind: str                  # switch or kill
    delay_s: float             # trigger, seconds after the roll got under way
    latency_s: float | None    # trigger to the pilot's sticks in RCIN
    stays_off: bool            # the pilot's sticks held until the end of the log window
    passed: bool


class Receiver:
    """Simulated RC receiver: sends the pilot's channels to SITL at 50 Hz from a thread."""

    def __init__(self, switch_channel: int) -> None:
        self.channels = list(DEFAULT_RC_US)
        self.channels[:4] = [PILOT_STICKS_US[0], PILOT_STICKS_US[1], PILOT_STICKS_US[2],
                             PILOT_STICKS_US[3]]
        self.switch = switch_channel
        self.channels[switch_channel - 1] = SWITCH_HIGH_US
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        while self.running:
            self.sock.sendto(struct.pack("<16H", *self.channels), RC_IN)
            time.sleep(0.02)

    def switch_low(self) -> None:
        self.channels[self.switch - 1] = SWITCH_LOW_US

    def stop(self) -> None:
        self.running = False
        self.thread.join()


# ------------------------------------------------------------------ log analysis (pure)

def takeover(rcin: list[tuple[float, tuple[int, ...]]], t0: float,
             window_s: float) -> tuple[float | None, bool]:
    """(seconds from t0 to the first RCIN sample with the pilot's sticks, whether they held).

    rcin: (time s, channels 1-4) per sample, in time order. Held means every sample from
    that one to t0 + window_s has the pilot's sticks.
    """
    after = [(t, c) for t, c in rcin if t0 <= t <= t0 + window_s]
    for i, (t, chans) in enumerate(after):
        if tuple(chans) == PILOT_STICKS_US:
            return t - t0, all(tuple(c) == PILOT_STICKS_US for _, c in after[i:])
    return None, False


def switch_edge_s(switch: list[tuple[float, int]]) -> float | None:
    """Time of the first RCIN sample with the override switch low, after it was high."""
    was_high = False
    for t, us in switch:
        if us >= SWITCH_HIGH_US - 100:
            was_high = True
        elif was_high and 0 < us <= SWITCH_LOW_US + 100:
            return t
    return None


def read_log(path: Path, switch_channel: int) -> tuple[list, list, float | None]:
    """RCIN sticks, RCIN switch channel, and the kill marker time from one dataflash log."""
    sticks, switch, kill_s = [], [], None
    for m in iter_log_messages(path, ("RCIN", "MSG")):
        t = m.TimeUS * 1e-6
        if m.get_type() == "RCIN":
            sticks.append((t, (m.C1, m.C2, m.C3, m.C4)))
            switch.append((t, getattr(m, f"C{switch_channel}")))
        elif KILL_TEXT in m.Message and kill_s is None:
            kill_s = t
    return sticks, switch, kill_s


# ------------------------------------------------------------------ one trial (SITL I/O)

def connect_harness(timeout_s: float = 30) -> sitl.Plane:
    end = time.time() + timeout_s
    while True:
        try:
            return sitl.Plane(HARNESS_CONNECT)
        except (ConnectionError, OSError, SystemExit):
            if time.time() > end:
                raise
            time.sleep(1)


def run_trial(n: int, kind: str, args: argparse.Namespace, rng: random.Random) -> Trial:
    raw = args.out_dir / f"trial_{n:02d}_{kind}"
    raw.mkdir(parents=True, exist_ok=True)
    proc = roll_dataset.start_sitl(raw, 1, 1)
    pi_log = (raw / "policy.out").open("w")
    pi = subprocess.Popen([sys.executable, "-u", str(REPO / "sim" / "tools" / "fly_policy.py"),
                           "--connect", PI_CONNECT, "--policy", str(args.policy), "--rolls", "1",
                           "--hz", str(args.hz)], stdout=pi_log, stderr=subprocess.STDOUT)
    receiver = None
    delay = rng.uniform(0.0, args.max_delay)
    try:
        plane = connect_harness()
        plane.ensure_param(f"RC{args.switch_channel}_OPTION", 46)
        plane.ensure_param("RC_OVERRIDE_TIME", args.override_time)
        if not sitl.wait_for(plane, lambda: plane.m.motors_armed() and plane.rel_alt > 20,
                             "the policy script's takeoff", 240):
            raise RuntimeError("no takeoff")
        receiver = Receiver(args.switch_channel)
        start = time.time()
        while abs(plane.m.messages.get("ATTITUDE").rollspeed) < ROLL_START_RAD_S:
            plane.update(0.02)
            if time.time() - start > 180 or pi.poll() is not None:
                raise RuntimeError("the roll never started")
        trigger_at = time.time() + delay
        while time.time() < trigger_at:
            plane.update(0.01)
        if kind == "switch":
            receiver.switch_low()
        else:
            plane.m.mav.statustext_send(6, KILL_TEXT.encode())
            pi.kill()
        print(f"  trial {n}: {kind} {delay:.2f} s into the roll")
        end = time.time() + AFTER_S + 1
        while time.time() < end:
            plane.update(0.1)
        plane.set_mode("RTL")
        plane.update(2)
    finally:
        if pi.poll() is None:
            try:
                pi.wait(timeout=15)    # switch trials: the policy script notices and exits
            except subprocess.TimeoutExpired:
                pi.kill()
        pi_log.close()
        if receiver:
            receiver.stop()
        roll_dataset.stop_sitl(proc)
    log = raw / "logs" / roll_dataset.current_log(raw)
    sticks, switch, kill_s = read_log(log, args.switch_channel)
    t0 = switch_edge_s(switch) if kind == "switch" else kill_s
    if t0 is None:
        raise RuntimeError(f"no trigger found in {log}")
    latency, held = takeover(sticks, t0, AFTER_S)
    ok = latency is not None and latency <= args.limit and held
    return Trial(n, kind, round(delay, 3), latency and round(latency, 3), held, ok)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--switch", type=int, default=10, help="override-switch trials (default 10)")
    p.add_argument("--kill", type=int, default=10, help="kill-the-Pi trials (default 10)")
    p.add_argument("--policy", type=Path, default=REPO / "data" / "models" / "roll_bc.npz")
    p.add_argument("--hz", type=float, default=20.0, help="policy rate (default 20, the Pi target)")
    p.add_argument("--switch-channel", type=int, default=11,
                   help="RC channel of the pilot's override switch (default 11)")
    p.add_argument("--override-time", type=float, default=0.3,
                   help="RC_OVERRIDE_TIME, s: stale override timeout (default 0.3)")
    p.add_argument("--limit", type=float, default=0.5, help="pass limit, s (default 0.5)")
    p.add_argument("--max-delay", type=float, default=2.5,
                   help="trigger up to this many s into the roll (default 2.5)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--out-dir", type=Path, default=OUT_DIR)
    args = p.parse_args()
    if not args.policy.is_file():
        sys.exit(f"no policy file {args.policy}")
    if not 9 <= args.switch_channel <= 16:
        sys.exit("--switch-channel must be 9-16 (1-8 are sticks and modes)")
    args.out_dir.mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)
    kinds = ["switch"] * args.switch + ["kill"] * args.kill
    rng.shuffle(kinds)
    results = []
    for n, kind in enumerate(kinds, 1):
        try:
            results.append(run_trial(n, kind, args, rng))
        except RuntimeError as error:
            print(f"  trial {n} ({kind}) failed to run: {error}")
            results.append(Trial(n, kind, 0.0, None, False, False))
        print(f"  -> {results[-1]}")
    with (args.out_dir / "results.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(asdict(results[0])))
        writer.writeheader()
        writer.writerows(asdict(r) for r in results)
    for kind in ("switch", "kill"):
        rs = [r for r in results if r.kind == kind]
        if rs:
            lat = [r.latency_s for r in rs if r.latency_s is not None]
            print(f"{kind}: {sum(r.passed for r in rs)}/{len(rs)} passed; takeover "
                  + (f"max {max(lat):.2f} s, mean {sum(lat) / len(lat):.2f} s" if lat else "none"))
    print(f"Wrote {args.out_dir / 'results.csv'}")


if __name__ == "__main__":
    main()
