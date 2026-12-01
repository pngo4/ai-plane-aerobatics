#!/usr/bin/env python3
"""Fly an axial roll in SITL with the learned policy (ml/policy.py) instead of the Lua script.

Same setup and entry as fly_roll.py: take off, circle home in RTL, line up with
the field axis, hold the entry in FBWA. Then it switches to ACRO and, on every
ATTITUDE message, sends the policy's roll, pitch and yaw rates and throttle as
RC override until one full turn is done and the wings are level again; then
FBWA levels the wings and RTL brings the plane home.

Aborts to RTL if the roll loses more than 15 m (as the Lua script), runs past --trick-time,
flies more than the roll length + 40 m straight, breaches the fence, telemetry
stops, or Ctrl+C. If the mode leaves ACRO (pilot or failsafe) or the pilot's override
switch (RCn_OPTION 46) goes low, it stops sending overrides at once and leaves the
plane to the pilot.

Run SITL in real time (no --speedup): the policy runs here, outside the autopilot, so
at 8x every millisecond of Python is 8 ms of flight, and the commands arrive late
(43/60 clean rolls at 8x vs 54/60 in real time on the same test conditions).

    ./aero sim --model ft3d --no-fg                    # terminal 1
    ./aero policy                                      # terminal 2, data/models/roll_bc.npz
    python3 sim/tools/fly_policy.py --policy data/models/roll_bc.npz --rolls 3
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import time

from pymavlink import mavutil

import acro
import sitl
from fly_roll import (ROLL_LENGTH_M, STICK_CENTER, Entry, RollPlane, RollResult,
                      entry_sticks_us, lined_up, throttle_us)
from sitl import distance_m, wait_for

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "ml"))
from policy import Policy, RollState  # noqa: E402

DEFAULT_POLICY = REPO / "data" / "models" / "roll_bc.npz"
POLICY_HZ = 25.0         # policy steps once per ATTITUDE; SITL loop is 50 Hz, ATT is logged near 25 Hz
TELEMETRY = ("ATTITUDE", "VFR_HUD", "GLOBAL_POSITION_INT", "RC_CHANNELS")
OVERRIDE_ENABLE = 46     # RCn_OPTION: the pilot's switch that allows (high) or blocks (low) RC override
SWITCH_LOW_US = 1300     # at or below: switch low
MAX_ALT_LOSS_M = 15.0    # abort below entry minus this, as the Lua script
MODE_CHANGE_S = 1.0      # autopilot seconds for ACRO to be confirmed
STALE_S = 0.5            # wall seconds without ATTITUDE before aborting
DONE_TURN_RAD = math.radians(330)   # roll turned before the policy may hand back
DONE_BANK_DEG = 15.0                # and wings within this of level
LEVEL_HOLD_S = 1.0                  # FBWA wings level this long before RTL
# Logged like the Lua script's messages, so log_to_csv.py and roll_dataset.py find and
# score policy rolls the same way as Lua rolls
START_TEXT, FINISH_TEXT, ABORT_TEXT = "Trick 1 started (Policy Roll)", "Finishing Policy Roll!", "Trick aborted"


@dataclass(frozen=True)
class PolicyCommand:
    """One step's RC override, from the policy's output clamped to what ArduPlane accepts."""
    roll_us: int
    pitch_us: int
    yaw_us: int
    throttle_us: int


def command(rates_rad_s: tuple[float, float, float], throttle_pct: float,
            axes: tuple[acro.Axis, acro.Axis, acro.Axis]) -> PolicyCommand:
    """RC PWM for the policy's (roll, pitch, yaw) rates and throttle (Axis.pwm clamps the rates)."""
    pwms = [a.pwm(math.degrees(r)) for a, r in zip(axes, rates_rad_s)]
    return PolicyCommand(*pwms, throttle_us(throttle_pct))


def mark(plane: sitl.Plane, text: str) -> None:
    """Put a message in the autopilot's log (ArduPlane logs a GCS STATUSTEXT as MSG)."""
    plane.m.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, text.encode())


class PolicyPlane(RollPlane):
    """RollPlane that also keeps the body rates from ATTITUDE."""

    def __init__(self, url: str) -> None:
        self.rates = (0.0, 0.0, 0.0)   # rad/s, body frame
        self.yaw_rad = 0.0
        self.attitude_wall = 0.0
        self.attitude_count = 0
        self.step_start_s: list[float] = []   # perf_counter at each policy step
        self.step_compute_s: list[float] = [] # state -> override sent, per step
        self.override_switch: int | None = None   # channel with RCn_OPTION 46, if any
        super().__init__(url)

    def on_attitude(self) -> None:
        super().on_attitude()
        att = self.m.messages["ATTITUDE"]
        self.rates = (att.rollspeed, att.pitchspeed, att.yawspeed)
        self.yaw_rad = att.yaw
        self.attitude_wall = time.time()
        self.attitude_count += 1

    def request_rates(self, hz: float = POLICY_HZ) -> None:
        """Stream the policy's telemetry at hz (the policy steps once per ATTITUDE)."""
        if not 1 <= hz <= 50:
            raise ValueError(f"policy rate {hz} Hz is outside 1-50 Hz")
        for name in TELEMETRY:
            msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}")
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                         0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def find_override_switch(self) -> None:
        """Remember the channel of the pilot's RC-override switch (RCn_OPTION 46), if set up."""
        for n in range(1, 17):
            if self.get_param(f"RC{n}_OPTION") == OVERRIDE_ENABLE:
                self.override_switch = n
                return

    def pilot_blocks_override(self) -> bool:
        """True when the pilot's override switch is low: the autopilot ignores our overrides."""
        n = self.override_switch
        return n is not None and len(self.rc_us) >= n and 0 < self.rc_us[n - 1] <= SWITCH_LOW_US

    def send(self, cmd: PolicyCommand, axes) -> None:
        """Override roll, pitch, yaw and throttle."""
        self.override_channels({axes[0].channel: cmd.roll_us, axes[1].channel: cmd.pitch_us,
                                axes[2].channel: cmd.yaw_us, sitl.THROTTLE_CHANNEL: cmd.throttle_us})

    def override_channels(self, channels: dict[int, int]) -> None:
        """sitl.Plane.override (RollPlane.override is for the trick switch)."""
        sitl.Plane.override(self, channels)


def percentile(values: list[float], q: float) -> float:
    """q-th percentile (0-100) by the nearest rank."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, max(0, math.ceil(q / 100 * len(ordered)) - 1))]


def timing_summary(start_s: list[float], compute_s: list[float]) -> str:
    """Policy step rate and time per step (state in, override out), for the onboard timing check."""
    if len(start_s) < 2:
        return "Policy timing: fewer than 2 steps"
    # steps more than 1 s apart belong to different rolls
    gaps = [b - a for a, b in zip(start_s, start_s[1:]) if b - a < 1.0]
    ms = [c * 1e3 for c in compute_s]
    return (f"Policy timing over {len(ms)} steps: {1 / (sum(gaps) / len(gaps)):.1f} Hz mean, "
            f"step interval p99 {percentile(gaps, 99) * 1e3:.0f} ms; "
            f"time per step median {percentile(ms, 50):.2f} ms, p99 {percentile(ms, 99):.2f} ms, "
            f"max {max(ms):.2f} ms, {sum(m < 50 for m in ms) / len(ms):.1%} under 50 ms")


def policy_roll(plane: PolicyPlane, args: argparse.Namespace, policy: Policy,
                axes: tuple[acro.Axis, acro.Axis, acro.Axis], entry: Entry = Entry(),
                limits=None) -> RollResult:
    """Line up, hold the entry in FBWA, fly one roll with the policy in ACRO, go back to RTL.

    Same arguments and result as fly_roll.fly_roll, so the two can be swapped.
    """
    plane.fence_breached = False
    level = entry.bank_deg == 0 and entry.pitch_deg == 0
    sticks = (STICK_CENTER, STICK_CENTER) if level else entry_sticks_us(entry, limits)

    if not wait_for(plane, lambda: lined_up(plane, args.axis, entry), "course along the field", 60):
        return RollResult(None, False)
    if plane.pilot_blocks_override():
        print("  The pilot's override switch is off: not flying the roll")
        return RollResult(None, False)

    throttle = throttle_us(plane.throttle_pct)
    plane.set_mode("FBWA")
    hold_end = plane.now() + entry.hold_s
    while plane.time_boot_s < hold_end:
        plane.override_channels({1: sticks[0], 2: sticks[1], sitl.THROTTLE_CHANNEL: throttle})
        plane.update(sitl.POLL_S)

    entry_alt, entry_bank, entry_pitch = plane.rel_alt, plane.roll, plane.pitch
    entry_speed, entry_pos = plane.airspeed, plane.pos
    entry_yaw, entry_roll = plane.yaw_rad, math.radians(plane.roll)
    min_alt, max_dist = entry_alt, plane.dist_home
    max_run = args.roll_length + 40
    # Center the sticks before ACRO: held entry sticks would be read as rate commands
    # (e.g. a 15 deg FBWA bank is 75 deg/s of roll in ACRO) until the policy's first step.
    # Don't wait for the mode change: the policy steps from now on, as the Lua script does.
    plane.override_channels({1: STICK_CENTER, 2: STICK_CENTER, 4: STICK_CENTER,
                             sitl.THROTTLE_CHANNEL: throttle})
    plane.m.set_mode("ACRO")
    mark(plane, START_TEXT)
    t0 = plane.now()
    plane.total_roll = 0.0
    seen = plane.attitude_count
    completed, reason, pilot, in_acro = False, "", False, False

    while True:
        plane.update(sitl.POLL_S)
        if plane.m.flightmode == "ACRO":
            in_acro = True
        elif in_acro or plane.time_boot_s - t0 > MODE_CHANGE_S:
            reason, pilot = f"mode is {plane.m.flightmode}, not ACRO", True
            break
        if plane.pilot_blocks_override():
            reason, pilot = "pilot's override switch is off", True
            break
        if time.time() - plane.attitude_wall > STALE_S:
            reason = "attitude telemetry stopped"
            break
        t_s = plane.time_boot_s - t0
        min_alt = min(min_alt, plane.rel_alt)
        max_dist = max(max_dist, plane.dist_home)
        if plane.fence_breached:
            reason = "fence breached"
            break
        if entry_alt - plane.rel_alt > MAX_ALT_LOSS_M:
            reason = f"lost more than {MAX_ALT_LOSS_M:.0f} m"
            break
        if t_s > args.trick_time:
            reason = f"roll took longer than {args.trick_time:.0f} s"
            break
        if entry_pos and plane.pos and distance_m(entry_pos, plane.pos) > max_run:
            reason = f"flew more than {max_run:.0f} m straight"
            break
        turned = math.radians(plane.total_roll)
        if abs(turned) >= DONE_TURN_RAD and abs(plane.roll) < DONE_BANK_DEG:
            completed = True
            break
        if plane.attitude_count == seen:
            continue                     # act once per new ATTITUDE
        seen = plane.attitude_count
        step_start = time.perf_counter()
        state = RollState(math.radians(plane.roll), math.radians(plane.pitch), *plane.rates,
                          plane.airspeed, plane.rel_alt - entry_alt, t_s, turned,
                          math.remainder(plane.yaw_rad - entry_yaw, math.tau), entry_roll)
        roll_r, pitch_r, yaw_r, thr = policy.act(state)
        plane.send(command((roll_r, pitch_r, yaw_r), thr, axes), axes)
        plane.step_start_s.append(step_start)
        plane.step_compute_s.append(time.perf_counter() - step_start)

    duration = plane.time_boot_s - t0
    mark(plane, FINISH_TEXT if completed else ABORT_TEXT)
    if pilot:
        plane.release()                  # the pilot (or a failsafe) has it: hands off
        print(f"  Policy stopped: {reason}. Overrides released.")
        return RollResult(t0, False)
    if completed:
        plane.set_mode("FBWA")           # sticks centered: FBWA levels the wings
        level_since = None
        end = plane.now() + 5
        while plane.time_boot_s < end:
            plane.override_channels({1: STICK_CENTER, 2: STICK_CENTER, 4: STICK_CENTER,
                                     sitl.THROTTLE_CHANNEL: throttle})
            plane.update(sitl.POLL_S)
            min_alt = min(min_alt, plane.rel_alt)
            if abs(plane.roll) < 8:
                level_since = level_since or plane.time_boot_s
                if plane.time_boot_s - level_since > LEVEL_HOLD_S:
                    break
            else:
                level_since = None
    else:
        print(f"  Aborting: {reason}, going home")
    plane.set_mode("RTL")
    plane.release()
    print(f"  entry {entry_speed:.1f} m/s, bank {entry_bank:+.0f} deg, pitch {entry_pitch:+.0f} deg;"
          f" exit bank {plane.roll:+.0f} deg")
    print(f"  roll {duration:.1f} s, entry alt {entry_alt:.1f} m, lowest {min_alt:.1f} m, "
          f"loss {entry_alt - min_alt:.1f} m")
    print(f"  total roll {plane.total_roll:+.0f} deg, farthest from home {max_dist:.0f} m")
    return RollResult(t0, completed and not plane.fence_breached)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sitl.add_field_args(p)
    p.add_argument("--policy", type=Path, default=DEFAULT_POLICY,
                   help="trained policy .npz from ml/train_bc.py (default data/models/roll_bc.npz)")
    p.add_argument("--rolls", type=int, default=1, help="number of rolls to fly")
    p.add_argument("--roll-length", type=float, default=ROLL_LENGTH_M,
                   help=f"straight-run limit is this + 40 m (default {ROLL_LENGTH_M:.0f})")
    p.add_argument("--hz", type=float, default=POLICY_HZ,
                   help=f"policy steps per second (telemetry rate, default {POLICY_HZ:g})")
    p.add_argument("--trick-time", type=float, default=10.0,
                   help="abort if the roll takes longer, s (default 10)")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    if not args.policy.exists():
        sys.exit(f"{args.policy} not found. Train one with ml/train_bc.py.")
    policy = Policy.load(args.policy)
    plane = PolicyPlane(args.connect)
    try:
        axes = acro.read_axes(plane)
        if not sitl.setup_field(plane, args):
            return
        plane.request_rates(args.hz)
        plane.find_override_switch()
        for i in range(args.rolls):
            print(f"Policy roll {i + 1} of {args.rolls}")
            if not policy_roll(plane, args, policy, axes).completed:
                break
            if i < args.rolls - 1:
                sitl.circling_home(plane, args.alt, args.radius, seconds=5)
        print("Done, plane is circling home in RTL")
    except KeyboardInterrupt:
        print("\nStopping: sending the plane home")
        plane.m.set_mode("RTL")
    finally:
        plane.release()
        print(timing_summary(plane.step_start_s, plane.step_compute_s))


if __name__ == "__main__":
    main()
