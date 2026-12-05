#!/usr/bin/env python3
"""Fly the Lua aerobatics roll in SITL without typing commands.

Takes off, climbs to the entry altitude and circles home in RTL. When the
plane's heading lines up with the field's long axis, it switches to FBWA,
holds the entry attitude (wings level by default) for a moment, triggers the
trick switch (RC9), reports the roll status, then goes back to RTL so the
plane stays over the field. A rectangular geofence shaped like the field (long
side along --axis, centered on home) sends the plane back (RTL) if it ever
leaves the field, and stops any remaining rolls.

Needs SITL running with the aerobatics script and TRIK1 set up
(see baseline/README.md). Connects to SITL's spare MAVLink port, so
MAVProxy and Mission Planner can stay connected. Timing uses the autopilot's
clock, so it also works with SITL's --speedup.

    python3 sim/tools/fly_roll.py                 # one roll
    python3 sim/tools/fly_roll.py --rolls 3       # three rolls
    python3 sim/tools/fly_roll.py --alt 40 --radius 25 --speed 12 --roll-length 25
    python3 sim/tools/fly_roll.py --fence-length 300 --fence-width 160 --fence-shift 20

Ctrl+C at any time releases the trick switch and sends the plane home (RTL).
"""

import argparse
from dataclasses import dataclass
import math
import sys

import sitl
from sitl import angle_diff, distance_m, wait_for

TRICK_CHANNEL = 9          # RC9_OPTION = 300 (trick activation)
AILERON_CHANNEL = 1
ELEVATOR_CHANNEL = 2
SWITCH_CANCEL = 1000
SWITCH_READY = 1500
SWITCH_GO = 2000
STICK_CENTER = 1500
MAX_RUN_M = 90.0           # straight-line limit from the entry: roll plus recovery, inside the field
ROLL_LENGTH_M = 25.0       # TRIK1_ARG1: roll in about 2 s; long enough to stay under ACRO_ROLL_RATE 540


@dataclass(frozen=True)
class Entry:
    """FBWA attitude held just before the trick switch."""
    bank_deg: float = 0.0     # + = right wing down
    pitch_deg: float = 0.0    # + = nose up
    hold_s: float = 0.5       # autopilot seconds in FBWA before the switch


@dataclass(frozen=True)
class StickLimits:
    """FBWA attitude at full stick (ROLL_LIMIT_DEG, PTCH_LIM_MAX_DEG, PTCH_LIM_MIN_DEG)."""
    roll_deg: float
    pitch_up_deg: float
    pitch_down_deg: float     # negative
    elevator_reversed: bool   # RC2_REVERSED


@dataclass(frozen=True)
class RollResult:
    fired_t_s: float | None   # autopilot time the switch went to go; None if never
    completed: bool           # the trick finished, no fence breach


def entry_sticks_us(entry: Entry, limits: StickLimits) -> tuple[int, int]:
    """(aileron, elevator) PWM that ask FBWA for the entry bank and pitch."""
    for name, value, lo, hi in (("bank", entry.bank_deg, -limits.roll_deg, limits.roll_deg),
                                ("pitch", entry.pitch_deg, limits.pitch_down_deg,
                                 limits.pitch_up_deg)):
        if not lo <= value <= hi:
            raise ValueError(f"entry {name} {value} deg is outside FBWA's {lo}..{hi} deg")
    aileron = entry.bank_deg / limits.roll_deg
    if entry.pitch_deg >= 0:
        elevator = entry.pitch_deg / limits.pitch_up_deg
    else:
        elevator = -entry.pitch_deg / limits.pitch_down_deg
    if limits.elevator_reversed:
        elevator = -elevator
    return round(STICK_CENTER + 500 * aileron), round(STICK_CENTER + 500 * elevator)


def hold_turn_deg(bank_deg: float, airspeed_m_s: float, hold_s: float) -> float:
    """Course change while holding bank_deg for hold_s in a level turn (+ = to the right)."""
    return math.degrees(9.81 * math.tan(math.radians(bank_deg)) / max(airspeed_m_s, 5.0) * hold_s)


def lined_up(plane, axis_deg: float, entry: Entry) -> bool:
    """Ground course within 10 deg of the field axis (either way), aimed off for the entry hold.

    Course, not heading: the roll is flown along the course, which a crosswind turns
    away from the heading. The banked hold turns the plane, so aim off by that turn.
    """
    aim = axis_deg - hold_turn_deg(entry.bank_deg, plane.airspeed, entry.hold_s)
    return min(angle_diff(plane.course, aim), angle_diff(plane.course, aim + 180)) < 10


def throttle_us(throttle_pct: float) -> int:
    """RC3 PWM for a throttle percentage (RC3 1000-2000 us)."""
    return round(1000 + 10 * min(max(throttle_pct, 0.0), 100.0))


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sitl.add_field_args(p)
    p.add_argument("--roll-length", type=float, default=ROLL_LENGTH_M,
                   help=f"distance flown during the roll, m (default {ROLL_LENGTH_M:.0f})")
    p.add_argument("--rolls", type=int, default=1, help="number of rolls to fly")
    p.add_argument("--trick-time", type=float, default=15.0,
                   help="max seconds to wait for one roll to finish (default 15)")
    args = p.parse_args()
    if not 10 <= args.roll_length <= MAX_RUN_M - 40:
        p.error(f"--roll-length must be 10-{MAX_RUN_M - 40:.0f} m (the roll and its recovery "
                f"must fit in {MAX_RUN_M:.0f} m)")
    return args


class RollPlane(sitl.Plane):
    """sitl.Plane plus the Lua trick switch, its status messages and the roll angle turned."""

    def __init__(self, url):
        self.trick_done = False
        self.trick_started = False
        self.total_roll = 0.0
        self._last_roll = None
        super().__init__(url)

    def on_attitude(self):
        if self._last_roll is not None:
            self.total_roll += (self.roll - self._last_roll + 180) % 360 - 180
        self._last_roll = self.roll

    def on_statustext(self, text):
        super().on_statustext(text)
        if "started" in text or text.startswith("starting"):
            self.trick_started = True
        if "finishing" in text or "trick aborted" in text:
            self.trick_done = True

    def override(self, trick=0, throttle=None, sticks=None):
        """Override channel 9, optionally throttle and (aileron, elevator); leave the rest alone."""
        channels = {TRICK_CHANNEL: trick}
        if throttle is not None:
            channels[sitl.THROTTLE_CHANNEL] = throttle
        if sticks is not None:
            channels[AILERON_CHANNEL], channels[ELEVATOR_CHANNEL] = sticks
        super().override(channels)

    def stick_limits(self):
        values = [self.get_param(n) for n in ("ROLL_LIMIT_DEG", "PTCH_LIM_MAX_DEG",
                                              "PTCH_LIM_MIN_DEG", "RC2_REVERSED")]
        if None in values:
            sys.exit("Could not read the FBWA limits (ROLL_LIMIT_DEG, PTCH_LIM_*, RC2_REVERSED)")
        return StickLimits(values[0], values[1], values[2], bool(values[3]))


def fly_roll(plane, args, entry=Entry(), limits=None):
    """Line up with the field axis, hold the entry in FBWA, fire the trick, go back to RTL.

    limits (from plane.stick_limits()) is needed for a banked or pitched entry.
    """
    plane.fence_breached = False
    plane.trick_done = False
    plane.trick_started = False
    level = entry.bank_deg == 0 and entry.pitch_deg == 0
    sticks = (STICK_CENTER, STICK_CENTER) if level else entry_sticks_us(entry, limits)

    # Arm the switch in the middle position while still circling in RTL
    plane.override(SWITCH_READY)
    plane.sleep(1.0)

    if not wait_for(plane, lambda: lined_up(plane, args.axis, entry), "course along the field", 60):
        return RollResult(None, False)

    throttle = throttle_us(plane.throttle_pct)   # keep RTL's throttle, so the speed holds
    plane.set_mode("FBWA")
    # Hold the entry attitude (level by default), so the roll starts from it
    hold_end = plane.now() + entry.hold_s
    while plane.time_boot_s < hold_end:
        plane.override(SWITCH_READY, throttle, sticks)
        plane.update(sitl.POLL_S)

    entry_alt = plane.rel_alt
    entry_bank = plane.roll
    entry_pitch = plane.pitch
    entry_speed = plane.airspeed
    min_alt = entry_alt
    plane.total_roll = 0.0
    max_dist = plane.dist_home
    level_since = None
    entry_pos = plane.pos
    fired = plane.now()

    while plane.time_boot_s - fired < args.trick_time and not plane.fence_breached:
        # Don't let the plane fly a long straight line if the trick never
        # starts or runs long: go home instead of hitting the fence.
        if not plane.trick_started and plane.time_boot_s - fired > 1.5:
            print("  Trick did not start, going home")
            break
        if entry_pos and plane.pos and distance_m(entry_pos, plane.pos) > MAX_RUN_M:
            print(f"  Flew more than {MAX_RUN_M:.0f} m straight, going home")
            break
        # Entry sticks until the script takes over (it ignores them), then centered
        # so FBWA levels the wings after it
        plane.override(SWITCH_GO, throttle,
                       (STICK_CENTER, STICK_CENTER) if plane.trick_started else sticks)
        plane.update(sitl.POLL_S)
        min_alt = min(min_alt, plane.rel_alt)
        max_dist = max(max_dist, plane.dist_home)
        # "Finishing" arrives before the roll is over: keep going until the
        # wings have been level for a second
        if plane.trick_done:
            if abs(plane.roll) < 8:
                level_since = level_since or plane.time_boot_s
                if plane.time_boot_s - level_since > 1.0:
                    break
            else:
                level_since = None

    plane.override(SWITCH_READY)
    plane.set_mode("RTL")
    plane.release()
    print(f"  entry {entry_speed:.1f} m/s, bank {entry_bank:+.0f} deg, pitch {entry_pitch:+.0f} deg;"
          f" exit bank {plane.roll:+.0f} deg")
    print(f"  entry alt {entry_alt:.1f} m, lowest {min_alt:.1f} m, "
          f"loss {entry_alt - min_alt:.1f} m")
    print(f"  total roll {plane.total_roll:+.0f} deg, farthest from home {max_dist:.0f} m")
    if plane.fence_breached:
        print("  Fence breached during the roll.")
    return RollResult(fired, plane.trick_done and not plane.fence_breached)


def setup_aerobatics(plane):
    """Make sure scripting and trick 1 (axial roll on RC9) are set up.

    Does the one-time parameter steps from baseline/README.md, with the
    reboots in between, only for the parts that are missing.
    """
    if plane.get_param("TRIK1_ID") == 7 and plane.get_param("RC9_OPTION") == 300:
        return
    if plane.m.motors_armed():
        sys.exit("The aerobatics parameters are missing and the plane is armed. "
                 "Land and disarm, then run this again.")
    print("Setting up the aerobatics script parameters (one time, a few reboots)")
    if plane.get_param("SCR_ENABLE") != 1:
        plane.set_param("SCR_ENABLE", 1)
        plane.set_param("SCR_HEAP_SIZE", 300000)
        plane.set_param("SCR_VM_I_COUNT", 200000)
        print("  scripting on, rebooting")
        plane.reboot()
    trik_enable = plane.wait_param("TRIK_ENABLE")
    if trik_enable is None:
        # The script makes this parameter when it loads.
        sys.exit("plane_aerobatics.lua didn't load. It must be in ArduPlane/scripts/ next to\n"
                 "where SITL is started: run ./aero setup, and start SITL with ./aero sim.")
    if trik_enable != 1:
        plane.set_param("TRIK_ENABLE", 1)
        print("  tricks on, rebooting")
        plane.reboot()
    if plane.wait_param("TRIK_COUNT") != 1:
        plane.set_param("TRIK_COUNT", 1)
        print("  one trick slot, rebooting")
        plane.reboot()
    if plane.wait_param("TRIK1_ID") is None:
        sys.exit("TRIK1_ID didn't appear after the reboot. Check the SITL console.")
    plane.set_param("TRIK1_ID", 7)        # axial roll
    plane.set_param("TRIK1_ARG2", 1)      # one roll per trick
    plane.set_param("RC9_OPTION", 300)    # trick switch
    plane.set_param("RC10_OPTION", 301)   # trick selector
    if plane.get_param("TRIK1_ID") != 7:
        sys.exit("Could not set TRIK1_ID. Check the SITL console.")
    print("  aerobatics ready")


def main():
    args = parse_args()
    plane = RollPlane(args.connect)

    setup_aerobatics(plane)

    try:
        plane.set_param("TRIK1_ARG1", args.roll_length)   # sets the roll rate (and fits the field)
        if not sitl.setup_field(plane, args):
            return

        for i in range(args.rolls):
            print(f"Roll {i + 1} of {args.rolls}")
            if not fly_roll(plane, args).completed:
                break
            if i < args.rolls - 1:
                sitl.circling_home(plane, args.alt, args.radius, seconds=5)

        print("Done, plane is circling home in RTL")
    except KeyboardInterrupt:
        print("\nStopping: canceling trick and sending the plane home")
        plane.override(SWITCH_CANCEL)
        plane.m.set_mode("RTL")
    finally:
        plane.release()


if __name__ == "__main__":
    main()
