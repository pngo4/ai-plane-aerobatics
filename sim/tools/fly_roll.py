#!/usr/bin/env python3
"""Fly a Lua aerobatics maneuver in SITL without typing commands.

Takes off, climbs to the entry altitude and circles home in RTL. When the
plane's heading lines up with the field's long axis, it switches to FBWA,
triggers the trick switch (RC9), reports the roll status, then goes back
to RTL so the plane stays over the field. A rectangular geofence shaped like
the field (long side along --axis, centered on home) sends the plane back
(RTL) if it ever leaves the field, and stops any remaining rolls.

Needs SITL running with the aerobatics script and TRIK1 set up
(see baseline/README.md). Connects to SITL's spare MAVLink port, so
MAVProxy and Mission Planner can stay connected.

    python3 sim/tools/fly_roll.py                 # one roll
    python3 sim/tools/fly_roll.py --rolls 3       # three rolls
    ./aero maneuver bank-left                    # 90-degree left bank and recovery
    python3 sim/tools/fly_roll.py --alt 40 --radius 25 --speed 12 --roll-length 20
    python3 sim/tools/fly_roll.py --fence-length 300 --fence-width 160 --fence-shift 20

Ctrl+C at any time releases the trick switch and sends the plane home (RTL).
"""

import argparse
import math
import sys
import time

import sitl
from sitl import angle_diff, distance_m, wait_for

TRICK_CHANNEL = 9          # RC9_OPTION = 300 (trick activation)
SWITCH_CANCEL = 1000
SWITCH_READY = 1500
SWITCH_GO = 2000
FBWA_THROTTLE = 1450       # held only for the moment the plane is in FBWA before the trick
BANK_ANGLE_DEG = -90.0
BANK_PATH_M = 30.0
BANK_TOLERANCE_DEG = 10.0


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sitl.add_field_args(p)
    p.add_argument("--bank-left", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--roll-length", type=float, default=20.0,
                   help="distance flown during the roll, m (default 20)")
    p.add_argument("--rolls", type=int, default=1, help="number of rolls to fly")
    p.add_argument("--trick-time", type=float, default=15.0,
                   help="max seconds to wait for one roll to finish (default 15)")
    return p.parse_args()


class RollPlane(sitl.Plane):
    """sitl.Plane plus the Lua trick switch and its status messages."""

    def __init__(self, url: str, trick_name: str) -> None:
        self.trick_name = trick_name.lower()
        self.trick_done = False
        self.trick_started = False
        self.trick_aborted = False
        self.pilot_takeover = False
        super().__init__(url)

    def on_statustext(self, text: str) -> None:
        super().on_statustext(text)
        if text == f"trick 1 started ({self.trick_name})":
            self.trick_started = True
        if self.trick_started and text == f"finishing {self.trick_name}!":
            self.trick_done = True
        if "trick aborted" in text:
            self.trick_aborted = True

    def override(self, trick: int = 0, throttle: int | None = None) -> None:
        """Override channel 9 (and optionally throttle); leave every other channel alone."""
        channels = {TRICK_CHANNEL: trick}
        if throttle is not None:
            channels[sitl.THROTTLE_CHANNEL] = throttle
        super().override(channels)

    def release(self) -> None:
        # MAVLink uses different release values for channels 1–8 and 9–18.
        super().override({sitl.THROTTLE_CHANNEL: 0, TRICK_CHANNEL: 65534})


def fly_trick(plane: RollPlane, args: argparse.Namespace) -> bool:
    """Line up with the field axis, trigger the trick, and check recovery."""
    plane.trick_done = False
    plane.trick_started = False
    plane.trick_aborted = False

    # Arm the switch in the middle position while still circling in RTL
    for _ in range(10):
        plane.override(SWITCH_READY)
        plane.update(0.2)

    def aligned() -> bool:
        return min(angle_diff(plane.heading, args.axis),
                   angle_diff(plane.heading, args.axis + 180)) < 15

    if not wait_for(plane, lambda: plane.fence_breached or plane.m.flightmode != "RTL"
                    or aligned(), "heading along the field", 60):
        return False
    if plane.fence_breached:
        return False
    if plane.m.flightmode != "RTL":
        plane.pilot_takeover = True
        return False

    plane.set_mode("FBWA")
    if plane.m.flightmode != "FBWA":
        return False
    # Give FBWA a moment to level the wings, so the roll starts from level flight
    level_end = time.time() + 0.5
    while time.time() < level_end:
        plane.override(SWITCH_READY, FBWA_THROTTLE)
        plane.update(0.1)

    if plane.fence_breached:
        return False
    if plane.m.flightmode != "FBWA":
        plane.pilot_takeover = True
        return False
    if args.bank_left and not (abs(plane.rel_alt - args.alt) <= 3
                          and abs(plane.airspeed - args.speed) <= 2
                          and aligned() and abs(plane.roll) < 15 and abs(plane.pitch) < 15):
        print(f"Left bank entry outside limits: {plane.rel_alt:.1f} m above home, "
              f"{plane.airspeed:.1f} m/s, heading {plane.heading} deg, "
              f"bank {plane.roll:+.0f} deg, pitch {plane.pitch:+.0f} deg")
        return False

    entry_alt = plane.rel_alt
    entry_bank = plane.roll
    min_alt = entry_alt
    total_roll = 0.0
    last_roll = plane.roll
    max_dist = plane.dist_home
    level_since = None
    entry_pos = plane.pos
    max_run = 60 if args.bank_left else args.roll_length + 40
    fired = time.time()
    peak_left_bank_deg = 0.0
    recovered = False

    end = time.time() + args.trick_time
    while time.time() < end and not plane.fence_breached:
        if plane.m.flightmode != "FBWA":
            plane.pilot_takeover = True
            break
        if plane.trick_aborted:
            print("  Lua aborted the maneuver")
            break
        # Don't let the plane fly a long straight line if the trick never
        # starts or runs long: go home instead of hitting the fence.
        if not plane.trick_started and time.time() - fired > 1.5:
            print("  Trick did not start, going home")
            break
        if entry_pos and plane.pos and distance_m(entry_pos, plane.pos) > max_run:
            print(f"  Flew more than {max_run:.0f} m straight, going home")
            break
        plane.override(SWITCH_GO, FBWA_THROTTLE)
        plane.update(0.1)
        if plane.m.flightmode != "FBWA":
            plane.pilot_takeover = True
            break
        d = plane.roll - last_roll
        if d > 180:
            d -= 360
        elif d < -180:
            d += 360
        total_roll += d
        last_roll = plane.roll
        min_alt = min(min_alt, plane.rel_alt)
        max_dist = max(max_dist, plane.dist_home)
        if args.bank_left and plane.trick_started:
            peak_left_bank_deg = min(peak_left_bank_deg, plane.roll)
            if peak_left_bank_deg < BANK_ANGLE_DEG - BANK_TOLERANCE_DEG:
                print("  Left bank exceeded the allowed angle")
                break
        # "Finishing" arrives before recovery. Wait for level flight.
        if plane.trick_done:
            if abs(plane.roll) < 8 and (not args.bank_left or abs(plane.pitch) < 12):
                level_since = level_since or time.time()
                if time.time() - level_since > 1.0:
                    recovered = True
                    break
            else:
                level_since = None

    print(f"  entry bank {entry_bank:+.0f} deg, exit bank {plane.roll:+.0f} deg")
    print(f"  entry alt {entry_alt:.1f} m, lowest {min_alt:.1f} m, "
          f"loss {entry_alt - min_alt:.1f} m")
    if args.bank_left:
        print(f"  peak left bank {peak_left_bank_deg:+.1f} deg")
    else:
        print(f"  total roll {total_roll:+.0f} deg")
    print(f"  farthest from home {max_dist:.0f} m")
    if plane.fence_breached:
        print("  Fence breached during the maneuver, stopping here.")
        return False
    bank_verified = abs(peak_left_bank_deg - BANK_ANGLE_DEG) <= BANK_TOLERANCE_DEG
    return recovered and not plane.trick_aborted and (not args.bank_left or bank_verified)


def setup_aerobatics(plane: RollPlane, args: argparse.Namespace) -> None:
    """Make sure scripting and the selected trick on RC9 are set up.

    Does the one-time parameter steps from baseline/README.md, with the
    reboots in between, only for the parts that are missing.
    """
    configured_roll = (not args.bank_left and plane.get_param("TRIK1_ID") == 7
                       and plane.get_param("RC9_OPTION") == 300)
    if plane.m.motors_armed() and not configured_roll:
        sys.exit("The aerobatics parameters are missing and the plane is armed. "
                 "Land and disarm, then run this again.")
    if not configured_roll:
        enable_aerobatics(plane)
    # Straight Flight ramps into the requested bank, then rolls back to level.
    params = {"TRIK1_ID": 13 if args.bank_left else 7,
              "TRIK1_ARG1": BANK_PATH_M if args.bank_left else args.roll_length,
              "TRIK1_ARG2": BANK_ANGLE_DEG if args.bank_left else 1,
              "RC9_OPTION": 300, "RC10_OPTION": 301}
    for name, value in params.items():
        actual = plane.get_param(name)
        if actual is None or not math.isclose(actual, value, rel_tol=1e-6):
            plane.set_param(name, value)
            actual = plane.get_param(name)
            if actual is None or not math.isclose(actual, value, rel_tol=1e-6):
                sys.exit(f"Could not set {name} to {value}. Check the SITL console.")
    print("  aerobatics ready")


def enable_aerobatics(plane: RollPlane) -> None:
    """Enable scripting and expose the parameters for a single trick slot."""
    print("Setting up the aerobatics script parameters")
    if plane.get_param("SCR_ENABLE") != 1:
        plane.set_param("SCR_ENABLE", 1)
        plane.set_param("SCR_HEAP_SIZE", 300000)
        plane.set_param("SCR_VM_I_COUNT", 200000)
        print("  scripting on, rebooting")
        plane.reboot()
    trik_enable = plane.wait_param("TRIK_ENABLE")
    if trik_enable is None:
        sys.exit("plane_aerobatics.lua didn't load. Run ./aero setup and restart SITL.")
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


def main() -> None:
    args = parse_args()
    name = "Straight Flight" if args.bank_left else "Axial Roll"
    plane = RollPlane(args.connect, name)
    if args.bank_left and plane.m.motors_armed():
        sys.exit("Start the FT 3D simulator disarmed before running the left bank.")

    flight_setup_started = False
    try:
        setup_aerobatics(plane, args)
        flight_setup_started = True
        if not sitl.setup_field(plane, args):
            sys.exit("Could not establish the RTL entry circle.")

        count = 1 if args.bank_left else args.rolls
        for i in range(count):
            print(f"{name} {i + 1} of {count}")
            if not fly_trick(plane, args):
                sys.exit(f"{name} did not complete with a verified recovery.")
            plane.override(SWITCH_READY)
            plane.set_mode("RTL")
            plane.release()
            if plane.m.flightmode != "RTL":
                sys.exit("Autopilot did not confirm RTL.")
            if i < count - 1 and not sitl.circling_home(plane, args.alt, args.radius, seconds=5):
                sys.exit("Could not re-establish the RTL entry circle.")

        print("Done, plane is circling home in RTL")
    except KeyboardInterrupt:
        sys.exit("\nStopping: cancelling the maneuver")
    finally:
        if flight_setup_started:
            try:
                if plane.m.motors_armed() and plane.m.flightmode != "RTL" and not plane.pilot_takeover:
                    plane.override(SWITCH_CANCEL)
                    plane.set_mode("RTL")
            finally:
                plane.release()


if __name__ == "__main__":
    main()
