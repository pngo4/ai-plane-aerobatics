#!/usr/bin/env python3
"""Fly the Lua aerobatics roll in SITL without typing commands.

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
    python3 sim/tools/fly_roll.py --alt 40 --radius 25 --speed 12 --roll-length 20
    python3 sim/tools/fly_roll.py --fence-length 300 --fence-width 160 --fence-shift 20

Ctrl+C at any time releases the trick switch and sends the plane home (RTL).
"""

import argparse
import sys
import time

import sitl
from sitl import angle_diff, distance_m, wait_for

TRICK_CHANNEL = 9          # RC9_OPTION = 300 (trick activation)
SWITCH_CANCEL = 1000
SWITCH_READY = 1500
SWITCH_GO = 2000
FBWA_THROTTLE = 1450       # held only for the moment the plane is in FBWA before the trick


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sitl.add_field_args(p)
    p.add_argument("--roll-length", type=float, default=20.0,
                   help="distance flown during the roll, m (default 20)")
    p.add_argument("--rolls", type=int, default=1, help="number of rolls to fly")
    p.add_argument("--trick-time", type=float, default=15.0,
                   help="max seconds to wait for one roll to finish (default 15)")
    return p.parse_args()


class RollPlane(sitl.Plane):
    """sitl.Plane plus the Lua trick switch and its status messages."""

    def __init__(self, url):
        self.trick_done = False
        self.trick_started = False
        super().__init__(url)

    def on_statustext(self, text):
        super().on_statustext(text)
        if "started" in text or text.startswith("starting"):
            self.trick_started = True
        if "finishing" in text or "trick aborted" in text:
            self.trick_done = True

    def override(self, trick=0, throttle=None):
        """Override channel 9 (and optionally throttle); leave every other channel alone."""
        channels = {TRICK_CHANNEL: trick}
        if throttle is not None:
            channels[sitl.THROTTLE_CHANNEL] = throttle
        super().override(channels)


def fly_roll(plane, args):
    """Line up with the field axis, fire the trick from FBWA, measure it, go back to RTL."""
    plane.fence_breached = False
    plane.trick_done = False
    plane.trick_started = False

    # Arm the switch in the middle position while still circling in RTL
    for _ in range(10):
        plane.override(SWITCH_READY)
        plane.update(0.2)

    if not wait_for(plane, lambda: min(angle_diff(plane.heading, args.axis),
                                       angle_diff(plane.heading, args.axis + 180)) < 15,
                    "heading along the field", 60):
        return False

    plane.set_mode("FBWA")
    # Give FBWA a moment to level the wings, so the roll starts from level flight
    level_end = time.time() + 0.5
    while time.time() < level_end:
        plane.override(SWITCH_READY, FBWA_THROTTLE)
        plane.update(0.1)

    entry_alt = plane.rel_alt
    entry_bank = plane.roll
    min_alt = entry_alt
    total_roll = 0.0
    last_roll = plane.roll
    max_dist = plane.dist_home
    level_since = None
    entry_pos = plane.pos
    max_run = args.roll_length + 40   # roll plus entry and recovery, m
    fired = time.time()

    end = time.time() + args.trick_time
    while time.time() < end and not plane.fence_breached:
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
        d = plane.roll - last_roll
        if d > 180:
            d -= 360
        elif d < -180:
            d += 360
        total_roll += d
        last_roll = plane.roll
        min_alt = min(min_alt, plane.rel_alt)
        max_dist = max(max_dist, plane.dist_home)
        # "Finishing" arrives before the roll is over: keep going until the
        # wings have been level for a second
        if plane.trick_done:
            if abs(plane.roll) < 8:
                level_since = level_since or time.time()
                if time.time() - level_since > 1.0:
                    break
            else:
                level_since = None

    plane.override(SWITCH_READY)
    plane.set_mode("RTL")
    plane.release()
    print(f"  entry bank {entry_bank:+.0f} deg, exit bank {plane.roll:+.0f} deg")
    print(f"  entry alt {entry_alt:.1f} m, lowest {min_alt:.1f} m, "
          f"loss {entry_alt - min_alt:.1f} m")
    print(f"  total roll {total_roll:+.0f} deg, farthest from home {max_dist:.0f} m")
    if plane.fence_breached:
        print("  Fence breached during the roll, stopping here.")
        return False
    return True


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
        plane.set_param("TRIK1_ARG1", args.roll_length)   # short roll so it stays over the field
        if not sitl.setup_field(plane, args):
            return

        for i in range(args.rolls):
            print(f"Roll {i + 1} of {args.rolls}")
            if not fly_roll(plane, args):
                break
            if i < args.rolls - 1:
                sitl.circling_home(plane, args.alt, args.radius, seconds=5)

        print("Done, plane is circling home in RTL")
    except KeyboardInterrupt:
        print("\nStopping: cancelling trick and sending the plane home")
        plane.override(SWITCH_CANCEL)
        plane.m.set_mode("RTL")
    finally:
        plane.release()


if __name__ == "__main__":
    main()
