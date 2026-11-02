#!/usr/bin/env python3
"""Fly the Lua aerobatics roll in SITL without typing commands.

Takes off, climbs to the entry altitude over home, switches to LOITER,
fires the trick switch (RC9) and reports how the roll went. A geofence
around home sends the plane back (RTL) if it ever leaves the field.

Needs SITL running with the aerobatics script and TRIK1 set up
(see baseline/README.md). Connects to SITL's spare MAVLink port, so
MAVProxy and Mission Planner can stay connected.

    python3 sim/tools/fly_roll.py                 # one roll
    python3 sim/tools/fly_roll.py --rolls 3       # three rolls
    python3 sim/tools/fly_roll.py --alt 40 --radius 35

Ctrl+C at any time releases the trick switch and sends the plane home (RTL).
"""

import argparse
import math
import sys
import time

from pymavlink import mavutil

TRICK_CHANNEL = 9          # RC9_OPTION = 300 (trick activation)
SWITCH_CANCEL = 1000
SWITCH_READY = 1500
SWITCH_GO = 2000


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--connect", default="tcp:127.0.0.1:5763",
                   help="MAVLink connection (default: SITL SERIAL2, tcp:127.0.0.1:5763)")
    p.add_argument("--alt", type=float, default=40.0,
                   help="entry altitude above home, m (default 40)")
    p.add_argument("--radius", type=float, default=35.0,
                   help="loiter radius, m (default 35)")
    p.add_argument("--fence", type=float, default=100.0,
                   help="geofence radius around home, m; breach = RTL (default 100)")
    p.add_argument("--rolls", type=int, default=1, help="number of rolls to fly")
    p.add_argument("--trick-time", type=float, default=12.0,
                   help="seconds to hold the switch per roll (default 12)")
    return p.parse_args()


class Plane:
    def __init__(self, url):
        print(f"Connecting to {url} ...")
        # ArduPilot only accepts RC overrides from the GCS system ID (SYSID_MYGCS, default 255)
        self.m = mavutil.mavlink_connection(url, source_system=255)
        self.m.wait_heartbeat()
        print(f"Connected to system {self.m.target_system}")
        # 10 Hz of everything is plenty for monitoring
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        self.rel_alt = 0.0
        self.roll = 0.0
        self.dist_home = 0.0
        self.home = None

    def update(self, timeout=0.1):
        """Read pending messages and keep altitude, roll and distance current."""
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(blocking=True, timeout=0.05)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "GLOBAL_POSITION_INT":
                self.rel_alt = msg.relative_alt / 1000.0
                lat, lon = msg.lat / 1e7, msg.lon / 1e7
                if self.home is None:
                    self.home = (lat, lon)
                self.dist_home = distance_m(self.home, (lat, lon))
            elif t == "HOME_POSITION":
                self.home = (msg.latitude / 1e7, msg.longitude / 1e7)
            elif t == "ATTITUDE":
                self.roll = math.degrees(msg.roll)
            elif t == "STATUSTEXT":
                print(f"  [plane] {msg.text}")

    def set_param(self, name, value):
        self.m.param_set_send(name, value)
        time.sleep(0.2)

    def set_mode(self, mode):
        self.m.set_mode(mode)
        for _ in range(50):
            self.update(0.1)
            if self.m.flightmode == mode:
                return
        print(f"Warning: mode is {self.m.flightmode}, wanted {mode}")

    def trick_switch(self, pwm):
        """Override only channel 9; every other channel is left alone (0 = ignore for ch9-18)."""
        ignore = 65535  # UINT16_MAX = ignore for channels 1-8
        chans = [ignore] * 8 + [0] * 10
        chans[TRICK_CHANNEL - 1] = pwm
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *chans)

    def release_switch(self):
        chans = [0] * 18
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *chans)


def distance_m(a, b):
    """Flat-earth distance between two (lat, lon) points, fine over a field."""
    dlat = math.radians(b[0] - a[0])
    dlon = math.radians(b[1] - a[1]) * math.cos(math.radians(a[0]))
    return 6371000.0 * math.hypot(dlat, dlon)


def wait_for(plane, cond, label, timeout):
    start = time.time()
    while time.time() - start < timeout:
        plane.update(0.2)
        if cond():
            return True
    print(f"Timed out waiting for {label}")
    return False


def settle(plane, seconds):
    """Keep reading messages for a while without expecting anything."""
    end = time.time() + seconds
    while time.time() < end:
        plane.update(0.2)


def hold_switch(plane, pwm, seconds):
    """Keep sending the override (it times out after RC_OVERRIDE_TIME otherwise)."""
    end = time.time() + seconds
    while time.time() < end:
        plane.trick_switch(pwm)
        plane.update(0.2)


def fly_roll(plane, trick_time):
    """Fire the trick and measure total roll angle and altitude loss."""
    hold_switch(plane, SWITCH_READY, 2)
    entry_alt = plane.rel_alt
    min_alt = entry_alt
    total_roll = 0.0
    last_roll = plane.roll
    max_dist = plane.dist_home

    end = time.time() + trick_time
    while time.time() < end:
        plane.trick_switch(SWITCH_GO)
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

    hold_switch(plane, SWITCH_READY, 1)
    print(f"  entry alt {entry_alt:.1f} m, lowest {min_alt:.1f} m, "
          f"loss {entry_alt - min_alt:.1f} m")
    print(f"  total roll {total_roll:+.0f} deg, farthest from home {max_dist:.0f} m")


def main():
    args = parse_args()
    plane = Plane(args.connect)

    try:
        print("Setting parameters")
        plane.set_param("WP_LOITER_RAD", args.radius)
        plane.set_param("RTL_ALTITUDE", args.alt)         # m (Plane 4.5+)
        plane.set_param("ALT_HOLD_RTL", args.alt * 100)   # cm (older name, ignored if absent)
        plane.set_param("TRIK1_ARG1", 30)                 # shorter roll so it stays over the field
        plane.set_param("TKOFF_ALT", 15)                  # short climb, then RTL takes over
        plane.set_param("TKOFF_DIST", 40)                 # stay near home during takeoff (default 200 m)
        plane.set_param("FENCE_TYPE", 3)                  # max altitude + circle
        plane.set_param("FENCE_RADIUS", args.fence)
        plane.set_param("FENCE_ALT_MAX", 120)             # 400 ft
        plane.set_param("FENCE_ACTION", 1)                # breach -> RTL
        plane.set_param("FENCE_ENABLE", 1)

        if not plane.m.motors_armed():
            print("Taking off")
            plane.set_mode("TAKEOFF")
            plane.m.arducopter_arm()
            if not wait_for(plane, plane.m.motors_armed, "arming", 30):
                sys.exit("Could not arm. Check the SITL console for the pre-arm message.")
            wait_for(plane, lambda: plane.rel_alt > 10, "liftoff", 60)

        print(f"Climbing to {args.alt:.0f} m over home")
        plane.set_mode("RTL")
        # LOITER circles wherever the plane is when it switches, so wait until
        # RTL has it circling close to home before switching
        wait_for(plane, lambda: plane.rel_alt > args.alt - 2 and plane.dist_home < args.radius * 1.3,
                 "entry altitude over home", 180)

        plane.set_mode("LOITER")
        settle(plane, 8)  # a few seconds of steady circling

        for i in range(args.rolls):
            print(f"Roll {i + 1} of {args.rolls}")
            fly_roll(plane, args.trick_time)
            settle(plane, 5)

        print("Done, plane is loitering over home")
    except KeyboardInterrupt:
        print("\nStopping: cancelling trick and sending the plane home")
        plane.trick_switch(SWITCH_CANCEL)
        plane.m.set_mode("RTL")
    finally:
        plane.release_switch()


if __name__ == "__main__":
    main()
