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
import math
import sys
import time

from pymavlink import mavutil

TRICK_CHANNEL = 9          # RC9_OPTION = 300 (trick activation)
THROTTLE_CHANNEL = 3
SWITCH_CANCEL = 1000
SWITCH_READY = 1500
SWITCH_GO = 2000
FBWA_THROTTLE = 1450       # held only for the moment the plane is in FBWA before the trick


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--connect", default="tcp:127.0.0.1:5763",
                   help="MAVLink connection (default: SITL SERIAL2, tcp:127.0.0.1:5763)")
    p.add_argument("--alt", type=float, default=40.0,
                   help="entry altitude above home, m (default 40)")
    p.add_argument("--radius", type=float, default=25.0,
                   help="circle radius around home, m (default 25)")
    p.add_argument("--speed", type=float, default=12.0,
                   help="cruise airspeed, m/s (default 12, roughly a small foamie)")
    p.add_argument("--roll-length", type=float, default=20.0,
                   help="distance flown during the roll, m (default 20)")
    p.add_argument("--axis", type=float, default=120.0,
                   help="field long-axis heading, deg; rolls start along it or its reverse (default 120)")
    p.add_argument("--fence-length", type=float, default=300.0,
                   help="fence length along the field axis, m (default 300)")
    p.add_argument("--fence-width", type=float, default=160.0,
                   help="fence width across the field, m (default 160)")
    p.add_argument("--fence-shift", type=float, default=0.0,
                   help="move the fence along the axis, m; + = toward the --axis heading "
                        "(SE at ARC), - = the other way (default 0, centered on home)")
    p.add_argument("--rolls", type=int, default=1, help="number of rolls to fly")
    p.add_argument("--trick-time", type=float, default=15.0,
                   help="max seconds to wait for one roll to finish (default 15)")
    return p.parse_args()


class Plane:
    def __init__(self, url):
        print(f"Connecting to {url} ...")
        # ArduPilot only accepts RC overrides from the GCS system ID (SYSID_MYGCS, default 255)
        self.m = mavutil.mavlink_connection(url, source_system=255, autoreconnect=True)
        self.wait_vehicle()
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        self.rel_alt = 0.0
        self.roll = 0.0
        self.heading = 0.0
        self.dist_home = 0.0
        self.home = None
        self.home_from_ap = False
        self.prearm_ok = False
        self.fence_breached = False
        self.trick_done = False
        self.trick_started = False
        self.pos = None

    def wait_vehicle(self):
        """Wait for the autopilot's heartbeat (not another ground station's)."""
        while True:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=30)
            if hb is None:
                sys.exit("No heartbeat from SITL. Is it running?")
            if hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                self.m.target_system = hb.get_srcSystem()
                self.m.target_component = hb.get_srcComponent()
                print(f"Connected to system {self.m.target_system}")
                return

    def update(self, timeout=0.1):
        """Read pending messages and keep altitude, roll, heading and distance current."""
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
                    self.home = (lat, lon)  # until the autopilot reports its real home
                self.pos = (lat, lon)
                self.dist_home = distance_m(self.home, (lat, lon))
            elif t == "HOME_POSITION":
                self.home = (msg.latitude / 1e7, msg.longitude / 1e7)
                self.home_from_ap = True
            elif t == "ATTITUDE":
                self.roll = math.degrees(msg.roll)
            elif t == "VFR_HUD":
                self.heading = msg.heading
            elif t == "SYS_STATUS":
                self.prearm_ok = bool(msg.onboard_control_sensors_health
                                      & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
            elif t == "STATUSTEXT":
                print(f"  [plane] {msg.text}")
                text = msg.text.lower()
                if "fence breached" in text:
                    self.fence_breached = True
                if "started" in text or text.startswith("starting"):
                    self.trick_started = True
                if "finishing" in text or "trick aborted" in text:
                    self.trick_done = True

    def get_param(self, name, timeout=3):
        """Read one parameter; None if the autopilot doesn't have it."""
        self.m.param_fetch_one(name)
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is not None and msg.param_id == name:
                return msg.param_value
        return None

    def set_param(self, name, value):
        self.m.param_set_send(name, value)
        time.sleep(0.2)

    def reboot(self):
        """Reboot the autopilot and wait until it is back."""
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                                     0, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(5)
        while self.m.recv_match(blocking=False) is not None:
            pass  # drop messages from before the reboot
        self.wait_vehicle()
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    def wait_param(self, name, timeout=20):
        """Poll for a parameter that a Lua script creates after boot."""
        end = time.time() + timeout
        while time.time() < end:
            value = self.get_param(name, timeout=2)
            if value is not None:
                return value
        return None

    def set_mode(self, mode):
        self.m.set_mode(mode)
        for _ in range(50):
            self.update(0.1)
            if self.m.flightmode == mode:
                return
        print(f"Warning: mode is {self.m.flightmode}, wanted {mode}")

    def override(self, trick=0, throttle=None):
        """Override channel 9 (and optionally throttle); leave every other channel alone."""
        ignore = 65535  # UINT16_MAX = ignore for channels 1-8; 0 = ignore for 9-18
        chans = [ignore] * 8 + [0] * 10
        chans[TRICK_CHANNEL - 1] = trick
        if throttle is not None:
            chans[THROTTLE_CHANNEL - 1] = throttle
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *chans)

    def arm(self, timeout_s=120.0):
        """Arm once pre-arm checks pass; SITL needs about a minute after boot for GPS and EKF."""
        if not self.prearm_ok:
            print("Waiting for pre-arm checks (GPS and EKF settle about a minute after SITL starts)")
        end = time.time() + timeout_s
        next_try = 0.0
        while time.time() < end:
            if self.m.motors_armed():
                return True
            if self.prearm_ok and time.time() >= next_try:
                self.m.arducopter_arm()
                next_try = time.time() + 3.0   # retry: a check can still fail right after the bit sets
            self.update(0.2)
        return False

    def get_home(self):
        """Ask the autopilot for its home position (needed to place the fence)."""
        for _ in range(10):
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_GET_HOME_POSITION,
                                         0, 0, 0, 0, 0, 0, 0, 0)
            self.update(0.5)
            if self.home_from_ap:
                return True
        return False

    def upload_fence(self, points):
        """Send an inclusion polygon (list of (lat, lon)) with the mission protocol."""
        fence = mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        ts, tc = self.m.target_system, self.m.target_component
        self.m.mav.mission_count_send(ts, tc, len(points), fence)
        deadline = time.time() + 15
        while time.time() < deadline:
            msg = self.m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                                    blocking=True, timeout=1)
            if msg is None or getattr(msg, "mission_type", 0) != fence:
                continue
            if msg.get_type() == "MISSION_ACK":
                return msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
            lat, lon = points[msg.seq]
            self.m.mav.mission_item_int_send(
                ts, tc, msg.seq, mavutil.mavlink.MAV_FRAME_GLOBAL,
                mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                0, 1, len(points), 0, 0, 0,
                int(lat * 1e7), int(lon * 1e7), 0, fence)
        return False

    def release(self):
        chans = [0] * 18
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *chans)


def distance_m(a, b):
    """Flat-earth distance between two (lat, lon) points, fine over a field."""
    dlat = math.radians(b[0] - a[0])
    dlon = math.radians(b[1] - a[1]) * math.cos(math.radians(a[0]))
    return 6371000.0 * math.hypot(dlat, dlon)


def offset(origin, north, east):
    """(lat, lon) of a point north/east metres from origin (flat earth)."""
    lat = origin[0] + math.degrees(north / 6371000.0)
    lon = origin[1] + math.degrees(east / (6371000.0 * math.cos(math.radians(origin[0]))))
    return lat, lon


def field_rectangle(home, axis, length, width, shift):
    """Corners of a length x width rectangle along the axis heading, centered on home + shift."""
    a = math.radians(axis)
    along = (math.cos(a), math.sin(a))      # (north, east) unit vector along the field
    across = (-math.sin(a), math.cos(a))    # 90 deg to the right of it
    corners = []
    for s_along, s_across in [(1, 1), (1, -1), (-1, -1), (-1, 1)]:
        d_along = shift + s_along * length / 2
        d_across = s_across * width / 2
        north = d_along * along[0] + d_across * across[0]
        east = d_along * along[1] + d_across * across[1]
        corners.append(offset(home, north, east))
    return corners


def angle_diff(a, b):
    return abs((a - b + 180) % 360 - 180)


def wait_for(plane, cond, label, timeout):
    start = time.time()
    while time.time() - start < timeout:
        plane.update(0.2)
        if cond():
            return True
    print(f"Timed out waiting for {label}")
    return False


def circling_home(plane, args, seconds=8):
    """Wait until RTL has the plane circling home at the entry altitude for a few seconds."""
    steady_since = None
    start = time.time()
    while time.time() - start < 180:
        plane.update(0.2)
        ok = (plane.rel_alt > args.alt - 3 and plane.dist_home < args.radius * 1.6)
        if ok:
            steady_since = steady_since or time.time()
            if time.time() - steady_since > seconds:
                return True
        else:
            steady_since = None
    print("Timed out waiting for the plane to circle home")
    return False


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
    plane = Plane(args.connect)

    setup_aerobatics(plane)

    try:
        print("Setting parameters")
        plane.set_param("WP_LOITER_RAD", args.radius)
        plane.set_param("RTL_RADIUS", args.radius)
        plane.set_param("RTL_ALTITUDE", args.alt)         # m (Plane 4.5+)
        plane.set_param("ALT_HOLD_RTL", args.alt * 100)   # cm (older name, ignored if absent)
        plane.set_param("AIRSPEED_CRUISE", args.speed)    # m/s (Plane 4.5+)
        plane.set_param("TRIM_ARSPD_CM", args.speed * 100)  # cm/s (older name, ignored if absent)
        plane.set_param("TRIK1_ARG1", args.roll_length)   # short roll so it stays over the field
        plane.set_param("TKOFF_ALT", 15)                  # short climb, then RTL takes over
        plane.set_param("TKOFF_DIST", 20)                 # stay near home during takeoff (default 200 m)
        plane.set_param("TKOFF_THR_MAX", 70)              # gentler climb, so the turn back home is tighter

        print(f"Setting a {args.fence_length:.0f} x {args.fence_width:.0f} m fence along the field")
        if not plane.get_home():
            sys.exit("Autopilot did not report a home position, so the fence can't be placed.")
        plane.set_param("FENCE_ENABLE", 0)                # off while the polygon is replaced
        corners = field_rectangle(plane.home, args.axis, args.fence_length,
                                  args.fence_width, args.fence_shift)
        if not plane.upload_fence(corners):
            sys.exit("Fence upload was not accepted. Check the SITL console.")
        plane.set_param("FENCE_TYPE", 5)                  # max altitude + polygon
        plane.set_param("FENCE_ALT_MAX", 120)             # 400 ft
        plane.set_param("FENCE_ACTION", 1)                # breach -> RTL
        plane.set_param("FENCE_ENABLE", 1)

        if not plane.m.motors_armed():
            print("Taking off")
            plane.set_mode("TAKEOFF")
            if not plane.arm():
                sys.exit("Could not arm. Check the SITL console for the pre-arm message.")
            wait_for(plane, lambda: plane.rel_alt > 8, "liftoff", 60)

        print(f"Climbing to {args.alt:.0f} m and circling home")
        plane.set_mode("RTL")
        if not circling_home(plane, args):
            return

        for i in range(args.rolls):
            print(f"Roll {i + 1} of {args.rolls}")
            if not fly_roll(plane, args):
                break
            if i < args.rolls - 1:
                circling_home(plane, args, seconds=5)

        print("Done, plane is circling home in RTL")
    except KeyboardInterrupt:
        print("\nStopping: cancelling trick and sending the plane home")
        plane.override(SWITCH_CANCEL)
        plane.m.set_mode("RTL")
    finally:
        plane.release()


if __name__ == "__main__":
    main()
