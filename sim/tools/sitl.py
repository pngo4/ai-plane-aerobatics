"""Shared SITL flight setup: connect, arm, take off, field geofence, circle home.

Used by the scripts that fly the plane in SITL (e.g. fly_roll.py). A script adds
the shared options, then one call gets the plane circling home inside the fence:

    import argparse
    import sitl

    parser = argparse.ArgumentParser()
    sitl.add_field_args(parser)
    args = parser.parse_args()
    plane = sitl.Plane(args.connect)
    try:
        if sitl.setup_field(plane, args):
            ...                          # fly something, then plane.set_mode("RTL")
    except KeyboardInterrupt:
        plane.m.set_mode("RTL")
    finally:
        plane.release()
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Callable

from pymavlink import mavutil

THROTTLE_CHANNEL = 3
STALL_S = 15.0   # wall seconds without a message from SITL before giving up
POLL_S = 0.01    # wall seconds per update() in waits: about one message, so a condition is
                 # seen within one stream period (0.1 s of flight) even at --speedup 8


class Plane:
    """MAVLink connection to SITL that keeps the latest position, attitude and status.

    Timing uses the autopilot's clock (time_boot_s), so scripts behave the same
    when SITL runs faster than real time (--speedup).
    """

    def __init__(self, url: str) -> None:
        print(f"Connecting to {url} ...")
        # ArduPilot only accepts RC overrides from the GCS system ID (SYSID_MYGCS, default 255)
        self.m = mavutil.mavlink_connection(url, source_system=255, autoreconnect=True)
        self.wait_vehicle()
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        self.rel_alt = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.heading = 0.0
        self.course = 0.0         # ground course, deg (where the plane is going, wind included)
        self.airspeed = 0.0       # m/s
        self.throttle_pct = 0.0
        self.time_boot_s = 0.0    # autopilot clock
        self.last_msg_wall = time.time()
        self.dist_home = 0.0
        self.home = None
        self.home_from_ap = False
        self.prearm_ok = False
        self.fence_breached = False
        self.pos = None
        self.rc_us: list[int] = []   # RC inputs from the receiver (RC_CHANNELS), channel 1 first

    def wait_vehicle(self) -> None:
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

    def update(self, timeout: float = 0.1) -> None:
        """Read pending messages and keep altitude, roll, heading and distance current."""
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(blocking=True, timeout=0.05)
            if msg is None:
                if time.time() - self.last_msg_wall > STALL_S:
                    sys.exit(f"No MAVLink messages from SITL for {STALL_S:.0f} s. Did it stop?")
                continue
            self.last_msg_wall = time.time()
            t = msg.get_type()
            if t == "GLOBAL_POSITION_INT":
                self.rel_alt = msg.relative_alt / 1000.0
                lat, lon = msg.lat / 1e7, msg.lon / 1e7
                if self.home is None:
                    self.home = (lat, lon)  # until the autopilot reports its real home
                self.pos = (lat, lon)
                self.dist_home = distance_m(self.home, (lat, lon))
                if math.hypot(msg.vx, msg.vy) > 100:   # cm/s; no course when nearly still
                    self.course = math.degrees(math.atan2(msg.vy, msg.vx)) % 360
            elif t == "HOME_POSITION":
                self.home = (msg.latitude / 1e7, msg.longitude / 1e7)
                self.home_from_ap = True
            elif t == "ATTITUDE":
                self.roll = math.degrees(msg.roll)
                self.pitch = math.degrees(msg.pitch)
                self.time_boot_s = msg.time_boot_ms / 1000.0
                self.on_attitude()
            elif t == "VFR_HUD":
                self.heading = msg.heading
                self.airspeed = msg.airspeed
                self.throttle_pct = msg.throttle
            elif t == "SYS_STATUS":
                self.prearm_ok = bool(msg.onboard_control_sensors_health
                                      & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
            elif t == "RC_CHANNELS":
                self.rc_us = [getattr(msg, f"chan{i}_raw") for i in range(1, msg.chancount + 1)]
            elif t == "STATUSTEXT":
                print(f"  [plane] {msg.text}")
                self.on_statustext(msg.text.lower())

    def on_attitude(self) -> None:
        """Called after each ATTITUDE message. Subclasses track what they need."""

    def on_statustext(self, text: str) -> None:
        """Handle one lowercased STATUSTEXT. Subclasses add their own messages."""
        if "fence breached" in text:
            self.fence_breached = True

    def get_param(self, name: str, timeout: float = 3) -> float | None:
        """Read one parameter; None if the autopilot doesn't have it.

        The request is repeated every second: an autopilot still booting may drop it.
        """
        end = time.time() + timeout
        while time.time() < end:
            self.m.param_fetch_one(name)
            resend = min(end, time.time() + 1.0)
            while time.time() < resend:
                msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
                if msg is not None and msg.param_id == name:
                    return msg.param_value
        return None

    def set_param(self, name: str, value: float) -> None:
        self.m.param_set_send(name, value)
        time.sleep(0.2)

    def ensure_param(self, name: str, value: float, tol: float = 1e-4) -> None:
        """Set a parameter and read it back; exit if the autopilot didn't take it."""
        for _ in range(3):
            self.set_param(name, value)
            got = self.get_param(name)
            if got is not None and abs(got - value) <= tol * max(1.0, abs(value)):
                return
        sys.exit(f"Could not set {name} to {value} (autopilot has {got})")

    def now(self) -> float:
        """Autopilot time, s since boot (waits for the first ATTITUDE if needed)."""
        while self.time_boot_s == 0.0:
            self.update(POLL_S)
        return self.time_boot_s

    def sleep(self, seconds: float) -> None:
        """Keep reading messages for this many seconds of autopilot time."""
        end = self.now() + seconds
        while self.time_boot_s < end:
            self.update(POLL_S)

    def reboot(self) -> None:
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

    def wait_param(self, name: str, timeout: float = 20) -> float | None:
        """Poll for a parameter that a Lua script creates after boot."""
        end = time.time() + timeout
        while time.time() < end:
            value = self.get_param(name, timeout=2)
            if value is not None:
                return value
        return None

    def set_mode(self, mode: str) -> None:
        self.m.set_mode(mode)
        for _ in range(50):
            self.update(0.1)
            if self.m.flightmode == mode:
                return
        print(f"Warning: mode is {self.m.flightmode}, wanted {mode}")

    def override(self, channels: dict[int, int]) -> None:
        """Override the given RC channels (1-18, value in us); leave every other channel alone."""
        chans = [65535] * 8 + [0] * 10  # ignore: UINT16_MAX for channels 1-8, 0 for 9-18
        for channel, pwm_us in channels.items():
            chans[channel - 1] = pwm_us
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *chans)

    def arm(self, timeout_s: float = 120.0) -> bool:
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

    def get_home(self) -> bool:
        """Ask the autopilot for its home position (needed to place the fence)."""
        for _ in range(10):
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_GET_HOME_POSITION,
                                         0, 0, 0, 0, 0, 0, 0, 0)
            self.update(0.5)
            if self.home_from_ap:
                return True
        return False

    def upload_fence(self, points: list[tuple[float, float]]) -> bool:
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

    def release(self) -> None:
        """Hand every RC channel back to the pilot."""
        chans = [0] * 18
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *chans)


def distance_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    """Flat-earth distance between two (lat, lon) points, fine over a field."""
    dlat = math.radians(b[0] - a[0])
    dlon = math.radians(b[1] - a[1]) * math.cos(math.radians(a[0]))
    return 6371000.0 * math.hypot(dlat, dlon)


def offset(origin: tuple[float, float], north_m: float, east_m: float) -> tuple[float, float]:
    """(lat, lon) of a point north/east meters from origin (flat earth)."""
    lat = origin[0] + math.degrees(north_m / 6371000.0)
    lon = origin[1] + math.degrees(east_m / (6371000.0 * math.cos(math.radians(origin[0]))))
    return lat, lon


def field_rectangle(home: tuple[float, float], axis_deg: float, length_m: float,
                    width_m: float, shift_m: float) -> list[tuple[float, float]]:
    """Corners of a length x width rectangle along the axis heading, centered on home + shift."""
    a = math.radians(axis_deg)
    along = (math.cos(a), math.sin(a))      # (north, east) unit vector along the field
    across = (-math.sin(a), math.cos(a))    # 90 deg to the right of it
    corners = []
    for s_along, s_across in [(1, 1), (1, -1), (-1, -1), (-1, 1)]:
        d_along = shift_m + s_along * length_m / 2
        d_across = s_across * width_m / 2
        north = d_along * along[0] + d_across * across[0]
        east = d_along * along[1] + d_across * across[1]
        corners.append(offset(home, north, east))
    return corners


def angle_diff(a_deg: float, b_deg: float) -> float:
    """Smallest difference between two headings, 0-180 deg."""
    return abs((a_deg - b_deg + 180) % 360 - 180)


def wait_for(plane: Plane, cond: Callable[[], bool], label: str, timeout_s: float) -> bool:
    """Wait up to timeout_s of autopilot time for cond()."""
    start = plane.now()
    while plane.time_boot_s - start < timeout_s:
        plane.update(POLL_S)
        if cond():
            return True
    print(f"Timed out waiting for {label}")
    return False


def circling_home(plane: Plane, alt_m: float, radius_m: float, seconds: float = 8) -> bool:
    """Wait until RTL has the plane circling home at alt_m for a few seconds (autopilot time)."""
    steady_since = None
    start = plane.now()
    while plane.time_boot_s - start < 180:
        plane.update(POLL_S)
        ok = abs(plane.rel_alt - alt_m) < 3 and plane.dist_home < radius_m * 1.6
        if ok:
            steady_since = steady_since or plane.time_boot_s
            if plane.time_boot_s - steady_since > seconds:
                return True
        else:
            steady_since = None
    print("Timed out waiting for the plane to circle home")
    return False


def add_field_args(p: argparse.ArgumentParser) -> None:
    """Add the connection, circle and fence options shared by the SITL flight scripts."""
    p.add_argument("--connect", default="tcp:127.0.0.1:5763",
                   help="MAVLink connection (default: SITL SERIAL2, tcp:127.0.0.1:5763)")
    p.add_argument("--alt", type=float, default=40.0,
                   help="entry altitude above home, m (default 40)")
    p.add_argument("--radius", type=float, default=25.0,
                   help="circle radius around home, m (default 25)")
    p.add_argument("--speed", type=float, default=12.0,
                   help="cruise airspeed, m/s (default 12, roughly a small foamie)")
    p.add_argument("--axis", type=float, default=120.0,
                   help="field long-axis heading, deg (default 120)")
    p.add_argument("--fence-length", type=float, default=300.0,
                   help="fence length along the field axis, m (default 300)")
    p.add_argument("--fence-width", type=float, default=160.0,
                   help="fence width across the field, m (default 160)")
    p.add_argument("--fence-shift", type=float, default=0.0,
                   help="move the fence along the axis, m; + = toward the --axis heading "
                        "(SE at ARC), - = the other way (default 0, centered on home)")


def set_flight_params(plane: Plane, alt_m: float, radius_m: float, speed_m_s: float) -> None:
    """RTL circle, cruise speed and a short takeoff that keep the plane over the field."""
    plane.set_param("WP_LOITER_RAD", radius_m)
    plane.set_param("RTL_RADIUS", radius_m)
    plane.set_param("RTL_ALTITUDE", alt_m)             # m (Plane 4.5+)
    plane.set_param("ALT_HOLD_RTL", alt_m * 100)       # cm (older name, ignored if absent)
    plane.set_param("AIRSPEED_CRUISE", speed_m_s)      # m/s (Plane 4.5+)
    plane.set_param("TRIM_ARSPD_CM", speed_m_s * 100)  # cm/s (older name, ignored if absent)
    plane.set_param("TKOFF_ALT", 15)                   # short climb, then RTL takes over
    plane.set_param("TKOFF_DIST", 20)                  # stay near home during takeoff (default 200 m)
    plane.set_param("TKOFF_THR_MAX", 70)               # gentler climb, so the turn back home is tighter


def set_field_fence(plane: Plane, axis_deg: float, length_m: float, width_m: float,
                    shift_m: float) -> None:
    """Upload a field-shaped inclusion fence with a 120 m ceiling; a breach sends the plane home."""
    print(f"Setting a {length_m:.0f} x {width_m:.0f} m fence along the field")
    if not plane.get_home():
        sys.exit("Autopilot did not report a home position, so the fence can't be placed.")
    plane.set_param("FENCE_ENABLE", 0)                # off while the polygon is replaced
    corners = field_rectangle(plane.home, axis_deg, length_m, width_m, shift_m)
    if not plane.upload_fence(corners):
        sys.exit("Fence upload was not accepted. Check the SITL console.")
    plane.set_param("FENCE_TYPE", 5)                  # max altitude + polygon
    plane.set_param("FENCE_ALT_MAX", 120)             # 400 ft
    plane.set_param("FENCE_ACTION", 1)                # breach -> RTL
    plane.set_param("FENCE_ENABLE", 1)


def take_off(plane: Plane) -> None:
    """Arm in TAKEOFF mode and wait for liftoff; does nothing if already armed."""
    if plane.m.motors_armed():
        return
    print("Taking off")
    plane.set_mode("TAKEOFF")
    if not plane.arm():
        sys.exit("Could not arm. Check the SITL console for the pre-arm message.")
    wait_for(plane, lambda: plane.rel_alt > 8, "liftoff", 60)


def setup_field(plane: Plane, args: argparse.Namespace) -> bool:
    """Flight params, field fence, takeoff, then RTL until circling home at --alt.

    args comes from a parser with add_field_args. Returns False if the plane
    never settled into the circle.
    """
    print("Setting parameters")
    set_flight_params(plane, args.alt, args.radius, args.speed)
    set_field_fence(plane, args.axis, args.fence_length, args.fence_width, args.fence_shift)
    take_off(plane)
    print(f"Climbing to {args.alt:.0f} m and circling home")
    plane.set_mode("RTL")
    return circling_home(plane, args.alt, args.radius)
