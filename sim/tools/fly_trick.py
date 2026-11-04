"""Shared, guarded SITL runner for the left-turn and loop entry points.

Usage: python3 sim/tools/fly_loop.py --help
Requires the pinned Lua script and an existing RC override enable switch.
"""

from __future__ import annotations

import argparse
import hashlib
import math
import os
from pathlib import Path
import re
import time
from typing import Any, Callable

LUA_GIT_BLOB = "9dee1d007e037d15242feb077b724fc9ee431268"
SCRIPT_RELATIVE = Path("ArduPlane/scripts/plane_aerobatics.lua")
MAX_AGE_S = 1.0


class FlightAbort(RuntimeError):
    """Autonomous abort requiring cancellation and RTL."""


class PilotTakeover(RuntimeError):
    """Pilot requested control; release without changing their flight mode."""


def verify_lua(path: Path) -> None:
    """Require the exact Lua contents verified at ArduPilot Plane-4.6.3."""
    content = path.read_bytes()
    digest = hashlib.sha1(b"blob " + str(len(content)).encode() + b"\0" + content).hexdigest()
    if digest != LUA_GIT_BLOB:
        raise ValueError(f"{path}: Lua does not match Plane-4.6.3; rerun setup with the pinned source")


def wrap_deg(angle_deg: float) -> float:
    """Signed shortest angle in degrees."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def loop_phase_deg(pitch_rad: float, yaw_rad: float, entry_yaw_rad: float) -> float:
    """Forward-vector phase in the entry vertical plane, including inverted flight."""
    forward_along = math.cos(pitch_rad) * math.cos(yaw_rad - entry_yaw_rad)
    return math.degrees(math.atan2(math.sin(pitch_rad), forward_along))


def trick_arguments(kind: str, radius_m: float, speed_m_s: float) -> tuple[int, tuple[float, ...]]:
    """Pinned Lua command ID and four arguments; negative radius turns left."""
    if kind == "left-turn":
        bank_deg = -math.degrees(math.atan(speed_m_s ** 2 / (9.80665 * radius_m)))
        return 28, (-radius_m, bank_deg, 90.0, 0.0)
    if kind == "loop":
        return 2, (radius_m, 0.0, 1.0, 0.0)
    raise ValueError(f"Unknown trick: {kind}")


def parse_args(kind: str, argv: list[str] | None = None) -> argparse.Namespace:
    """Parse and validate a SITL-only maneuver invocation."""
    parser = argparse.ArgumentParser(description=f"Fly one guarded {kind} in Plane-4.6.3 SITL.")
    parser.add_argument("--connect", default="tcp:127.0.0.1:5763")
    parser.add_argument("--ardupilot-dir", type=Path,
                        default=Path(os.environ.get("ARDUPILOT_DIR", Path.home() / "ardupilot")))
    parser.add_argument("--pilot-switch-channel", type=int, default=8,
                        help="existing RCx_OPTION=46 channel; must be high; never overridden (default 8)")
    parser.add_argument("--alt", type=float, default=40.0, help="entry altitude above home, m")
    parser.add_argument("--speed", type=float, default=12.0, help="entry airspeed, m/s")
    parser.add_argument("--radius", type=float, default=30.0 if kind == "left-turn" else 20.0,
                        help="maneuver radius, m")
    parser.add_argument("--axis", type=float, default=120.0, help="field long-axis heading, deg")
    parser.add_argument("--trick-time", type=float, default=30.0, help="maneuver timeout, s")
    args = parser.parse_args(argv)
    if not args.connect.startswith(("tcp:127.0.0.1:", "tcp:localhost:")):
        parser.error("Only local TCP SITL connections are supported")
    if args.pilot_switch_channel not in (5, 6, 7, 8, 11, 12, 13, 14, 15, 16):
        parser.error("pilot switch must be RC5-8 or RC11-16; RC9/10 are reserved for tricks")
    for name in ("alt", "speed", "radius", "trick_time"):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    if not math.isfinite(args.axis):
        parser.error("--axis must be finite")
    if args.alt < 30 or args.alt + (2 * args.radius if kind == "loop" else 0) > 100:
        parser.error("entry must be at least 30 m and planned maneuver top at most 100 m")
    if args.radius > 30:
        parser.error("maneuver radius must be at most 30 m inside the fixed field fence")
    if kind == "left-turn" and abs(trick_arguments(kind, args.radius, args.speed)[1][1]) > 45:
        parser.error("turn radius and speed require more than 45 degrees bank")
    return args


class FlightState:
    """Observe received messages and retain fresh safety and completion evidence."""

    def __init__(self, mavutil: Any, switch_channel: int, target_system: int = 1) -> None:
        self.mavutil = mavutil
        self.switch_channel = switch_channel
        self.target_system = target_system
        self.seen: dict[str, float] = {}
        self.mode: str | None = None
        self.expected_mode: str | None = None
        self.switch_pwm = 0
        self.trick_switch_pwm = 0
        self.airspeed_m_s = 0.0
        self.roll_rad = self.pitch_rad = self.yaw_rad = 0.0
        self.rel_alt_m = 0.0
        self.breached = False
        self.started = self.finished = self.aborted = False
        self.sitl_verified = False
        self.trick_name: str | None = None

    def observe(self, message: Any) -> None:
        """Inspect a message without consuming it from the existing Plane parser."""
        name = message.get_type()
        if message.get_srcSystem() != self.target_system:
            return
        if name == "HEARTBEAT" and message.autopilot != self.mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            return
        self.seen[name] = time.monotonic()
        if name == "HEARTBEAT" and message.autopilot == self.mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            self.mode = self.mavutil.mode_string_v10(message)
        elif name == "RC_CHANNELS":
            self.switch_pwm = getattr(message, f"chan{self.switch_channel}_raw", 0)
            self.trick_switch_pwm = getattr(message, "chan9_raw", 0)
        elif name == "VFR_HUD":
            self.airspeed_m_s = message.airspeed
        elif name == "ATTITUDE":
            self.roll_rad, self.pitch_rad, self.yaw_rad = message.roll, message.pitch, message.yaw
        elif name == "GLOBAL_POSITION_INT":
            self.rel_alt_m = message.relative_alt * 0.001
        elif name == "FENCE_STATUS":
            self.breached = self.breached or bool(message.breach_status)
        elif name == "STATUSTEXT":
            text = message.text.lower()
            self.breached = self.breached or "fence breached" in text
            started = re.match(r"trick\s+1\s+started\s*\(([^)]+)\)", text)
            if started and (self.trick_name is None or started.group(1) == self.trick_name.lower()):
                self.started = True
            self.finished = self.finished or "finishing" in text
            self.aborted = self.aborted or "abort" in text

    def check(self, *, airborne: bool = False) -> None:
        """Prioritize pilot control, then enforce telemetry and flight bounds."""
        now_s = time.monotonic()
        if self.switch_pwm and self.switch_pwm < 1800:
            raise PilotTakeover("RC override enable switch is no longer high")
        if self.expected_mode and self.mode != self.expected_mode:
            raise PilotTakeover(f"flight mode changed to {self.mode}")
        required = ["HEARTBEAT", "RC_CHANNELS", "ATTITUDE", "GLOBAL_POSITION_INT", "VFR_HUD"]
        for name in required:
            max_age_s = 3.0 if name == "HEARTBEAT" else MAX_AGE_S
            if now_s - self.seen.get(name, -math.inf) > max_age_s:
                raise FlightAbort(f"stale or missing {name} telemetry")
        if not 1800 <= self.switch_pwm <= 2200:
            raise FlightAbort("pilot override-enable switch has no valid high input")
        if self.breached:
            raise FlightAbort("geofence breach")
        if self.aborted:
            raise FlightAbort("Lua reported an aborted maneuver")
        if not all(math.isfinite(value) for value in
                   (self.roll_rad, self.pitch_rad, self.yaw_rad, self.rel_alt_m, self.airspeed_m_s)):
            raise FlightAbort("non-finite flight telemetry")
        if self.rel_alt_m > 115 or (airborne and self.rel_alt_m < 20):
            raise FlightAbort("altitude outside 20-115 m safety bounds")
        if airborne and (not math.isfinite(self.airspeed_m_s) or self.airspeed_m_s < 8):
            raise FlightAbort("airspeed below 8 m/s")


class ObservedConnection:
    """Forward the existing connection while observing every received message."""

    def __init__(self, connection: Any, observe: Callable[[Any], None]) -> None:
        object.__setattr__(self, "_connection", connection)
        object.__setattr__(self, "_observe", observe)

    def __getattr__(self, name: str) -> Any:
        return getattr(self._connection, name)

    def __setattr__(self, name: str, value: Any) -> None:
        setattr(self._connection, name, value)

    def recv_match(self, *args: Any, **kwargs: Any) -> Any:
        deadline_s = time.monotonic() + kwargs["timeout"] if kwargs.get("timeout") else None
        while True:
            if deadline_s is not None:
                kwargs["timeout"] = max(0, deadline_s - time.monotonic())
                if kwargs["timeout"] <= 0:
                    return None
            message = self._connection.recv_match(*args, **kwargs)
            if message is None:
                return None
            if (message.get_srcSystem() == self.target_system and
                    message.get_srcComponent() == self.target_component):
                self._observe(message)
                return message


def release_overrides(plane: Any) -> None:
    """Release channels 1-8 with zero, and channels 9-18 with UINT16_MAX-1."""
    plane.m.mav.rc_channels_override_send(plane.m.target_system, plane.m.target_component,
                                          *([0] * 8 + [65534] * 10))


def wait_checked(plane: Any, state: FlightState, condition: Callable[[], bool],
                 label: str, timeout_s: float, *, airborne: bool = False) -> None:
    """Wait with safety checks and a bounded timeout."""
    deadline_s = time.monotonic() + timeout_s
    while time.monotonic() < deadline_s:
        plane.update(0.1)
        state.check(airborne=airborne)
        if condition():
            return
    raise FlightAbort(f"Timed out waiting for {label}")


def change_mode(plane: Any, state: FlightState, mode: str) -> None:
    """Request one mode change, verify it, and then watch for pilot changes."""
    state.check()
    previous_mode = state.mode
    state.expected_mode = None
    plane.m.set_mode(mode)
    def arrived() -> bool:
        if state.mode not in (previous_mode, mode):
            raise PilotTakeover(f"pilot selected {state.mode} while waiting for {mode}")
        return state.mode == mode
    wait_checked(plane, state, arrived, f"{mode} mode", 5)
    state.expected_mode = mode


def set_verified(plane: Any, name: str, value: float) -> None:
    """Set one supported parameter and verify its echoed value."""
    if plane.get_param(name) is None:
        raise FlightAbort(f"Required parameter {name} is unavailable")
    plane.set_param(name, value)
    actual = plane.get_param(name)
    if actual is None or not math.isclose(actual, value, rel_tol=1e-5, abs_tol=1e-4):
        raise FlightAbort(f"Could not verify {name}={value} (got {actual})")


def configure(plane: Any, state: FlightState, args: argparse.Namespace, kind: str) -> None:
    """Configure only a disarmed SITL, using the existing scripting setup."""
    from fly_roll import field_rectangle, setup_aerobatics

    if plane.m.motors_armed():
        raise FlightAbort("Start disarmed: configuration and fence upload are ground-only")
    if plane.get_param("SIM_SPEEDUP") is None:
        raise FlightAbort("SIM_SPEEDUP is absent; refusing to command a non-SITL vehicle")
    state.sitl_verified = True
    # Match the running firmware as well as the independently verified local Lua.
    from pymavlink import mavutil
    plane.m.mav.command_long_send(plane.m.target_system, plane.m.target_component,
                                 mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                 mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    version = plane.m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=5)
    if version is None or (version.flight_sw_version >> 8) != 0x040603:
        raise FlightAbort("Running firmware must report ArduPlane 4.6.3")
    if plane.get_param(f"RC{args.pilot_switch_channel}_OPTION") != 46:
        raise FlightAbort(f"RC{args.pilot_switch_channel}_OPTION must already be 46 (pilot override enable)")
    plane.update(1.2)
    state.check()
    if not 800 <= state.trick_switch_pwm <= 1200:
        raise FlightAbort("Physical RC9 trick switch must be CANCEL (low) and stay low for pilot takeover")
    setup_aerobatics(plane)
    command_id, arguments = trick_arguments(kind, args.radius, args.speed)
    state.trick_name = "Partial Circle" if kind == "left-turn" else "Loop"
    settings = {"WP_LOITER_RAD": 25, "RTL_RADIUS": 25, "RTL_ALTITUDE": args.alt,
                "AIRSPEED_CRUISE": args.speed, "TRIK1_ID": command_id,
                "TKOFF_ALT": 15, "TKOFF_DIST": 20, "TKOFF_THR_MAX": 70}
    settings.update({f"TRIK1_ARG{i}": value for i, value in enumerate(arguments, 1)})
    for name, value in settings.items():
        set_verified(plane, name, value)
    if not plane.get_home():
        raise FlightAbort("Autopilot did not report its home position")
    # Never replace a fence in flight. Existing scripting setup cannot arm the vehicle.
    if plane.m.motors_armed():
        raise FlightAbort("Vehicle armed during setup; refusing fence replacement")
    set_verified(plane, "FENCE_ENABLE", 0)
    try:
        if not plane.upload_fence(field_rectangle(plane.home, args.axis, 300, 160, 0)):
            raise FlightAbort("Fence upload was not accepted")
        for name, value in {"FENCE_TYPE": 5, "FENCE_ALT_MAX": 120, "FENCE_ACTION": 1}.items():
            set_verified(plane, name, value)
    finally:
        set_verified(plane, "FENCE_ENABLE", 1)
    plane.update(1.2)
    state.check()


def perform_trick(plane: Any, state: FlightState, args: argparse.Namespace, kind: str) -> None:
    """Enter the trick, verify observed completion, and return to RTL."""
    from fly_roll import SWITCH_READY, SWITCH_GO, FBWA_THROTTLE, distance_m

    wait_checked(plane, state,
                 lambda: abs(plane.rel_alt - args.alt) < 3 and plane.dist_home < 40,
                 "entry altitude near home", 180, airborne=True)
    plane.override(SWITCH_READY)
    wait_checked(plane, state,
                 lambda: min(abs(wrap_deg(plane.heading - args.axis)),
                             abs(wrap_deg(plane.heading - args.axis - 180))) < 15,
                 "heading along field", 60, airborne=True)
    change_mode(plane, state, "FBWA")
    level_until_s = time.monotonic() + 0.5
    while time.monotonic() < level_until_s:
        state.check(airborne=True)
        plane.override(SWITCH_READY, FBWA_THROTTLE)
        plane.update(0.1)
        state.check(airborne=True)
    if abs(math.degrees(state.roll_rad)) > 10 or abs(math.degrees(state.pitch_rad)) > 10:
        raise FlightAbort("Entry is not wings-level within 10 degrees")
    if abs(state.airspeed_m_s - args.speed) > 2 or abs(plane.rel_alt - args.alt) > 3:
        raise FlightAbort("Entry airspeed/altitude outside requested envelope")
    if min(abs(wrap_deg(plane.heading - args.axis)),
           abs(wrap_deg(plane.heading - args.axis - 180))) >= 15:
        raise FlightAbort("Entry heading moved outside the field-axis envelope")
    entry_yaw_rad = state.yaw_rad
    entry_pos = plane.pos
    total_deg = 0.0
    previous_deg = math.degrees(state.yaw_rad) if kind == "left-turn" else loop_phase_deg(
        state.pitch_rad, state.yaw_rad, entry_yaw_rad)
    state.started = state.finished = False
    start_s = time.monotonic()
    level_since_s: float | None = None
    while time.monotonic() - start_s < args.trick_time:
        state.check(airborne=True)
        if not state.started and time.monotonic() - start_s > 1.5:
            raise FlightAbort("Lua trick did not start within 1.5 s")
        if entry_pos is None or plane.pos is None or distance_m(entry_pos, plane.pos) > 90:
            raise FlightAbort("Maneuver exceeded 90 m displacement from entry")
        plane.override(SWITCH_GO, FBWA_THROTTLE)
        plane.update(0.1)
        state.check(airborne=True)
        current_deg = math.degrees(state.yaw_rad) if kind == "left-turn" else loop_phase_deg(
            state.pitch_rad, state.yaw_rad, entry_yaw_rad)
        total_deg += wrap_deg(current_deg - previous_deg)
        previous_deg = current_deg
        progress_ok = -110 <= total_deg <= -70 if kind == "left-turn" else 340 <= total_deg <= 380
        level = abs(math.degrees(state.roll_rad)) < 10 and abs(math.degrees(state.pitch_rad)) < 10
        if state.finished and progress_ok and level:
            level_since_s = level_since_s or time.monotonic()
            if time.monotonic() - level_since_s >= 1:
                print(f"{kind} completed: observed rotation {total_deg:+.1f} deg")
                plane.override(SWITCH_READY)
                change_mode(plane, state, "RTL")
                return
        else:
            level_since_s = None
    raise FlightAbort(f"{kind} completion was not verified before timeout")


def main(kind: str, argv: list[str] | None = None) -> int:
    """Run a local SITL maneuver; return nonzero on abort or takeover."""
    args = parse_args(kind, argv)
    try:
        verify_lua(args.ardupilot_dir / SCRIPT_RELATIVE)
    except (OSError, ValueError) as exc:
        print(f"Refusing to start: {exc}")
        return 1
    # Lazy imports allow --help and pure tests without MAVLink dependencies.
    try:
        from fly_roll import Plane, SWITCH_CANCEL
        from pymavlink import mavutil
    except ImportError as exc:
        print(f"Missing maneuver dependency: {exc}; run ./aero setup")
        return 1
    try:
        plane = Plane(args.connect)
    except (Exception, SystemExit) as exc:
        print(f"Could not connect to SITL: {exc}")
        return 1
    state = FlightState(mavutil, args.pilot_switch_channel, plane.m.target_system)
    plane.m = ObservedConnection(plane.m, state.observe)
    takeover = False
    command_started = False
    try:
        configure(plane, state, args, kind)
        command_started = True
        change_mode(plane, state, "TAKEOFF")
        # Arm only while checks pass; do not use the unguarded legacy arm loop.
        arm_deadline_s = time.monotonic() + 120
        next_arm_s = 0.0
        while not plane.m.motors_armed():
            plane.update(0.1)
            state.check()
            if time.monotonic() > arm_deadline_s:
                raise FlightAbort("Timed out waiting for arming")
            if plane.prearm_ok and time.monotonic() >= next_arm_s:
                plane.m.arducopter_arm()
                next_arm_s = time.monotonic() + 3
        wait_checked(plane, state, lambda: plane.rel_alt > 8, "liftoff", 60)
        change_mode(plane, state, "RTL")
        # Airspeed/minimum-altitude limits apply after the initial climb.
        wait_checked(plane, state, lambda: plane.rel_alt >= 30, "initial climb", 120)
        perform_trick(plane, state, args, kind)
        return 0
    except PilotTakeover as exc:
        takeover = True
        print(f"Pilot takeover: {exc}; releasing overrides")
        return 2
    except (KeyboardInterrupt, SystemExit, Exception) as exc:
        print(f"Aborting: {str(exc) or 'interrupted'}")
        return 1
    finally:
        try:
            # A late pilot request still has priority over autonomous cleanup.
            takeover = takeover or bool(state.switch_pwm and state.switch_pwm < 1800)
            takeover = takeover or bool(state.expected_mode and state.mode != state.expected_mode)
            if command_started and not takeover:
                plane.override(SWITCH_CANCEL)
                plane.m.set_mode("RTL")
        finally:
            if state.sitl_verified:
                release_overrides(plane)
            plane.m.close()
