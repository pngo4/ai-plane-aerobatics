"""Fly a 90-degree left bank and recovery in FT 3D SITL using ACRO RC input.

    ./aero sim --model ft3d --no-fg   # terminal 1, start disarmed
    ./aero maneuver bank-left       # terminal 2

The simulator must accept MAVLink overrides. A configured RC takeover switch
retains control of whether overrides are accepted.
"""

import argparse
from dataclasses import dataclass
import math
import re
import time

from pymavlink import mavutil

import sitl
from maneuver_csv import BANK_ABORT, BANK_FINISH, BANK_START

PERIOD_S = 1 / 25
TARGET_BANK_DEG = -90
THROTTLE_US = 1450


class PilotTakeover(ValueError):
    """RC inputs stopped following the override after it was accepted."""


@dataclass(frozen=True)
class Axis:
    channel: int
    min_us: int
    trim_us: int
    max_us: int
    deadzone_us: int
    reversed: bool
    full_rate_deg_s: float
    expo: float

    def pwm(self, rate_deg_s: float) -> int:
        """Invert ArduPlane's stick expo, deadzone, and channel calibration."""
        target = min(abs(rate_deg_s) / self.full_rate_deg_s, 1.0)
        if target == 0:
            return self.trim_us
        lo, hi = 0.0, 1.0
        for _ in range(14):
            mid = (lo + hi) / 2
            if (1 - self.expo) * mid + self.expo * mid**3 < target:
                lo = mid
            else:
                hi = mid
        stick = (lo + hi) / 2
        if (rate_deg_s > 0) != self.reversed:
            edge = self.trim_us + self.deadzone_us
            return round(edge + stick * (self.max_us - edge))
        edge = self.trim_us - self.deadzone_us
        return round(edge - stick * (edge - self.min_us))


def param(plane: sitl.Plane, name: str) -> float:
    value = plane.get_param(name)
    if value is None or not math.isfinite(value):
        raise ValueError(f"SITL did not report {name}")
    return value


def axis(plane: sitl.Plane, name: str, expo_name: str) -> Axis:
    channel = int(param(plane, f"RCMAP_{name}"))
    prefix = f"RC{channel}_"
    low, trim, high, dz, reversed_input = (
        int(param(plane, prefix + key)) for key in ("MIN", "TRIM", "MAX", "DZ", "REVERSED")
    )
    full_rate = param(plane, f"ACRO_{name}_RATE")
    expo = param(plane, f"MAN_EXPO_{expo_name}") / 100
    if not (1 <= channel <= 16 and 0 <= dz and low < trim - dz <= trim + dz < high
            and full_rate > 0 and 0 <= expo <= 1):
        raise ValueError(f"Invalid ACRO {name.lower()} rate or RC calibration")
    return Axis(channel, low, trim, high, dz, bool(reversed_input), full_rate, expo)


def mark(plane: sitl.Plane, message: bytes) -> None:
    # ArduPlane records incoming STATUSTEXT from its GCS as a DataFlash MSG.
    plane.m.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, message)


def limited(value: float, maximum: float) -> float:
    return max(-maximum, min(maximum, value))


def entry_ready(plane: sitl.Plane, args: argparse.Namespace) -> bool:
    return (plane.dist_home < 40 and abs(plane.rel_alt - args.alt) <= 3
            and abs(plane.airspeed - args.speed) <= 2
            and min(sitl.angle_diff(plane.heading, args.axis),
                    sitl.angle_diff(plane.heading, args.axis + 180)) < 15)


def fly_bank(plane: sitl.Plane, axes: tuple[Axis, Axis, Axis], throttle: int,
             args: argparse.Namespace) -> tuple[float, float]:
    """Stream rates until the bank is reached and level flight is recovered."""
    attitude = plane.m.messages.get("ATTITUDE")
    if attitude is None:
        raise ValueError("No entry attitude telemetry")
    entry_yaw = attitude.yaw
    entry_pos = plane.pos
    entry_alt_m = plane.rel_alt
    started_s = time.monotonic()
    deadline_s = started_s + 8
    peak_bank_deg = 0.0
    lowest_alt_m = entry_alt_m
    target_roll_deg = TARGET_BANK_DEG
    level_since_s = None
    throttle_applied = False

    while time.monotonic() < deadline_s:
        tick_s = time.monotonic()
        attitude = plane.m.messages.get("ATTITUDE")
        if attitude is None or time.time() - attitude._timestamp > 0.25:
            raise ValueError("Attitude telemetry went stale")
        if plane.m.flightmode != "ACRO" or not plane.m.motors_armed():
            raise ValueError("Aircraft left armed ACRO")
        if (plane.fence_breached or plane.rel_alt < args.alt - 15 or plane.airspeed < 9
                or plane.pos is None or entry_pos is None
                or sitl.distance_m(entry_pos, plane.pos) > 75):
            raise ValueError(f"Aircraft left the bank limits at {plane.rel_alt:.1f} m, "
                             f"{plane.airspeed:.1f} m/s, peak bank {peak_bank_deg:+.1f} deg")

        roll_deg = math.degrees(attitude.roll)
        pitch_deg = math.degrees(attitude.pitch)
        peak_bank_deg = min(peak_bank_deg, roll_deg)
        lowest_alt_m = min(lowest_alt_m, plane.rel_alt)
        if roll_deg < -100 or abs(pitch_deg) > 30:
            raise ValueError(f"Excess attitude during bank: roll {roll_deg:+.1f}, pitch {pitch_deg:+.1f}")
        if roll_deg <= -87:
            target_roll_deg = 0
        roll_rate_deg_s = math.degrees(attitude.rollspeed)
        if target_roll_deg == 0 and abs(roll_deg) < 5 and abs(pitch_deg) < 8 and abs(roll_rate_deg_s) < 10:
            if level_since_s is None:
                level_since_s = tick_s
            elif tick_s - level_since_s >= 0.5:
                return peak_bank_deg, entry_alt_m - lowest_alt_m
        else:
            level_since_s = None

        # At knife edge, body yaw drives pitch. Rotate the pitch and heading
        # corrections into body axes so they retain the intended direction.
        pitch_target_deg = 4 + 12 * abs(math.sin(attitude.roll))
        pitch_correction = limited(4 * (pitch_target_deg - pitch_deg), 60)
        heading_error_deg = math.degrees(math.remainder(entry_yaw - attitude.yaw, math.tau))
        heading_correction = limited(heading_error_deg, 20) * math.cos(attitude.pitch)
        sin_roll, cos_roll = math.sin(attitude.roll), math.cos(attitude.roll)
        rates = (
            limited(4 * (target_roll_deg - roll_deg) - 0.4 * roll_rate_deg_s, 95),
            cos_roll * pitch_correction + sin_roll * heading_correction,
            -sin_roll * pitch_correction + cos_roll * heading_correction,
        )
        channels = {control.channel: control.pwm(rate) for control, rate in zip(axes, rates)}
        channels[throttle] = THROTTLE_US
        plane.override(channels)
        remaining_s = PERIOD_S - (time.monotonic() - tick_s)
        if remaining_s > 0:
            plane.update(remaining_s)
        # A receiver takeover switch can block overrides without changing mode.
        rc = plane.m.messages.get("RC_CHANNELS")
        if tick_s - started_s > 0.5:
            if rc is None or time.time() - rc._timestamp > 0.3:
                raise ValueError("RC input telemetry went stale")
            if getattr(rc, f"chan{throttle}_raw") == THROTTLE_US:
                throttle_applied = True
            elif throttle_applied:
                raise PilotTakeover("RC override released by receiver")
            else:
                raise ValueError("SITL rejected RC overrides. Check the override-enable switch")
    raise ValueError(f"Bank or recovery timed out at {peak_bank_deg:+.1f} degrees")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sitl.add_field_args(parser)
    args = parser.parse_args()
    if not re.fullmatch(r"tcp:127\.0\.0\.1:\d+", args.connect):
        parser.error("use a local SITL TCP connection")
    plane = sitl.Plane(args.connect)
    if plane.get_param("SIM_SPEEDUP") is None or plane.m.motors_armed():
        parser.error("start a disarmed FT 3D SITL instance")

    yaw_rate = param(plane, "ACRO_YAW_RATE")
    if param(plane, "YAW_RATE_ENABLE") != 1:
        parser.error("FT 3D SITL must have YAW_RATE_ENABLE=1")
    yaw_changed = setup_started = acro_entered = marked = pilot_takeover = False
    release_channels = {}
    try:
        if yaw_rate == 0:
            yaw_changed = True
            plane.set_param("ACRO_YAW_RATE", 90)
        axes = (axis(plane, "ROLL", "ROLL"), axis(plane, "PITCH", "PITCH"),
                axis(plane, "YAW", "RUDDER"))
        throttle = int(param(plane, "RCMAP_THROTTLE"))
        channels = {control.channel for control in axes} | {throttle}
        if len(channels) != 4 or throttle != sitl.THROTTLE_CHANNEL:
            raise ValueError("Unsupported FT 3D RC channel mapping")
        release_channels = {channel: 0 if channel <= 8 else 65534 for channel in channels}
        setup_started = True
        if not sitl.setup_field(plane, args):
            raise ValueError("Could not establish RTL entry circle")
        if not sitl.wait_for(plane, lambda: plane.fence_breached or plane.m.flightmode != "RTL"
                             or entry_ready(plane, args), "bank entry", 60):
            raise ValueError("Could not establish bank entry")
        if plane.fence_breached or plane.m.flightmode != "RTL":
            raise ValueError("Entry interrupted")
        plane.set_mode("ACRO")
        if plane.m.flightmode != "ACRO":
            raise ValueError("ArduPlane did not confirm ACRO")
        acro_entered = True
        mav = plane.m.mav
        mav.command_long_send(plane.m.target_system, plane.m.target_component,
                              mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                              mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 40_000, 0, 0, 0, 0, 0)
        mark(plane, BANK_START)
        marked = True
        peak_deg, loss_m = fly_bank(plane, axes, throttle, args)
        plane.set_mode("RTL")
        if plane.m.flightmode != "RTL":
            raise ValueError("ArduPlane did not confirm RTL")
        mark(plane, BANK_FINISH)
        marked = False
        print(f"Bank complete: peak {peak_deg:+.1f} deg, altitude loss {loss_m:.1f} m, RTL confirmed")
    except (ValueError, KeyboardInterrupt) as error:
        pilot_takeover = isinstance(error, PilotTakeover)
        if marked:
            mark(plane, BANK_ABORT)
        raise SystemExit(f"Bank stopped: {error or 'interrupted'}") from error
    finally:
        try:
            if setup_started and not pilot_takeover and plane.m.motors_armed() and (
                    plane.m.flightmode == "ACRO" or not acro_entered and plane.m.flightmode == "TAKEOFF"):
                plane.set_mode("RTL")
        finally:
            try:
                if release_channels:
                    plane.override(release_channels)
            finally:
                if yaw_changed:
                    plane.set_param("ACRO_YAW_RATE", yaw_rate)
                    if param(plane, "ACRO_YAW_RATE") != yaw_rate:
                        raise SystemExit("Could not restore ACRO_YAW_RATE")


if __name__ == "__main__":
    main()
