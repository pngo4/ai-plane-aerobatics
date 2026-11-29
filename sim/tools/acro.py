"""ACRO stick mapping: body rate target <-> RC PWM, from the autopilot's RC and ACRO parameters.

Pure logic plus one read of the parameters. ArduPlane's ACRO turns a stick
deflection into a rate: deadzone, then MAN_EXPO_*, then times ACRO_*_RATE.
Axis.pwm inverts that, so a script can command a rate by RC override. Inversion
first written by Anthony Tran in PR #16 (fly_bank_left.py).

    axes = acro.read_axes(plane)                 # roll, pitch, yaw
    plane.override({a.channel: a.pwm(rate) for a, rate in zip(axes, rates_deg_s)})
"""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Axis:
    channel: int
    min_us: int
    trim_us: int
    max_us: int
    deadzone_us: int
    reversed: bool
    full_rate_deg_s: float    # ACRO_*_RATE: rate at full stick, also ArduPlane's clamp
    expo: float               # MAN_EXPO_* / 100

    def stick_to_rate(self, stick: float) -> float:
        """Rate fraction of full stick for a stick fraction in 0..1 (expo curve)."""
        return (1 - self.expo) * stick + self.expo * stick ** 3

    def pwm(self, rate_deg_s: float) -> int:
        """RC PWM that asks ACRO for this body rate (clamped to ACRO_*_RATE)."""
        target = min(abs(rate_deg_s) / self.full_rate_deg_s, 1.0)
        if target == 0:
            return self.trim_us
        lo, hi = 0.0, 1.0                 # the expo curve is monotonic: bisect it
        for _ in range(20):
            mid = (lo + hi) / 2
            if self.stick_to_rate(mid) < target:
                lo = mid
            else:
                hi = mid
        stick = (lo + hi) / 2
        if (rate_deg_s > 0) != self.reversed:
            edge = self.trim_us + self.deadzone_us
            return round(edge + stick * (self.max_us - edge))
        edge = self.trim_us - self.deadzone_us
        return round(edge - stick * (edge - self.min_us))


AXES = (("ROLL", "ROLL"), ("PITCH", "PITCH"), ("YAW", "RUDDER"))   # (RCMAP_/ACRO_ name, MAN_EXPO_ name)


def read_axes(plane) -> tuple[Axis, Axis, Axis]:
    """Roll, pitch and yaw Axis from the autopilot (plane is a sitl.Plane). Raises if a value is bad."""
    def param(name: str) -> float:
        value = plane.get_param(name)
        if value is None or not math.isfinite(value):
            raise ValueError(f"Autopilot did not report {name}")
        return value

    axes = []
    for name, expo_name in AXES:
        channel = int(param(f"RCMAP_{name}"))
        pre = f"RC{channel}_"
        low, trim, high, dz, rev = (int(param(pre + k)) for k in ("MIN", "TRIM", "MAX", "DZ", "REVERSED"))
        full_rate = param(f"ACRO_{name}_RATE")
        expo = param(f"MAN_EXPO_{expo_name}") / 100
        if not (1 <= channel <= 16 and dz >= 0 and low < trim - dz <= trim + dz < high
                and full_rate > 0 and 0 <= expo <= 1):
            raise ValueError(f"Invalid ACRO_{name}_RATE or RC{channel} calibration")
        axes.append(Axis(channel, low, trim, high, dz, bool(rev), full_rate, expo))
    return tuple(axes)
