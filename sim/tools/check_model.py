#!/usr/bin/env python3
"""Sanity-check a JSBSim airframe model in sim/models/ without SITL.

Builds the model from its .ini, loads it with the jsbsim Python package and reports the numbers to
compare with the real plane: weight and CG, static thrust at full throttle,
level-flight trim at a few airspeeds, and roll rate at full aileron.

    python3 sim/tools/check_model.py                  # ft3d
    python3 sim/tools/check_model.py ft3d --speeds 9 12 15
    ./aero model ft3d
"""

import argparse
import math
import sys
from dataclasses import dataclass

try:
    import jsbsim
except ImportError:
    sys.exit("The jsbsim Python package is missing. Run ./aero setup (it installs requirements.txt).")

from build_model import build

LBF_TO_N = 4.44822
LB_TO_KG = 0.453592
FT_TO_M = 0.3048
M_TO_FT = 1 / FT_TO_M
IN_TO_M = 0.0254
INIT_ALT_M = 100.0
SITL_RATE_HZ = 1200.0   # SITL steps JSBSim at its physics rate; small props need the short step


@dataclass
class Trim:
    airspeed_mps: float
    alpha_deg: float
    throttle: float
    elevator_norm: float


def load(model: str) -> jsbsim.FGFDMExec:
    """Build sim/models/<model> from its .ini and load it; raises if invalid."""
    folder = build(model)
    fdm = jsbsim.FGFDMExec(str(folder.parent), None)
    fdm.set_debug_level(0)
    fdm.set_dt(1.0 / SITL_RATE_HZ)
    fdm.set_aircraft_path(".")
    if not fdm.load_model(model):
        raise RuntimeError(f"JSBSim could not load {model}")
    fdm.run_ic()
    return fdm


def _init_air(fdm: jsbsim.FGFDMExec, airspeed_mps: float) -> None:
    fdm["ic/h-agl-ft"] = INIT_ALT_M * M_TO_FT
    fdm["ic/vc-kts"] = 0
    fdm["ic/vt-fps"] = airspeed_mps * M_TO_FT
    fdm["ic/gamma-deg"] = 0
    fdm["ic/psi-true-deg"] = 0
    fdm.run_ic()
    fdm["propulsion/set-running"] = -1
    fdm.run()


def mass_kg(fdm: jsbsim.FGFDMExec) -> float:
    return fdm["inertia/weight-lbs"] * LB_TO_KG


def cg_x_m(fdm: jsbsim.FGFDMExec) -> float:
    """CG station, m aft of the firewall (structural-frame origin)."""
    return fdm["inertia/cg-x-in"] * IN_TO_M


def static_thrust_n(fdm: jsbsim.FGFDMExec, settle_s: float = 3.0) -> tuple[float, float]:
    """(thrust N, prop rpm) at full throttle with the airframe held still."""
    _init_air(fdm, 0.0)
    fdm["forces/hold-down"] = 1
    fdm["fcs/throttle-cmd-norm"] = 1.0
    while fdm.get_sim_time() < settle_s:
        fdm.run()
    thrust = fdm["propulsion/engine[0]/thrust-lbs"] * LBF_TO_N
    rpm = fdm["propulsion/engine[0]/propeller-rpm"]
    fdm["forces/hold-down"] = 0
    return thrust, rpm


def trim_level(fdm: jsbsim.FGFDMExec, airspeed_mps: float, settle_s: float = 30.0) -> Trim:
    """Steady wings-level flight at constant altitude, found by flying it.

    JSBSim's built-in trim is not used: its propeller steady-state search
    diverges with a 10 in prop. Simple PI loops hold airspeed (throttle),
    altitude (elevator) and wings level (aileron) until the values settle.
    Raises ValueError if the plane cannot hold level flight at this airspeed.
    """
    _init_air(fdm, airspeed_mps)
    dt = fdm.get_delta_t()
    h_ref = fdm["position/h-agl-ft"] * FT_TO_M
    thr_i = 0.3
    pitch_i = math.radians(5.0)
    while fdm.get_sim_time() < settle_s:
        v = fdm["velocities/vt-fps"] * FT_TO_M
        h = fdm["position/h-agl-ft"] * FT_TO_M
        vs = -fdm["velocities/v-down-fps"] * FT_TO_M
        theta = fdm["attitude/theta-rad"]
        q = fdm["velocities/q-rad_sec"]
        phi = fdm["attitude/phi-rad"]
        p = fdm["velocities/p-rad_sec"]

        thr_i = min(1.0, max(0.0, thr_i + 0.05 * (airspeed_mps - v) * dt))
        fdm["fcs/throttle-cmd-norm"] = min(1.0, max(0.0, thr_i + 0.1 * (airspeed_mps - v)))
        pitch_i += 0.005 * (h_ref - h) * dt
        theta_cmd = pitch_i + 0.02 * (h_ref - h) - 0.05 * vs
        # + elevator = nose down
        fdm["fcs/elevator-cmd-norm"] = max(-1.0, min(1.0, 2.0 * (theta - theta_cmd) + 0.3 * q))
        fdm["fcs/aileron-cmd-norm"] = max(-1.0, min(1.0, -1.0 * phi - 0.1 * p))
        fdm.run()

    v = fdm["velocities/vt-fps"] * FT_TO_M
    h = fdm["position/h-agl-ft"] * FT_TO_M
    if abs(v - airspeed_mps) > 0.5 or abs(h - h_ref) > 2.0:
        raise ValueError(f"no level flight at {airspeed_mps} m/s "
                         f"(holding {v:.1f} m/s, {h - h_ref:+.1f} m)")
    return Trim(airspeed_mps,
                math.degrees(fdm["aero/alpha-rad"]),
                fdm["fcs/throttle-cmd-norm"],
                fdm["fcs/elevator-cmd-norm"])


def roll_rate_dps(fdm: jsbsim.FGFDMExec, airspeed_mps: float, duration_s: float = 1.0) -> float:
    """Peak roll rate with full right aileron from a level trim."""
    trim_level(fdm, airspeed_mps)
    t0 = fdm.get_sim_time()
    fdm["fcs/aileron-cmd-norm"] = 1.0
    peak = 0.0
    while fdm.get_sim_time() - t0 < duration_s:
        fdm.run()
        peak = max(peak, math.degrees(fdm["velocities/p-rad_sec"]))
    fdm["fcs/aileron-cmd-norm"] = 0.0
    return peak


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("model", nargs="?", default="ft3d", help="folder in sim/models (default ft3d)")
    p.add_argument("--speeds", type=float, nargs="+", default=[8.0, 10.0, 12.0, 15.0, 20.0],
                   help="airspeeds to trim at, m/s")
    p.add_argument("--roll-speed", type=float, default=12.0,
                   help="airspeed for the full-aileron roll test, m/s (default 12)")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    fdm = load(args.model)
    m = mass_kg(fdm)
    print(f"Model {args.model}: mass {m * 1000:.0f} g, CG {cg_x_m(fdm) * 1000:.0f} mm aft of the firewall")

    thrust, rpm = static_thrust_n(load(args.model))
    print(f"Static thrust {thrust:.1f} N at {rpm:.0f} rpm, thrust/weight {thrust / (m * 9.81):.2f}")

    print("Level trim:  airspeed m/s   alpha deg   throttle   elevator (-1..1, + = nose down)")
    for v in args.speeds:
        try:
            t = trim_level(load(args.model), v)
            print(f"             {v:12.1f} {t.alpha_deg:11.1f} {t.throttle:10.2f} {t.elevator_norm:10.2f}")
        except ValueError as e:
            print(f"             {v:12.1f}   {e}")

    p = roll_rate_dps(load(args.model), args.roll_speed)
    print(f"Full-aileron roll rate at {args.roll_speed:.0f} m/s: {p:.0f} deg/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
