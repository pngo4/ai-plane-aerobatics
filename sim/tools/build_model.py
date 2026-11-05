#!/usr/bin/env python3
"""Build a JSBSim airframe from its settings file.

Reads sim/models/<name>/<name>.ini (mass, CG, inertia, geometry, throws, motor,
aero coefficients) and writes sim/models/<name>/<name>.xml and Engines/motor.xml
from sim/tools/airframe_template.xml. Both outputs are generated: edit the .ini.
`./aero sim --model <name>` and `./aero model <name>` run this first.

New airframe: copy sim/models/ft3d to sim/models/<name>, rename the .ini, edit it.

    python3 sim/tools/build_model.py               # ft3d
    python3 sim/tools/build_model.py ft3d
"""

import argparse
import configparser
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from string import Template

MODELS_DIR = Path(__file__).resolve().parents[1] / "models"
TEMPLATE = Path(__file__).resolve().parent / "airframe_template.xml"
FT2_PER_M2 = 10.7639
IN_TO_M = 0.0254

# Every key the .ini must have, by section. Missing or extra keys are errors.
SCHEMA = {
    "geometry": ["wing_span_mm", "wing_chord_mm", "wing_le_x_mm", "htail_area_cm2",
                 "vtail_area_cm2", "tail_arm_mm", "fin_height_mm", "fuselage_side_area_cm2",
                 "prop_x_mm"],
    "mass": ["mass_g", "cg_aft_of_le_mm", "cg_z_mm", "ixx_kgm2", "iyy_kgm2", "izz_kgm2"],
    "controls": ["aileron_throw_deg", "elevator_throw_deg", "rudder_throw_deg",
                 "full_throw_effectiveness"],
    "propulsion": ["motor_power_w", "propeller", "prop_wash_on_tail"],
    "gear": ["main_x_mm", "main_half_track_mm", "main_z_mm", "tail_x_mm", "tail_z_mm"],
    "aero": ["cl_alpha_per_rad", "alpha_stall_deg", "cd0", "oswald", "neutral_point_pct_mac",
             "cy_beta", "cl_beta", "cl_p", "cl_r", "cl_aileron", "cl_rudder", "cm_q",
             "cm_alphadot", "cm_elevator", "cl_q", "cl_elevator", "cn_beta", "cn_p", "cn_r",
             "cn_rudder", "cn_aileron", "cy_rudder"],
}
TEXT_KEYS = {"propeller"}
POSITIVE_KEYS = {"wing_span_mm", "wing_chord_mm", "htail_area_cm2", "vtail_area_cm2",
                 "tail_arm_mm", "fin_height_mm", "fuselage_side_area_cm2", "mass_g",
                 "ixx_kgm2", "iyy_kgm2", "izz_kgm2", "aileron_throw_deg", "elevator_throw_deg",
                 "rudder_throw_deg", "full_throw_effectiveness", "motor_power_w",
                 "cl_alpha_per_rad", "alpha_stall_deg", "cd0", "oswald"}


def read_settings(path: Path) -> dict:
    """Parse and validate an airframe .ini into a flat dict (numbers as float)."""
    cp = configparser.ConfigParser(inline_comment_prefixes=("#",))
    if not cp.read(path):
        raise FileNotFoundError(f"no settings file {path}")
    out = {}
    for section, keys in SCHEMA.items():
        if not cp.has_section(section):
            raise ValueError(f"{path.name}: missing section [{section}]")
        extra = set(cp[section]) - set(keys)
        if extra:
            raise ValueError(f"{path.name} [{section}]: unknown keys {sorted(extra)}")
        for k in keys:
            if k not in cp[section]:
                raise ValueError(f"{path.name} [{section}]: missing {k}")
            raw = cp[section][k].strip()
            if k in TEXT_KEYS:
                out[k] = raw
                continue
            try:
                out[k] = float(raw)
            except ValueError:
                raise ValueError(f"{path.name} [{section}] {k} = {raw!r} is not a number") from None
            if k in POSITIVE_KEYS and out[k] <= 0:
                raise ValueError(f"{path.name} [{section}] {k} must be > 0")
    if not 5 <= out["alpha_stall_deg"] <= 20:
        raise ValueError("alpha_stall_deg must be 5-20 (the post-stall table starts at 30 deg)")
    for s in ("aileron", "elevator", "rudder"):
        if not 10 < out[f"{s}_throw_deg"] <= 60:
            raise ValueError(f"{s}_throw_deg must be over 10 and at most 60")
    if out["full_throw_effectiveness"] > 1:
        raise ValueError("full_throw_effectiveness must be 0-1")
    return out


def _table(rows: list[tuple[float, float]]) -> str:
    return "\n".join(f"                            {x:8.4f} {y:9.4f}" for x, y in rows)


def _odd(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Mirror (x, y) points for x > 0 to an odd function over +-x, with (0, 0)."""
    pos = sorted(points)
    return [(-x, -y) for x, y in reversed(pos)] + [(0.0, 0.0)] + pos


def _even(points: list[tuple[float, float]], y0: float) -> list[tuple[float, float]]:
    pos = sorted(points)
    return [(-x, y) for x, y in reversed(pos)] + [(0.0, y0)] + pos


def lift_table(cl_alpha: float, alpha_stall_deg: float) -> list[tuple[float, float]]:
    """CL(alpha), alpha in rad over +-pi: linear to the stall, flat plate sin(2 alpha) past it."""
    a_s = math.radians(alpha_stall_deg)
    cl_max = cl_alpha * a_s
    pts = [(a_s, cl_max),
           (math.radians(alpha_stall_deg + 2), 0.81 * cl_max),
           (math.radians(alpha_stall_deg + 7), 0.71 * cl_max)]
    pts += [(math.radians(d), math.sin(2 * math.radians(d))) for d in (30, 45, 90, 135, 180)]
    return _odd(pts)


def drag_table(cl_alpha: float, alpha_stall_deg: float, cd0: float, oswald: float,
               aspect_ratio: float) -> list[tuple[float, float]]:
    """CD(alpha) over +-pi: CD0 + induced below the stall, CD0 + 2 sin^2(alpha) past it."""
    k = 1 / (math.pi * oswald * aspect_ratio)
    attached = [d for d in (5.0, 10.0) if d < alpha_stall_deg] + [alpha_stall_deg]
    pts = [(math.radians(d), cd0 + k * (cl_alpha * math.radians(d)) ** 2) for d in attached]
    for d in (alpha_stall_deg + 2, alpha_stall_deg + 7, 30, 45, 90, 135, 150):
        pts.append((math.radians(d), cd0 + 2 * math.sin(math.radians(d)) ** 2))
    pts.append((math.pi, cd0 + 0.03))
    return _even(pts, cd0)


def pitch_poststall_table(alpha_stall_deg: float) -> list[tuple[float, float]]:
    """Extra nose-down Cm past the stall from the tail and the aft-moving wing centre of pressure."""
    pts = [(math.radians(alpha_stall_deg + 2), 0.0), (math.radians(30), -0.25),
           (math.radians(45), -0.40), (math.radians(90), -0.55),
           (math.radians(135), -0.35), (math.pi, 0.0)]
    return _odd(pts)


def side_force_table(cy_beta: float) -> list[tuple[float, float]]:
    """CY(beta), beta in rad over +-90 deg: linear to 20 deg, knife-edge peak at 45 deg."""
    b20 = math.radians(20)
    return _odd([(b20, cy_beta * b20), (math.radians(45), 2.5 * cy_beta * b20),
                 (math.pi / 2, 0.0)])


def sideslip_drag_table(side_area_ratio: float) -> list[tuple[float, float]]:
    """CD(beta): broadside flat-plate drag of fuselage side + fin, 1.2 x area ratio x sin^2(beta)."""
    return _even([(math.radians(d), 1.2 * side_area_ratio * math.sin(math.radians(d)) ** 2)
                  for d in (15, 30, 45, 90)], 0.0)


def effectiveness_table(throw_deg: float, full_throw_eff: float) -> list[tuple[float, float]]:
    """Effective vs actual deflection, rad: 1:1 to 10 deg, full_throw_eff x throw at full throw."""
    t = math.radians(throw_deg)
    full = full_throw_eff * t
    return _odd([(math.radians(10), min(math.radians(10), full)), (t, full),
                 (1.5 * t, 1.09 * full)])


def prop_diameter_m(name: str, propeller: str) -> float:
    """Diameter from sim/models/<name>/Engines/<propeller>.xml (sets the slipstream on the tail)."""
    path = MODELS_DIR / name / "Engines" / f"{propeller}.xml"
    if not path.is_file():
        raise FileNotFoundError(f"propeller file {path} not found")
    d = ET.parse(path).find("diameter")
    if d is None or d.get("unit") != "IN":
        raise ValueError(f"{path.name}: needs <diameter unit=\"IN\">")
    return float(d.text) * IN_TO_M


def render(name: str, s: dict) -> str:
    """Fill the airframe template from validated settings."""
    span = s["wing_span_mm"] / 1000
    chord = s["wing_chord_mm"] / 1000
    area = span * chord
    le = s["wing_le_x_mm"] / 1000
    mass = s["mass_g"] / 1000
    # Gear sized for about 10 mm static deflection, damped near critical.
    main_k = mass * 9.81 / 2 / 0.010
    main_c = 2 * math.sqrt(main_k * mass / 2)
    tail_k = main_k / 2
    disk_ft2 = math.pi * (prop_diameter_m(name, s["propeller"]) / 2) ** 2 * FT2_PER_M2
    side_ratio = (s["fuselage_side_area_cm2"] + s["vtail_area_cm2"]) / 1e4 / area
    v = {
        "name": name, "ini_name": f"{name}.ini",
        "wing_area_m2": f"{area:.4f}", "wing_span_m": f"{span:.4f}", "wing_chord_m": f"{chord:.4f}",
        "half_span_m": f"{span / 2:.4f}", "tip_x_m": f"{le + chord / 2:.4f}",
        "htail_area_m2": f"{s['htail_area_cm2'] / 1e4:.4f}",
        "vtail_area_m2": f"{s['vtail_area_cm2'] / 1e4:.4f}",
        "tail_arm_m": f"{s['tail_arm_mm'] / 1000:.4f}",
        "fin_height_m": f"{s['fin_height_mm'] / 1000:.4f}",
        "aerorp_x_m": f"{le + s['neutral_point_pct_mac'] / 100 * chord:.4f}",
        "cg_x_m": f"{le + s['cg_aft_of_le_mm'] / 1000:.4f}",
        "cg_z_m": f"{s['cg_z_mm'] / 1000:.4f}",
        "mass_kg": f"{mass:.4f}",
        "ixx_kgm2": f"{s['ixx_kgm2']:.5f}", "iyy_kgm2": f"{s['iyy_kgm2']:.5f}",
        "izz_kgm2": f"{s['izz_kgm2']:.5f}",
        "main_x_m": f"{s['main_x_mm'] / 1000:.4f}",
        "main_half_track_m": f"{s['main_half_track_mm'] / 1000:.4f}",
        "main_z_m": f"{s['main_z_mm'] / 1000:.4f}",
        "tail_x_m": f"{s['tail_x_mm'] / 1000:.4f}", "tail_z_m": f"{s['tail_z_mm'] / 1000:.4f}",
        "main_spring_npm": f"{main_k:.1f}", "main_damping_nspm": f"{main_c:.2f}",
        "tail_spring_npm": f"{tail_k:.1f}", "tail_damping_nspm": f"{main_c / 2:.2f}",
        "prop_x_m": f"{s['prop_x_mm'] / 1000:.4f}",
        "propeller": s["propeller"],
        "prop_wash_on_tail": f"{s['prop_wash_on_tail']:.3f}",
        "inv_disk_area_ft2": f"{1 / disk_ft2:.4f}",
        "cl_alpha_table": _table(lift_table(s["cl_alpha_per_rad"], s["alpha_stall_deg"])),
        "cd_alpha_table": _table(drag_table(s["cl_alpha_per_rad"], s["alpha_stall_deg"],
                                            s["cd0"], s["oswald"], span / chord)),
        "cm_alpha_table": _table(pitch_poststall_table(s["alpha_stall_deg"])),
        "cy_beta_table": _table(side_force_table(s["cy_beta"])),
        "cd_beta_table": _table(sideslip_drag_table(side_ratio)),
    }
    for surf in ("aileron", "elevator", "rudder"):
        v[f"{surf}_throw_rad"] = f"{math.radians(s[f'{surf}_throw_deg']):.4f}"
        v[f"{surf}_eff_table"] = _table(effectiveness_table(s[f"{surf}_throw_deg"],
                                                            s["full_throw_effectiveness"]))
    for k in SCHEMA["aero"][5:]:
        v[k] = f"{s[k]:g}"
    return Template(TEMPLATE.read_text()).substitute(v)


def render_motor(s: dict) -> str:
    return ('<?xml version="1.0"?>\n'
            "<!-- GENERATED by sim/tools/build_model.py from motor_power_w. Do not edit. -->\n"
            '<electric_engine name="motor">\n'
            f'  <power unit="WATTS"> {s["motor_power_w"]:g} </power>\n'
            "</electric_engine>\n")


def build(name: str) -> Path:
    """Generate sim/models/<name>/<name>.xml and Engines/motor.xml; returns the model folder."""
    folder = MODELS_DIR / name
    s = read_settings(folder / f"{name}.ini")
    (folder / f"{name}.xml").write_text(render(name, s))
    (folder / "Engines" / "motor.xml").write_text(render_motor(s))
    return folder


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("model", nargs="?", default="ft3d", help="folder in sim/models (default ft3d)")
    args = p.parse_args()
    try:
        folder = build(args.model)
    except (FileNotFoundError, ValueError) as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    print(f"Built {folder / (args.model + '.xml')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
