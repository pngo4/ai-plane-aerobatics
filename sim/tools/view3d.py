#!/usr/bin/env python3
"""Replay a flight log in 3D in your web browser.

Reads an ArduPilot dataflash log (.BIN) or a telemetry log (.tlog) and writes
an interactive HTML page: the flight path colored by roll angle, small plane
models along the path showing the attitude, and a Play button that flies a
plane along the path. Drag to rotate, scroll to zoom. The camera icon in the
page's toolbar saves a PNG for reports.

Works the same for SITL logs and for real flight logs.

    python3 sim/tools/view3d.py logs/00000003.BIN                # whole flight
    python3 sim/tools/view3d.py logs/00000003.BIN --from 95 --to 120
    python3 sim/tools/view3d.py flight.tlog --scale 5 --every 0.5

Without --from/--to the script prints the mode changes and trick messages with
their times, so you can pick a window around one maneuver.
"""

import argparse
import math
import os
import subprocess
import sys
import webbrowser

import numpy as np
import plotly.graph_objects as go
from pymavlink import mavutil

EARTH_RADIUS = 6378137.0


# ---------------------------------------------------------------- log reading

def read_log(path):
    """Return dict of numpy arrays: t, lat, lon, alt, roll, pitch, yaw (deg),
    plus lists of (t, text) events. Times are seconds from the first sample."""
    mlog = mavutil.mavlink_connection(path, robust_parsing=True)
    is_bin = path.lower().endswith((".bin", ".log"))

    pos, att, events = [], [], []
    if is_bin:
        types = ["POS", "ATT", "MODE", "MSG"]
    else:
        types = ["GLOBAL_POSITION_INT", "ATTITUDE", "HEARTBEAT", "STATUSTEXT"]
    last_mode = None

    while True:
        m = mlog.recv_match(type=types)
        if m is None:
            break
        mt = m.get_type()
        if is_bin:
            t = m.TimeUS * 1e-6
            if mt == "POS":
                rel = getattr(m, "RelHomeAlt", None)
                pos.append((t, m.Lat, m.Lng, m.Alt, rel))
            elif mt == "ATT":
                att.append((t, m.Roll, m.Pitch, m.Yaw))
            elif mt == "MODE":
                events.append((t, f"mode {mlog.flightmode}"))
            elif mt == "MSG":
                events.append((t, m.Message))
        else:
            t = m._timestamp
            if mt == "GLOBAL_POSITION_INT":
                pos.append((t, m.lat * 1e-7, m.lon * 1e-7, m.alt * 1e-3, m.relative_alt * 1e-3))
            elif mt == "ATTITUDE":
                att.append((t, math.degrees(m.roll), math.degrees(m.pitch), math.degrees(m.yaw)))
            elif mt == "HEARTBEAT":
                if m.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    continue
                mode = mavutil.mode_string_v10(m)
                if mode != last_mode:
                    events.append((t, f"mode {mode}"))
                    last_mode = mode
            elif mt == "STATUSTEXT":
                events.append((t, m.text))

    if len(pos) < 2 or len(att) < 2:
        sys.exit(f"{path}: not enough position/attitude data "
                 f"({len(pos)} position, {len(att)} attitude samples).")

    pos = np.array([(p[0], p[1], p[2], p[3], np.nan if p[4] is None else p[4]) for p in pos])
    att = np.array(att)
    t0 = min(pos[0, 0], att[0, 0])

    # Attitude is logged faster than position: put both on the attitude clock.
    t = att[:, 0]
    keep = (t >= pos[0, 0]) & (t <= pos[-1, 0])
    t = t[keep]
    roll, pitch = att[keep, 1], att[keep, 2]
    yaw = np.degrees(np.unwrap(np.radians(att[keep, 3])))

    def at(col):
        return np.interp(t, pos[:, 0], pos[:, col])

    lat, lon, alt = at(1), at(2), at(3)
    rel = at(4) if not np.isnan(pos[:, 4]).any() else None

    return {
        "t": t - t0, "lat": lat, "lon": lon, "alt": alt, "rel": rel,
        "roll": roll, "pitch": pitch, "yaw": yaw,
        "events": [(et - t0, txt) for et, txt in events],
    }


def to_local(d):
    """Lat/lon/alt to east/north/up metres. Origin is home (first fix) on the ground."""
    lat0, lon0 = math.radians(d["lat"][0]), math.radians(d["lon"][0])
    east = (np.radians(d["lon"]) - lon0) * math.cos(lat0) * EARTH_RADIUS
    north = (np.radians(d["lat"]) - lat0) * EARTH_RADIUS
    if d["rel"] is not None:
        up = d["rel"]
    else:
        up = d["alt"] - d["alt"][0]
    return east, north, up


# ---------------------------------------------------------------- plane model

# Body frame: x forward, y right wing, z down. Units: metres for a ~1 m span plane.
_V = np.array([
    [0.45, 0.0, 0.0],    # 0 nose
    [-0.55, 0.0, 0.0],   # 1 tail
    [0.10, -0.5, 0.0],   # 2 left wing leading tip
    [-0.10, -0.5, 0.0],  # 3 left wing trailing tip
    [0.10, 0.5, 0.0],    # 4 right wing leading tip
    [-0.10, 0.5, 0.0],   # 5 right wing trailing tip
    [0.15, 0.0, 0.0],    # 6 wing root leading
    [-0.15, 0.0, 0.0],   # 7 wing root trailing
    [-0.40, -0.2, 0.0],  # 8 left stab tip
    [-0.40, 0.2, 0.0],   # 9 right stab tip
    [-0.55, 0.0, -0.22], # 10 fin top (up is -z)
    [-0.35, 0.0, 0.0],   # 11 fin root front
])
# Triangles and the color of each: left half grey-red, right half grey-green
# (like nav lights), fin dark so "up" is easy to see.
_TRI = [
    (0, 6, 2, "#c0392b"), (6, 7, 2, "#c0392b"), (7, 3, 2, "#c0392b"),   # left wing + nose
    (0, 4, 6, "#27ae60"), (6, 4, 7, "#27ae60"), (7, 4, 5, "#27ae60"),   # right wing + nose
    (1, 8, 11, "#7f8c8d"), (1, 11, 9, "#7f8c8d"),                       # stabilizer
    (1, 10, 11, "#2c3e50"),                                             # fin
]


def rotation(roll, pitch, yaw):
    """Body to NED rotation matrix from Euler angles in degrees (ZYX)."""
    r, p, y = np.radians([roll, pitch, yaw])
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def plane_mesh(e, n, u, roll, pitch, yaw, scale, **kw):
    ned = (rotation(roll, pitch, yaw) @ (_V * scale).T).T
    x = e + ned[:, 1]      # east
    y = n + ned[:, 0]      # north
    z = u - ned[:, 2]      # up
    return go.Mesh3d(
        x=x, y=y, z=z,
        i=[a for a, _, _, _ in _TRI], j=[b for _, b, _, _ in _TRI], k=[c for _, _, c, _ in _TRI],
        facecolor=[c for _, _, _, c in _TRI], flatshading=True, showscale=False,
        hoverinfo="skip", **kw)


# ---------------------------------------------------------------- figure

def build_figure(d, east, north, up, args, title):
    t = d["t"]
    traces = []

    # Equal-scale axes, padded so a thin slice (one straight roll) is still easy to view.
    lo = np.array([east.min(), north.min(), 0.0])
    hi = np.array([east.max(), north.max(), max(up.max(), 1.0)])
    if args.show_home:
        lo[:2], hi[:2] = np.minimum(lo[:2], 0), np.maximum(hi[:2], 0)
    span = max((hi - lo).max(), 10.0)
    if args.scale is None:
        args.scale = span / 25.0      # plane drawn about 1/25 of the scene
    size = np.maximum(hi - lo, 0.4 * span) + 0.1 * span
    mid = (lo + hi) / 2
    lo, hi = mid - size / 2, mid + size / 2
    lo[2] = min(0.0, float(up.min()))  # ground (home altitude) at the bottom
    hi[2] = lo[2] + size[2]
    ranges = [[float(a), float(b)] for a, b in zip(lo, hi)]

    # Ground grid at home altitude.
    gx, gy = np.array(ranges[0]), np.array(ranges[1])
    traces.append(go.Surface(x=gx, y=gy, z=np.zeros((2, 2)), showscale=False, opacity=0.25,
                             colorscale=[[0, "#6ab04c"], [1, "#6ab04c"]], hoverinfo="skip",
                             name="ground"))
    if args.show_home:
        traces.append(go.Scatter3d(x=[0], y=[0], z=[0], mode="markers+text", text=["home"],
                                   marker=dict(size=4, color="black"), name="home",
                                   textposition="top center"))

    # Path colored by roll angle.
    hover = [f"t {tt:.1f} s<br>alt {zz:.1f} m<br>roll {r:.0f}°  pitch {p:.0f}°  yaw {y % 360:.0f}°"
             for tt, zz, r, p, y in zip(t, up, d["roll"], d["pitch"], d["yaw"])]
    traces.append(go.Scatter3d(
        x=east, y=north, z=up, mode="lines", name="path",
        line=dict(width=5, color=d["roll"], colorscale="RdBu", cmin=-180, cmax=180,
                  colorbar=dict(title="roll (deg)", len=0.6, x=1.0)),
        text=hover, hoverinfo="text"))

    # Shadow on the ground helps judge position.
    traces.append(go.Scatter3d(x=east, y=north, z=np.zeros_like(up), mode="lines",
                               line=dict(width=2, color="rgba(0,0,0,0.2)"), hoverinfo="skip",
                               name="ground track"))

    # Plane models every --every seconds.
    if args.every > 0:
        next_t = t[0]
        first = True
        for i in range(len(t)):
            if t[i] >= next_t:
                traces.append(plane_mesh(east[i], north[i], up[i], d["roll"][i], d["pitch"][i],
                                         d["yaw"][i], args.scale, opacity=0.9,
                                         name="attitude", legendgroup="attitude",
                                         showlegend=first))
                first = False
                next_t = t[i] + args.every

    # Animated plane (the last trace, updated by the frames).
    traces.append(plane_mesh(east[0], north[0], up[0], d["roll"][0], d["pitch"][0], d["yaw"][0],
                             args.scale * 1.5, name="replay", showlegend=True))
    anim_index = len(traces) - 1

    frames, steps = [], []
    step = max(1, int(round((len(t) / max(t[-1] - t[0], 1e-3)) / args.fps)))
    for i in range(0, len(t), step):
        name = f"{t[i]:.1f}"
        frames.append(go.Frame(name=name, traces=[anim_index], data=[plane_mesh(
            east[i], north[i], up[i], d["roll"][i], d["pitch"][i], d["yaw"][i],
            args.scale * 1.5)]))
        steps.append(dict(method="animate", label=name,
                          args=[[name], dict(mode="immediate", frame=dict(duration=0, redraw=True),
                                             transition=dict(duration=0))]))

    frame_ms = 1000.0 / args.fps / args.speed
    fig = go.Figure(data=traces, frames=frames)
    fig.update_layout(
        title=title,
        scene=dict(xaxis=dict(title="east (m)", range=ranges[0]),
                   yaxis=dict(title="north (m)", range=ranges[1]),
                   zaxis=dict(title="up (m)", range=ranges[2]),
                   aspectmode="manual",
                   aspectratio=dict(x=float(size[0] / size.max()), y=float(size[1] / size.max()),
                                    z=float(size[2] / size.max()))),
        legend=dict(x=0, y=1),
        margin=dict(l=0, r=0, t=40, b=0),
        updatemenus=[dict(type="buttons", x=0.05, y=0.02, xanchor="left", yanchor="bottom",
                          direction="left", buttons=[
            dict(label="Play", method="animate",
                 args=[None, dict(frame=dict(duration=frame_ms, redraw=True),
                                  transition=dict(duration=0), fromcurrent=True)]),
            dict(label="Pause", method="animate",
                 args=[[None], dict(frame=dict(duration=0, redraw=False), mode="immediate")]),
        ])],
        sliders=[dict(steps=steps, x=0.2, len=0.78, y=0.02, currentvalue=dict(prefix="t = ",
                                                                              suffix=" s"))],
    )
    return fig


# ---------------------------------------------------------------- main

def open_in_browser(path):
    path = os.path.abspath(path)
    try:
        with open("/proc/version") as f:
            wsl = "microsoft" in f.read().lower()
    except OSError:
        wsl = False
    if wsl:
        # WSL has no browser of its own: open the file in Windows' default web
        # browser (looked up from the https handler, so a .html file association
        # pointing at Notepad doesn't matter). Falls back to Edge.
        try:
            win = subprocess.check_output(["wslpath", "-w", path], text=True).strip()
            ps = (
                "$f = '" + win.replace("'", "''") + "'; $exe = $null; try { "
                "$id = (Get-ItemProperty 'HKCU:\\Software\\Microsoft\\Windows\\Shell\\Associations"
                "\\UrlAssociations\\https\\UserChoice').ProgId; "
                "$cmd = (Get-ItemProperty \"Registry::HKEY_CLASSES_ROOT\\$id\\shell\\open\\command\").'(default)'; "
                "$exe = ($cmd -split '\"')[1] } catch {}; "
                "if ($exe -and (Test-Path $exe)) { Start-Process -FilePath $exe -ArgumentList ('\"' + $f + '\"') } "
                "else { Start-Process msedge -ArgumentList ('\"' + $f + '\"') }"
            )
            subprocess.run(["powershell.exe", "-NoProfile", "-Command", ps], check=False, cwd="/mnt/c")
            return
        except (OSError, subprocess.CalledProcessError):
            pass
    webbrowser.open("file://" + path)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", help=".BIN dataflash log or .tlog telemetry log")
    p.add_argument("--from", dest="t_from", type=float, help="start time, s from log start")
    p.add_argument("--to", dest="t_to", type=float, help="end time, s from log start")
    p.add_argument("--every", type=float, default=2.0,
                   help="seconds between plane models on the path; 0 = none (default 2)")
    p.add_argument("--scale", type=float, default=None,
                   help="plane model size; 1 = about 1 m wingspan, real size "
                        "(default: sized to the scene so it is visible)")
    p.add_argument("--fps", type=float, default=10.0, help="replay frames per second of flight")
    p.add_argument("--speed", type=float, default=1.0, help="replay speed, 2 = twice real time")
    p.add_argument("-o", "--out", help="output HTML (default: next to the log, .html)")
    p.add_argument("--no-open", action="store_true", help="write the HTML but don't open it")
    return p.parse_args()


def main():
    args = parse_args()
    d = read_log(args.log)

    print(f"{args.log}: {d['t'][-1]:.1f} s of flight data")
    if args.t_from is None and args.t_to is None:
        for et, txt in d["events"]:
            low = txt.lower()
            if low.startswith(("mode", "starting", "finishing")) or any(
                    w in low for w in ("trick", "abort", "fence")):
                print(f"  {et:7.1f} s  {txt}")
        print("Use --from/--to to zoom in on one maneuver.")

    lo = d["t"][0] if args.t_from is None else args.t_from
    hi = d["t"][-1] if args.t_to is None else args.t_to
    east, north, up = to_local(d)  # origin from the full log, so home stays home
    sel = (d["t"] >= lo) & (d["t"] <= hi)
    if sel.sum() < 2:
        sys.exit(f"No data between {lo} and {hi} s.")
    for k in ("t", "roll", "pitch", "yaw"):
        d[k] = d[k][sel]
    east, north, up = east[sel], north[sel], up[sel]

    args.show_home = args.t_from is None and args.t_to is None
    title = f"{os.path.basename(args.log)}  ({lo:.1f}–{hi:.1f} s)"
    fig = build_figure(d, east, north, up, args, title)

    out = args.out or os.path.splitext(args.log)[0] + ".html"
    fig.write_html(out, include_plotlyjs=True, auto_play=False)
    print(f"Wrote {out}")
    if not args.no_open:
        open_in_browser(out)


if __name__ == "__main__":
    main()
