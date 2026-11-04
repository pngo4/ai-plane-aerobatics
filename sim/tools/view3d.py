#!/usr/bin/env python3
"""Replay a flight log in 3D in your web browser.

Reads an ArduPilot dataflash log (.BIN) or a telemetry log (.tlog) and writes
an HTML player next to it: the plane flies along its path with a trail colored
by roll angle, a chase camera follows it, and buttons jump to each trick and
mode change. Space plays/pauses, arrow keys step 1 s. Works for SITL logs and
real flight logs.

    python3 sim/tools/view3d.py logs/00000003.BIN
    python3 sim/tools/view3d.py logs/00000003.BIN --from 95 --to 120
    ./aero view                      # newest SITL log

The page loads the three.js 3D library from the internet when it opens.
"""

import argparse
import json
import math
import os
import subprocess
import sys
import webbrowser

import numpy as np
from pymavlink import mavutil

from log_io import open_flight_log

EARTH_RADIUS = 6378137.0


# ---------------------------------------------------------------- log reading

def read_log(path):
    """Return dict of numpy arrays: t, lat, lon, alt, roll, pitch, yaw (deg),
    plus lists of (t, text) events. Times are seconds from the first sample."""
    with open_flight_log(path) as mlog:
        return _read_log(path, mlog)


def _read_log(path, mlog):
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


# ---------------------------------------------------------------- page

TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "view3d_template.html")
MAX_RATE = 25.0   # samples per second kept in the page


def build_page(d, east, north, up, args, title):
    t = d["t"]
    # Thin to MAX_RATE so long flights stay light.
    keep = [0]
    for i in range(1, len(t)):
        if t[i] - t[keep[-1]] >= 1.0 / MAX_RATE:
            keep.append(i)
    k = np.array(keep)

    # Speed over ground from the position track, lightly smoothed.
    dt = np.gradient(t)
    dt[dt <= 0] = 1e-3
    spd = np.hypot(np.gradient(east) / dt, np.gradient(north) / dt)
    spd = np.convolve(spd, np.ones(9) / 9, mode="same")

    roll_u = np.degrees(np.unwrap(np.radians(d["roll"])))   # smooth through +-180
    span = max(np.ptp(east), np.ptp(north), 50.0)
    scale = args.scale if args.scale else max(1.0, span / 50.0)

    events, modes = [], []
    for et, txt in d["events"]:
        if not (t[0] - 1 <= et <= t[-1] + 1):
            continue
        low = txt.lower()
        if low.startswith("mode"):
            modes.append([round(et, 2), txt[5:]])
            events.append([round(et, 2), txt])
        elif "trick" in low or low.startswith(("starting", "finishing")) or "abort" in low \
                or "fence" in low:
            events.append([round(et, 2), txt])

    start = None
    for et, txt in events:
        if "started" in txt.lower() or txt.lower().startswith("starting"):
            start = max(t[0], et - 3)
            break

    r2 = lambda a: [round(float(x), 2) for x in a]
    data = {
        "t": r2(t[k]), "e": r2(east[k]), "n": r2(north[k]), "u": r2(up[k]),
        "roll": r2(d["roll"][k]), "rollu": r2(roll_u[k]), "pitch": r2(d["pitch"][k]),
        "yaw": r2(d["yaw"][k]), "spd": r2(spd[k]),
        "events": events, "modes": modes, "start": start,
    }
    with open(TEMPLATE, encoding="utf-8") as f:
        page = f.read()
    return (page.replace("__TITLE__", title)
                .replace("__SCALE__", f"{scale:.2f}")
                .replace("__DATA__", json.dumps(data, separators=(",", ":"))))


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
    p.add_argument("--scale", type=float, default=None,
                   help="plane model size; 1 = about 1 m wingspan, real size "
                        "(default: sized to the flight so it is easy to see)")
    p.add_argument("-o", "--out", help="output HTML (default: next to the log, .html)")
    p.add_argument("--no-open", action="store_true", help="write the HTML but don't open it")
    return p.parse_args()


def main():
    args = parse_args()
    d = read_log(args.log)

    print(f"{args.log}: {d['t'][-1]:.1f} s of flight data")
    for et, txt in d["events"]:
        low = txt.lower()
        if low.startswith(("mode", "starting", "finishing")) or any(
                w in low for w in ("trick", "abort", "fence")):
            print(f"  {et:7.1f} s  {txt}")

    lo = d["t"][0] if args.t_from is None else args.t_from
    hi = d["t"][-1] if args.t_to is None else args.t_to
    east, north, up = to_local(d)  # origin from the full log, so home stays home
    sel = (d["t"] >= lo) & (d["t"] <= hi)
    if sel.sum() < 2:
        sys.exit(f"No data between {lo} and {hi} s.")
    for k in ("t", "roll", "pitch", "yaw"):
        d[k] = d[k][sel]
    east, north, up = east[sel], north[sel], up[sel]

    title = f"{os.path.basename(args.log)}  ({lo:.0f}-{hi:.0f} s)"
    out = args.out or os.path.splitext(args.log)[0] + ".html"
    with open(out, "w", encoding="utf-8") as f:
        f.write(build_page(d, east, north, up, args, title))
    print(f"Wrote {out}")
    if not args.no_open:
        open_in_browser(out)


if __name__ == "__main__":
    main()
