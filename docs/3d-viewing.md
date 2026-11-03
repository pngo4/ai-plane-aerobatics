# 3D viewing

| | FlightGear (live) | `view3d.py` (replay) |
|---|---|---|
| Source | SITL native-FDM stream, UDP 5503 | `.BIN` / `.tlog` log |
| Runs | During SITL | After the flight; works on real logs too |
| Command | `./aero sim` | `./aero view [log]` |

## FlightGear live view

FlightGear only renders. SITL does the physics.

**One-time setup:**

- Install FlightGear (Windows installer on Windows, not inside Ubuntu).
- The first launch unpacks data files and can sit on one file for a long time while Defender scans. Only cancel if there's no disk activity for about 15 minutes.
- The first flight at ARC downloads scenery for a minute or two.
- Windows Firewall: allow `fgfs.exe` on **Public** networks, since WSL traffic counts as public.
- Don't use the FlightGear launcher. `./aero sim` starts it with the right options.

**What `./aero sim` does:**

1. Starts `sim/tools/fg_view.bat` (Windows, via PowerShell) or `fg_view.sh`. The options are `--native-fdm=socket,in,10,,5503,udp --fdm=external`, ARC position, and the Rascal110-JSBSim model from `~/ardupilot/Tools/autotest/aircraft`. It falls back to c172p if that model is missing.
2. Runs `start_sitl.sh`, which passes `--enable-fgview` plus `-A "--fg <host IP>"` on WSL2 NAT. Mirrored networking is detected automatically.

Manual equivalent:

```bash
cd ~/ardupilot/ArduPlane
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC --enable-fgview \
  -A "--fg $(ip route show default | awk '{print $3}')"   # -A part: WSL2 NAT only
```

**Controls:** `v` cycles views (chase or Helicopter are best), `Ctrl+v` goes back to the cockpit, `x`/`Shift+x` zooms, right-drag looks around.

**Notes:**

- Scenery is OSM-based terrain, not imagery.
- ARC alt 45 m matches FlightGear's ground. An older `locations.txt` with 20 m puts the plane underground; rerun `./aero setup` to fix it.
- Ignore the fuel and cabin warnings from the model.

### Troubleshooting

| Check | Expect |
|---|---|
| ArduPlane window | `FGView: <ip>:5503` line |
| Firewall | `fgfs.exe` allowed on Public |
| `ip route show default` | `172.x.x.1` |
| Fallback | `sudo apt install flightgear` in Ubuntu, then `./sim/tools/fg_view.sh` (slower) |

## Log replay

```bash
./aero view                                   # newest SITL log
./aero view ~/ardupilot/ArduPlane/logs/00000012.BIN
./aero view --from 95 --to 106                # time window (s)
```

It writes a self-contained HTML file next to the log (three.js loads from a CDN) and opens it in the default browser. It also prints mode changes and trick messages with times. Playback starts 3 s before the first trick.

| Control | Action |
|---|---|
| Space, slider, arrows | Play/pause, scrub, ±1 s |
| Speed menu | 0.25× to 4× |
| Jump to | Seek to a trick or mode change |
| Cameras | Chase, Side, Free (orbit), Path (overview) |

The trail is colored by roll: white is level, red and blue are banked, dark is inverted. The left wing is red and the right wing green. The model is enlarged; `--scale 1` shows about 1 m span.

**Logs:** SITL writes `~/ardupilot/ArduPlane/logs/*.BIN`, one per arm. MAVProxy writes a `.tlog` in its working folder. On the real plane, take them from the SD card or Mission Planner (DataFlash Logs, Download).
