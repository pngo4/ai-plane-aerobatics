# Viewing flights in 3D

The default is to watch the plane fly live in FlightGear while SITL runs. After a flight, the log replay page lets you go back and look closely at one maneuver.

| | Live view (FlightGear) | Log replay (`view3d.py`) |
|---|---|---|
| What you get | The plane flying live in a flight-sim window over the ARC field, in sync with SITL | Interactive 3D page in the browser: path colored by roll, plane models showing attitude, Play button and time slider |
| When | While SITL is running | After the flight, from the log |
| Works on | Windows (SITL in WSL2), Mac, Linux | Windows (WSL2), Mac, Linux |
| Real flight logs | No | Yes, same script |

## 1. Live view with FlightGear (default)

SITL streams the plane's position and attitude to [FlightGear](https://www.flightgear.org/), a free flight simulator, which draws it. FlightGear does no physics here: SITL still flies the plane, FlightGear only shows it.

### One-time setup

1. Install FlightGear from https://www.flightgear.org/download/. On Windows, use the normal Windows installer, not the Ubuntu one. On a Mac, drag `FlightGear.app` into Applications.
2. The first run downloads scenery for the field (TerraSync), so the ground may be blank for a minute.

### Every time

**1. Start FlightGear first.** From the repo folder:

- Windows: double-click `sim\tools\fg_view.bat`, or run it from a Windows terminal. When Windows Firewall asks about FlightGear, allow both private **and public** networks. WSL's network counts as public, and without this the plane never shows up.
- Mac or Linux: `./sim/tools/fg_view.sh`

FlightGear opens over the ARC field and waits for SITL.

**2. Start SITL with the view turned on** (Ubuntu terminal).

Windows (WSL2), where SITL has to send to the Windows side:

```bash
WIN_IP=$(ip route show default | awk '{print $3}')
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC --enable-fgview -A "--fg $WIN_IP"
```

If your WSL uses mirrored networking (`networkingMode=mirrored` in `.wslconfig`), leave off the `-A "--fg $WIN_IP"` part.

Mac or Linux, with SITL and FlightGear on the same machine:

```bash
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC --enable-fgview
```

**3. Fly** as usual, for example `python3 sim/tools/fly_roll.py`. The plane in FlightGear moves with SITL.

### Using the FlightGear window

- `v` cycles the camera views. The chase and "Helicopter" views are the best for watching a roll. `Ctrl+v` goes back to the cockpit.
- `x` / `Shift+x` zooms in and out. Drag with the right mouse button to look around.
- The plane model is the Rascal, an R/C plane that ships with ArduPilot. The scripts find it in `~/ardupilot` (inside WSL on Windows). If they can't find it, they fall back to FlightGear's built-in Cessna. Only the motion comes from SITL; the model is just the picture. `--aircraft=ufo` after the script name swaps in another model.
- The scenery comes from map data, not satellite photos, so the campus shows up as generic terrain. The field location and height are right, but it won't look like UCI.
- FlightGear's ground height can differ a few meters from SITL's, so on the runway the plane may look slightly sunk or floating. In the air this doesn't matter.

### If the plane doesn't show up

- Start FlightGear before SITL, and check that SITL was started with `--enable-fgview`.
- On Windows, check the firewall: Windows Security > Firewall > Allow an app, and make sure FlightGear (`fgfs.exe`) is ticked for Public.
- Check `WIN_IP` with `echo $WIN_IP`. It should look like `172.x.x.1`.
- As a fallback, FlightGear can also run inside Ubuntu (`sudo apt install flightgear`, then `./sim/tools/fg_view.sh`, with no `-A` part). It is slower because WSL draws the window.

## 2. Log replay after the flight

Use this to look closely at one maneuver, compare runs, or make a figure for a report. `sim/tools/view3d.py` reads a dataflash log (`.BIN`) or telemetry log (`.tlog`) and writes an HTML file next to it, then opens it in your browser. Everything is in that one file, so you can also send it to a teammate.

### Setup

From the repo folder with the project's Python environment active:

```bash
pip install -r requirements.txt
```

(`plotly` is the only new package.)

### Where the logs are

- **SITL**: `sim_vehicle.py` writes `.BIN` logs to `logs/` inside the folder you started it from (for example `~/ardupilot/ArduPlane/logs/`). The newest log has the highest number; `LASTLOG.TXT` holds that number. A new log starts each time the plane arms.
- **MAVProxy** also writes a `.tlog` in the folder it was started from.
- **Real plane**: download `.BIN` logs from the SD card or with Mission Planner (DataFlash Logs > Download).

### Run it

```bash
python3 sim/tools/view3d.py ~/ardupilot/ArduPlane/logs/00000003.BIN
```

It prints the mode changes and trick messages with their times. For example (your times will differ):

```
     12.4 s  mode FBWA
     41.9 s  mode RTL
     97.2 s  mode FBWA
     97.3 s  Trick 1 started (Straight Roll)
    101.3 s  Finishing Straight Roll!
```

Then zoom in on one maneuver:

```bash
python3 sim/tools/view3d.py ~/ardupilot/ArduPlane/logs/00000003.BIN --from 95 --to 106 --every 0.5
```

| Option | Default | Meaning |
|---|---|---|
| `--from`, `--to` | whole log | Time window, seconds from log start |
| `--every` | 2 | Seconds between plane models along the path (0 for none) |
| `--scale` | auto | Plane model size; 1 is about a 1 m wingspan. By default it is sized to the scene, so it is drawn larger than life |
| `--speed` | 1 | Replay speed for the Play button |
| `--fps` | 10 | Replay frames per second of flight |
| `-o` | next to the log | Output HTML path |
| `--no-open` | | Write the file without opening it |

### Reading the page

- Axes are meters from home: east, north, up, at true scale. The green square is the ground at home altitude, and the faint line under the path is the ground track.
- The path color is the roll angle: white is wings level, red and blue are banked one way or the other, and the darkest colors are inverted.
- On the plane models the left wing is red, the right wing is green and the fin is dark, so you can tell which way is up.
- Drag to rotate, scroll to zoom, hover the path for time, altitude and attitude. The camera icon (top right) saves a PNG.

On WSL2 the script hands the HTML to Windows, so it opens in your normal Windows browser.

Other live options exist (RealFlight as the physics engine, or Mission Planner's map), but RealFlight costs money and only runs on Windows, and Mission Planner's map is 2D, so they are not part of the team setup.
