# Viewing flights in 3D

There are two ways to see a flight in 3D. Use the first one by default.

| | Log replay (`view3d.py`) | Live view (FlightGear) |
|---|---|---|
| What you get | Interactive 3D page in the browser: path colored by roll, plane models showing attitude, Play button and time slider | A plane model flying live in a flight-sim window while SITL runs |
| Works on | Windows (WSL2), Mac, Linux, same steps | Needs FlightGear installed; on WSL2 it needs extra networking setup |
| Real flight logs | Yes, same script | No |
| Good for | Checking a maneuver, comparing runs, figures for reports | Watching a run as it happens, demos |

## 1. Log replay (recommended)

`sim/tools/view3d.py` reads a dataflash log (`.BIN`) or telemetry log (`.tlog`) and writes an HTML file next to it, then opens it in your browser. Everything is in that one file, so you can also send it to a teammate.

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

## 2. Live view with FlightGear (optional)

ArduPilot SITL can stream the plane's position to [FlightGear](https://www.flightgear.org/), a free flight simulator, which then draws it live. This has not been tried on our setup yet.

1. Install FlightGear (Windows or Mac installer from the FlightGear site).
2. Start SITL with the view turned on:

   ```bash
   sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC --enable-fgview
   ```

3. Start FlightGear with ArduPilot's helper script, from the `ardupilot` folder: `Tools/autotest/fg_plane_view.sh` on Mac or Linux, or `Tools\autotest\fg_plane_view.bat` on Windows. It tells FlightGear to listen on UDP port 5503 and take the plane's position from SITL instead of flying its own.

**WSL2 note.** SITL sends to `127.0.0.1:5503`. If WSL uses mirrored networking (`networkingMode=mirrored` in `.wslconfig`), a Windows FlightGear receives this with no changes. Without mirrored networking, the packets stay inside WSL; either turn mirrored networking on, or install FlightGear inside Ubuntu (`sudo apt install flightgear`, WSLg shows its window) and run `fg_plane_view.sh` there. The FlightGear scenery will not match the ARC field exactly; it is the plane's motion that matters.

Other live options exist (RealFlight as the physics engine, or Mission Planner's map), but RealFlight costs money and only runs on Windows, and Mission Planner's map is 2D, so they are not part of the team setup.
