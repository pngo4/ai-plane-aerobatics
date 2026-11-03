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
2. The very first launch unpacks FlightGear's data files ("Setup required data files"). This can sit on one file name for a long time while Windows Defender scans. Let it finish, and only cancel if Task Manager shows no disk activity for about 15 minutes.
3. The first flight at the field also downloads the scenery tile ("downloading scenery" on the splash screen), which takes a minute or two.
4. Don't use the FlightGear launcher window. It doesn't know about SITL. Always start FlightGear with the script below.

### Every time

The short version: `./aero sim` from the repo folder starts FlightGear and SITL together, then `./aero roll` in a second terminal. The steps below are what it does.

**1. Start FlightGear first.** From the repo folder:

- Windows: double-click `sim\tools\fg_view.bat`, or run it from a Windows terminal. When Windows Firewall asks about FlightGear, allow both private **and public** networks. WSL's network counts as public, and without this the plane never shows up.
- Mac or Linux: `./sim/tools/fg_view.sh`

FlightGear opens over the ARC field and waits for SITL.

**2. Start SITL** (Ubuntu or Mac terminal, from the repo folder):

```bash
./sim/tools/start_sitl.sh
```

This starts plane-3d at the ARC field with the FlightGear view on. On WSL2 it also sends the view to Windows' address, unless WSL uses mirrored networking. It always launches from `~/ardupilot/ArduPlane`, because that's where the aerobatics script and saved parameters live; SITL started from another folder has neither, and the trick never fires. Extra options are passed on to `sim_vehicle.py`, and `--no-fg` turns the view off.

<details><summary>The same thing by hand</summary>

```bash
cd ~/ardupilot/ArduPlane
WIN_IP=$(ip route show default | awk '{print $3}')    # WSL2 only
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC --enable-fgview -A "--fg $WIN_IP"
```

On Mac, Linux, or WSL with mirrored networking, leave off `-A "--fg $WIN_IP"`.

</details>

**3. Fly** as usual, for example `./aero roll` in a second terminal. The plane in FlightGear moves with SITL.

### Using the FlightGear window

- `v` cycles the camera views. The chase and "Helicopter" views are the best for watching a roll. `Ctrl+v` goes back to the cockpit.
- `x` / `Shift+x` zooms in and out. Drag with the right mouse button to look around.
- The plane model is the Rascal, an R/C plane that ships with ArduPilot. The scripts find it in `~/ardupilot` (inside WSL on Windows). If they can't find it, they fall back to FlightGear's built-in Cessna. Only the motion comes from SITL; the model is just the picture. `--aircraft=ufo` after the script name swaps in another model.
- The scenery comes from map data, not satellite photos, so the campus shows up as generic terrain. The field location and height are right, but it won't look like UCI.
- The ARC start altitude in `sim/locations.txt` (45 m) matches FlightGear's ground there. If you set up your locations file before this, update the ARC line in `~/.config/ardupilot/locations.txt` too, or the plane starts underground in FlightGear: `sed -i 's/^ARC=.*/ARC=33.64311,-117.82610,45,120/' ~/.config/ardupilot/locations.txt`
- The "out of fuel" and cabin temperature messages come from the model's own systems. FlightGear isn't flying it, so ignore them.

### If the plane doesn't show up

- Check the ArduPlane window (the one SITL opens) for a line like `FGView: 172.x.x.1:5503`. If it's missing, SITL was started without the view.
- On Windows, check the firewall: Windows Security > Firewall > Allow an app, and make sure FlightGear (`fgfs.exe`) is ticked for Public.
- Check `WIN_IP` with `echo $WIN_IP`. It should look like `172.x.x.1`.
- As a fallback, FlightGear can also run inside Ubuntu (`sudo apt install flightgear`, then `./sim/tools/fg_view.sh`, with no `-A` part). It is slower because WSL draws the window.

## 2. Log replay after the flight

Use this to look closely at one maneuver, compare runs, or show a flight to someone. `./aero view` (or `sim/tools/view3d.py <log>`) reads a dataflash log (`.BIN`) or telemetry log (`.tlog`), writes a small HTML player next to it and opens it in your browser. The page loads its 3D library from the internet, so it needs a connection when it opens; otherwise it is one self-contained file you can send to a teammate.

```bash
./aero view                                   # newest SITL log
./aero view ~/ardupilot/ArduPlane/logs/00000012.BIN
./aero view --from 95 --to 106                # only part of the newest log
```

It prints the mode changes and trick messages with their times, and the page opens 3 seconds before the first trick.

### Using the player

- **Play / Pause** (or Space), the slider, and the arrow keys (1 s steps). The speed menu goes from 0.25× to 4×.
- **Jump to** (top right) lists every trick and mode change; click one to replay from just before it.
- **Cameras:** Chase follows behind the plane and stays upright through the roll, Side follows from the side, Free lets you drag to orbit and scroll to zoom, and Path shows the whole flight from above.
- The thick trail is where the plane has been, colored by roll angle: white is wings level, red and blue are banked one way or the other, and the darkest colors are inverted. The faint line is the rest of the flight, and the dark line on the ground is its shadow track.
- The plane's left wing is red, the right wing green, and the fin dark, so you can tell which way is up. It is drawn larger than life; `--scale 1` shows it at about 1 m span.
- The panel top left shows roll, pitch, heading, altitude, ground speed and flight mode.

### Where the logs are

- **SITL**: `.BIN` logs go to `~/ardupilot/ArduPlane/logs/`. A new log starts each time the plane arms, and the newest has the highest number.
- **MAVProxy** also writes a `.tlog` in the folder it was started from.
- **Real plane**: download `.BIN` logs from the SD card or with Mission Planner (DataFlash Logs > Download).

Other live options exist (RealFlight as the physics engine, or Mission Planner's map), but RealFlight costs money and only runs on Windows, and Mission Planner's map is 2D, so they are not part of the team setup.
