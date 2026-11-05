# Simulation

SITL with the `plane-3d` frame at ARC, flown by a pilot on a USB joystick (the radio in joystick mode) through MAVProxy, logged for the demonstration dataset (use case box 1.1). Install first: [docs/setup-windows.md](../docs/setup-windows.md) or [docs/setup-macos.md](../docs/setup-macos.md).

## 1. Launch

```bash
./aero sim --map          # SITL + MAVProxy console and map (--no-fg: no FlightGear)
./aero stop               # when done
```

Pre-arm checks pass about a minute after start (GPS and EKF). Each arm writes one log, `~/ardupilot/ArduPlane/logs/NNNNNNNN.BIN`.

## 2. Joystick

> TODO: fill in when the radio arrives.

- [ ] Radio model, firmware, USB joystick (HID) mode setting
- [ ] Where pygame goes (MAVProxy's Python, not the `aero` venv) and the install command
- [ ] How the joystick module loads with `./aero sim` (no manual MAVProxy commands)
- [ ] Joystick definition file for the radio, if MAVProxy has none (keep it in `sim/`)

## 3. Stick mapping

ArduPlane default `RCMAP_*`: ch1 roll, ch2 pitch, ch3 throttle, ch4 yaw. `./aero roll` uses ch9 (trick switch, `RC9_OPTION 300`) and ch10 (trick selector, `RC10_OPTION 301`).

Watch `RC_CHANNELS` (MAVProxy console, or the QGC / Mission Planner MAVLink inspector) and check:

| Check | Expected |
|---|---|
| Each stick moves only its own channel | roll ch1, pitch ch2, throttle ch3, yaw ch4 |
| Range | about 1000 to 2000 us, center about 1500 |
| Throttle stick down | about 1000 us |
| Directions in MANUAL | stick right rolls right, stick back pitches up, rudder right yaws right |
| Mode switch | changes flight mode |
| `./aero roll` with the joystick connected | trick switch override on ch9 still fires the roll |

> TODO: channel assignment for the mode switch and the AI takeover switch (box 3.1). Fix reversed channels on the radio, or with `RCn_REVERSED` in a param file under `params/`.

## 4. Logging check

Fly a few minutes including a hand-flown roll, disarm, then:

```bash
./aero logcheck           # newest log; or ./aero logcheck path/to/log.BIN
```

Prints each message type's count, rate and largest gap, plus the RCIN range for channels 1-4 and 9. Passes when ATT, RCIN and RCOU are logged at 20 Hz or faster with no gap over 200 ms (the policy loop targets in Proposal Update #2, A1), and POS, CTUN, ARSP, BARO and MODE are present. RCIN min/max shows whether each stick reached the autopilot.

> TODO: measured rates from a joystick flight, and any `LOG_BITMASK` change needed to reach them.

## Start locations

`locations.txt` is copied to `~/.config/ardupilot/locations.txt` by `./aero setup`. Use with `-L <name>`.

| Name | Location | Notes |
|---|---|---|
| `ARC` | Anteater Rec Area fields, UCI | Heading 120 = field long axis. Alt 45 m matches FlightGear terrain. |

## Files

| File | Purpose |
|---|---|
| `tools/start_sitl.sh` | plane-3d SITL at ARC from `~/ardupilot/ArduPlane`, FlightGear output on (WSL2 host IP handled). `--no-fg` disables, `--map` adds the MAVProxy console and map; other args go to `sim_vehicle.py`. |
| `tools/fly_roll.py` | Automated Lua roll inside a geofence (`./aero roll`). See `baseline/README.md`. |
| `tools/view3d.py` | `.BIN`/`.tlog` to three.js HTML player (`./aero view`). |
| `tools/log_check.py` | Message rates, gaps and RCIN ranges in a `.BIN`; checks the dataset's required types (`./aero logcheck`). |
| `tools/fg_view.bat`, `tools/fg_view.sh` | FlightGear native-FDM listener on UDP 5503 (Windows / macOS, Linux). |
| `params/sitl-macos.parm` | `SIM_FLOAT_EXCEPT 0`, loaded on macOS by `start_sitl.sh`. |
