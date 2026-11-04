# Simulation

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
| `tools/fly_left_turn.py`, `tools/fly_loop.py` | SITL maneuver entry points (`./aero left-turn`, `./aero loop`); see `baseline/README.md`. |
| `tools/fly_trick.py` | Shared guarded runner for left turn and loop; requires an existing pilot override-enable switch. |
| `tools/log_to_csv.py` | Offline labeled DataFlash conversion (`./aero data`); schemas and usage in `data/README.md`. |
| `tools/log_io.py` | Shared local flight-log opener for replay and conversion. |
| `tools/view3d.py` | `.BIN`/`.tlog` to three.js HTML player (`./aero view`). |
| `tools/fg_view.bat`, `tools/fg_view.sh` | FlightGear native-FDM listener on UDP 5503 (Windows / macOS, Linux). |
| `params/sitl-macos.parm` | `SIM_FLOAT_EXCEPT 0`, loaded on macOS by `start_sitl.sh`. |
