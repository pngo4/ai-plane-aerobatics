# Simulation

## Start locations

`locations.txt` is copied to `~/.config/ardupilot/locations.txt` by `./aero setup`. Use with `-L <name>`.

| Name | Location | Notes |
|---|---|---|
| `ARC` | Anteater Rec Area fields, UCI | Heading 120 = field long axis. Alt 45 m matches FlightGear terrain. |

## Airframe models

`./aero sim` flies ArduPilot's built-in `plane-3d` (2 kg, 1.88 m span, control authority x4). `./aero sim --model ft3d` flies a JSBSim model of the Flite Test FT 3D we are building (675 g, 0.84 m span) through SITL's JSBSim backend. JSBSim comes from the `jsbsim` pip package (`./aero setup`); no separate build.

All airframe values are in one file, `models/<name>/<name>.ini`: geometry, mass, CG, inertia, throws, motor power, gear and aero coefficients, each marked as from the plans or `ESTIMATE`. `tools/build_model.py` turns it into `<name>.xml` (generated, gitignored) every time `./aero sim --model` or `./aero model` runs, so edits take effect on the next start.

```bash
./aero model ft3d          # mass, static thrust, level trim at 8-20 m/s, full-aileron roll rate
pytest tests/              # model checks, no SITL
```

New airframe: copy `models/ft3d` to `models/<name>`, rename and edit the `.ini`, add `params/<name>.parm` for its ArduPilot defaults if needed, then `./aero sim --model <name>`. Propeller tables live in `models/<name>/Engines/`.

FT 3D values to replace after the build: `mass_g`, `cg_aft_of_le_mm`, `wing_le_x_mm`, the three `*_kgm2` (bifilar pendulum), the `*_throw_deg` (measured throws) and `motor_power_w` (static thrust or rpm). Then check that `./aero model` gives a stall near 8.5 m/s and a roll rate that matches the real plane.

Parameters saved in `ArduPlane/eeprom.bin` (e.g. by `./aero roll`) are shared between models. FlightGear still draws the Rascal for both.

## Files

| File | Purpose |
|---|---|
| `tools/start_sitl.sh` | SITL at ARC from `~/ardupilot/ArduPlane`, FlightGear output on (WSL2 host IP handled). `--model <name>` uses `models/<name>` (default plane-3d), `--no-fg` disables FlightGear, `--map` adds the MAVProxy console and map; other args go to `sim_vehicle.py`. |
| `tools/build_model.py` | `models/<name>/<name>.ini` to JSBSim `<name>.xml` via `tools/airframe_template.xml`. |
| `tools/check_model.py` | Offline model check: mass, static thrust, level trim, roll rate (`./aero model`). |
| `tools/jsbsim_cmd/JSBSim` | `JSBSim` command for SITL, running the pip package. |
| `models/ft3d/` | FT 3D settings (`ft3d.ini`) and APC 10x4.7SF prop table. |
| `params/ft3d.parm` | ArduPilot defaults for the FT 3D (speeds, aerobatic limits, scripting). |
| `tools/fly_roll.py` | Automated Lua roll inside a geofence (`./aero roll`). See `baseline/README.md`. |
| `tools/fly_left_turn.py`, `tools/fly_loop.py` | SITL maneuver entry points (`./aero left-turn`, `./aero loop`); see `baseline/README.md`. |
| `tools/fly_trick.py` | Shared guarded runner for left turn and loop; requires an existing pilot override-enable switch. |
| `tools/log_to_csv.py` | Offline labeled DataFlash conversion (`./aero data`); schemas and usage in `data/README.md`. |
| `tools/log_io.py` | Shared local flight-log opener for replay and conversion. |
| `tools/view3d.py` | `.BIN`/`.tlog` to three.js HTML player (`./aero view`). |
| `tools/log_check.py` | Message rates and largest gaps in a `.BIN`; fails if ATT, RCIN or RCOU are under 20 Hz or POS, CTUN, ARSP, BARO, MODE are missing (`./aero logcheck`). |
| `tools/fg_view.bat`, `tools/fg_view.sh` | FlightGear native-FDM listener on UDP 5503 (Windows / macOS, Linux). |
| `params/sitl-macos.parm` | `SIM_FLOAT_EXCEPT 0`, loaded on macOS by `start_sitl.sh`. |
