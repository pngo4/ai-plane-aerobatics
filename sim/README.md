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

## Roll dataset

```bash
./aero dataset                       # 60 rolls (5 nominal), seed 1
./aero dataset --overwrite           # fly again, e.g. after an ft3d.ini update
./aero dataset --convert-only        # CSVs again from the last flight
./aero dataset --rolls 300 --seed 2  # more rolls, or a different draw
./aero dataset --dart-rate 20        # recovery rolls: noisy Lua commands, clean labels (ml/README.md)
```

`tools/roll_dataset.py` starts its own headless FT 3D SITL (`start_sitl.sh --headless`, fresh parameters), flies the Lua axial roll once per drawn condition, then converts the logs to `data/processed/roll_dataset/` (columns: `data/README.md`). Conditions are a Latin hypercube from `--seed`; `--nominal` rolls (12 m/s, 40 m, no wind, level entry) are spread through the run as a reference.

| Condition | Set with | Range |
|---|---|---|
| Entry airspeed | `AIRSPEED_CRUISE` | 11-15 m/s |
| Entry altitude | `RTL_ALTITUDE` | 30-60 m |
| Wind speed, direction | `SIM_WIND_SPD`, `SIM_WIND_DIR` | 0-5 m/s, 0-360 deg |
| Turbulence | `SIM_WIND_TURB` | off / on (JSBSim scales it with the wind below 1000 ft) |
| Servo speed | `SIM_SERVO_SPEED` | 0.08-0.16 s/60 deg |
| Entry bank, pitch | FBWA stick override, held 1.5 s | -20 to +20 deg, -5 to +10 deg |

Fixed: roll length (`TRIK1_ARG1` 25 m, so the roll stays under `ACRO_ROLL_RATE` 540), the script's gains, `SIM_WIND_T 1` (full wind at every height), `AEROM_KE_RUDD 0` (the script commands only rates and throttle, like the policy).

A roll is kept when the script started and finished without an abort, no fence breach, the logged parameters match the conditions, no rate target above `ACRO_*_RATE`, one full turn, at most 10 m lost, exit bank within 20 deg and no data gap. `manifest.csv` `status` names the first check a rejected roll fails.

Things to know:

- `SIM_WIND_DIR` reaches JSBSim as the direction the wind blows to, not from. The script sets it 180 deg off, and `wind_dir_deg` in the manifest is the wind as flown.
- SITL stops 2^32 us (4295 s of autopilot time, about 100 rolls) after it boots, so the run restarts SITL every 3600 s. Each session writes its own log.
- A roll cycle is about 40 s of autopilot time. At the default `--speedup 8` that is about 8 min per 60 rolls; JSBSim caps SITL near 5x real time, so higher speed-ups are no faster.
- The seed fixes the conditions, not the exact flight: a rerun can keep or reject a different few borderline rolls.

## Files

| File | Purpose |
|---|---|
| `tools/start_sitl.sh` | SITL at ARC from `~/ardupilot/ArduPlane`, FlightGear output on (WSL2 host IP handled). `--model <name>` uses `models/<name>` (default plane-3d), `--no-fg` disables FlightGear, `--map` adds the MAVProxy console and map; other args go to `sim_vehicle.py`. `--headless DIR [--speedup N]` runs only the SITL binary (JSBSim models) with fresh parameters, its eeprom and logs in `DIR`, MAVLink on TCP 5760. |
| `tools/build_model.py` | `models/<name>/<name>.ini` to JSBSim `<name>.xml` via `tools/airframe_template.xml`. |
| `tools/check_model.py` | Offline model check: mass, static thrust, level trim, roll rate (`./aero model`). |
| `tools/jsbsim_cmd/JSBSim` | `JSBSim` command for SITL, running the pip package. |
| `models/ft3d/` | FT 3D settings (`ft3d.ini`) and APC 10x4.7SF prop table. |
| `params/ft3d.parm` | ArduPilot defaults for the FT 3D (speeds, aerobatic limits, scripting). |
| `tools/sitl.py` | Shared SITL flight setup: connection, arming, takeoff, field geofence, circling home. Import it for any script that flies the plane. |
| `tools/fly_roll.py` | Automated Lua roll inside a geofence (`./aero roll`). See `baseline/README.md`. |
| `tools/roll_dataset.py` | Varied-condition roll dataset in headless SITL (`./aero dataset`). See [Roll dataset](#roll-dataset). |
| `tools/fly_policy.py` | Learned roll policy flown in ACRO (`./aero policy`); see `ml/README.md`. |
| `tools/takeover_test.py` | Pilot takeover trials: override switch and killed policy process, timed from the log. See `ml/README.md`. |
| `tools/acro.py` | ACRO stick mapping: body rate target to RC PWM, from RC and `ACRO_*` parameters. |
| `tools/log_to_csv.py` | `.BIN` to one training CSV per Lua trick (`./aero csv`); columns in `data/README.md`. |
| `tools/plot_trick.py` | Roll and pitch through one trick CSV to a PNG (`docs/figures/roll_baseline.png`). |
| `tools/log_io.py` | Shared local flight-log opener for replay and conversion. |
| `tools/view3d.py` | `.BIN`/`.tlog` to three.js HTML player (`./aero view`). |
| `tools/log_check.py` | Message rates and largest gaps in a `.BIN`; fails if ATT, RCIN or RCOU are under 20 Hz or POS, CTUN, ARSP, BARO, MODE are missing (`./aero logcheck`). |
| `tools/fg_view.bat`, `tools/fg_view.sh` | FlightGear native-FDM listener on UDP 5503 (Windows / macOS, Linux). |
| `params/sitl-macos.parm` | `SIM_FLOAT_EXCEPT 0`, loaded on macOS by `start_sitl.sh`. |
