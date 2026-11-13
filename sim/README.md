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
./aero dataset                       # 60 rolls (5 nominal), seed 1, ~9 min
./aero dataset --overwrite           # replace the previous flight (e.g. after an ft3d.ini update)
./aero dataset --convert-only        # CSVs again from the last flight, without flying
./aero dataset --rolls 100 --seed 2  # more, or a different draw
```

`tools/roll_dataset.py` starts its own headless SITL with the FT 3D (`start_sitl.sh --headless`: fresh parameters from `ft3d.parm`, no MAVProxy or FlightGear), flies `--rolls` Lua axial rolls with `fly_roll.py`, stops SITL and converts the log. No ground station is needed; FlightGear or a GCS can't attach to this SITL (it serves one MAVLink connection). Output and columns: `data/README.md`.

SITL stops 2^32 us (4295 s, about 100 rolls) after it boots, so a run longer than 3600 s of autopilot time is split into sessions: SITL is stopped and started again with fresh parameters, takes off, and carries on with the next roll. Each session writes its own log; `flights.csv` and `manifest.csv` name the log of every roll.

Before each roll it sets the conditions below, switches LOITER then RTL so RTL picks up the new altitude and radius, waits for 15 s of steady circling (wind settles with `SIM_WIND_TC` 5 s) and for the airspeed to be within 1.5 m/s of the set value, then flies the roll with the drawn FBWA entry attitude held for 1.5 s and until the script takes over. Conditions are a Latin hypercube over the ranges (each 1/n slice of every range used once), from `--seed`; `--nominal` rolls (12 m/s, 40 m, no wind, level entry) are spread through the run as a reference.

| Condition | Set with | Range | Why |
|---|---|---|---|
| Entry airspeed | `AIRSPEED_CRUISE` | 11-15 m/s | Stall 8.5 m/s, `AIRSPEED_MIN` 10; capped at 15 m/s for now (team decision). The roll's rate scales with it (fixed 20 m roll) |
| Entry altitude | `RTL_ALTITUDE` | 30-60 m | Script aborts 15 m below entry; fence ceiling 120 m. Decorrelates altitude from the actions |
| Wind speed | `SIM_WIND_SPD` | 0-5 m/s | Up to ~40 % of cruise, a windy day for a 675 g foamie |
| Wind direction | `SIM_WIND_DIR` | 0-360 deg | Head, cross and tail wind on the roll |
| Turbulence | `SIM_WIND_TURB` | off / on | JSBSim MIL-F-8785C: below 1000 ft the strength follows the wind only (5 m/s gives ~0.17 m/s gusts, ~7 deg/s roll disturbance), the severity value has no effect, so it is on/off |
| Servo speed | `SIM_SERVO_SPEED` | 0.08-0.16 s/60 deg | Servo lag; SITL filters the surface commands with it before JSBSim |
| Entry bank | FBWA aileron override | -20 to +20 deg | The script keeps only the entry course and targets wings level, so it has to correct any bank or pitch |
| Entry pitch | FBWA elevator override | -5 to +10 deg | As above |

Fixed for the whole run: roll length (`TRIK1_ARG1` 20 m), the script's gains, `SIM_WIND_T 1` (no wind reduction below 60 m, so the plane feels `SIM_WIND_SPD`), `AEROM_KE_RUDD 0` (no knife-edge rudder offset, so the script commands only rates and throttle, like the policy), sensor noise (SITL defaults; it does not reach JSBSim).

How the conditions reach JSBSim: the SITL JSBSim backend sends wind speed, direction and turbulence to JSBSim every step and runs the servo model on the surface commands before sending them. Airspeed and GPS come back from JSBSim, so the wind is visible in the log as the difference between ground and air velocity (`ekf_wind_*` in the manifest). Every set parameter is logged (`PARM`) and must match at the trick start (check `param_mismatch`).

`SIM_WIND_DIR` is documented as where the wind comes from, but the JSBSim backend passes it as JSBSim's wind heading (where it blows to): with `SIM_WIND_DIR` 92, ground minus air velocity in the log gave wind from 280. `roll_dataset.py` sets `SIM_WIND_DIR` to the wanted direction + 180, and the manifest's `wind_dir_deg` is the direction as flown.

A roll is clean when every check passes; `manifest.csv` `status` names the first that fails:

| Status | Rejected because |
|---|---|
| `no_trick` | No Lua start message within 2 s of the trick switch |
| `aborted`, `unfinished` | Switch or script abort ("Too low altitude, aborting", path not advancing), or no `Finishing` |
| `fence_or_timeout` | Fence breach, or the roll ran past 15 s |
| `param_mismatch` | A logged parameter differs from the roll's conditions |
| `clamped` | A rate target above `ACRO_*_RATE`: ArduPlane flew less than the label |
| `roll_angle` | Roll turned (`IMU.GyrX` integrated) not 360 +- 30 deg |
| `alt_loss` | More than 10 m lost during the trick |
| `exit_bank` | More than 20 deg of bank when the script finishes |
| `data_gap` | A sensor or command sample older than 0.25 s |

Each roll cycle takes about 40 s of autopilot time (15 s settle, up to a lap to line up with the field, 1.5 s entry, 1-2 s roll, 1 s level); the roll itself is 0.9-2.0 s. With `--speedup 8` (default) 60 rolls fly in about 8 min, plus a minute of setup per session (about 85 rolls): JSBSim (the Python package, at 1200 Hz) holds SITL to about 5x real time on an Apple-silicon Mac, so 16 is no faster. SITL physics and the Lua script run on the autopilot clock and `fly_roll.py` times its waits with it, so speed-up does not change how a roll is flown. Runs are not bit-identical, though: `fly_roll.py` reacts to MAVLink messages as they arrive in wall time (each check spans about 0.4 s of flight at 8x), so the exact moment of the FBWA switch and the trick switch varies between runs. The same `--seed` gives the same conditions and checks, not the same CSVs; rolls close to a check's limit can pass in one run and fail in another (seed 1: 57 then 60 clean). After a fast roll, `fly_roll.py` may return to RTL before 2 s of recovery are logged ("Flew more than 60 m straight"); the CSV padding is then shorter.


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
| `tools/log_to_csv.py` | `.BIN` to one training CSV per Lua trick (`./aero csv`); columns in `data/README.md`. |
| `tools/plot_trick.py` | Roll and pitch through one trick CSV to a PNG (`docs/figures/roll_baseline.png`). |
| `tools/log_io.py` | Shared local flight-log opener for replay and conversion. |
| `tools/view3d.py` | `.BIN`/`.tlog` to three.js HTML player (`./aero view`). |
| `tools/log_check.py` | Message rates and largest gaps in a `.BIN`; fails if ATT, RCIN or RCOU are under 20 Hz or POS, CTUN, ARSP, BARO, MODE are missing (`./aero logcheck`). |
| `tools/fg_view.bat`, `tools/fg_view.sh` | FlightGear native-FDM listener on UDP 5503 (Windows / macOS, Linux). |
| `params/sitl-macos.parm` | `SIM_FLOAT_EXCEPT 0`, loaded on macOS by `start_sitl.sh`. |
