# Training data

`./aero csv [log]` writes one CSV per finished Lua trick to `data/processed/<log name>/` (gitignored), e.g. `axial_roll_01.csv`. One row per `ATT` sample, from `--pad-s` (default 2 s) before the Lua `Trick N started (Name)` message to `--pad-s` after `Finishing Name!`, so the entry and complete recovery are included. Padding stops at a flight-mode change or a neighbouring trick. Other messages are the latest sample at or before each row.

| Column | Unit | Source message |
|---|---|---|
| `maneuver` | Lua trick name, lowercase with `_` | `MSG` `Trick N started (Name)` |
| `t_s` | s since boot | `ATT.TimeUS` |
| `trick` | 1 while the Lua trick runs, 0 in the padding | `MSG` started / `Finishing` |
| `roll_rad`, `pitch_rad`, `yaw_rad` | rad | `ATT.Roll`, `Pitch`, `Yaw` |
| `roll_rate_rad_s`, `pitch_rate_rad_s`, `yaw_rate_rad_s` | rad/s, body frame | `IMU.GyrX`, `GyrY`, `GyrZ` (instance 0) |
| `airspeed_m_s` | m/s | `ARSP.Airspeed` (instance 0) |
| `alt_rel_home_m` | m above home | `POS.RelHomeAlt` |
| `rcin1_us` ... `rcin4_us` | µs | `RCIN.C1`-`C4` (pilot sticks) |
| `rcou1_us` ... `rcou4_us` | µs | `RCOU.C1`-`C4` (servo outputs, incl. Lua) |
| `roll_rate_cmd_rad_s`, `pitch_rate_cmd_rad_s`, `yaw_rate_cmd_rad_s` | rad/s, body frame | `AEXP.R`, `P`, `Y` (logged in deg/s) |
| `throttle_cmd_pct` | % (0-100) | `AEXP.Thr` |
| `roll_rate_cmd_lp_rad_s`, `pitch_rate_cmd_lp_rad_s`, `yaw_rate_cmd_lp_rad_s`, `throttle_cmd_lp_pct` | as above | The four commands through a 5 Hz first-order low-pass, restarted at each trick |

The `*_cmd_*` columns are the labels: the rate targets and throttle the Lua script passes to `vehicle:set_target_throttle_rate_rpy()`, the same command the policy sends in ACRO. `AEXP` is not in stock ArduPilot: `./aero setup` adds one `logger.write` line next to that call (`baseline/plane_aerobatics_aexp.patch`), logged every script loop (25-31 ms). They are blank where the script is not commanding: in the padding, and on a `trick` row before the script's first command (one loop after the start message).

Train on the `*_cmd_lp_*` columns. The script's roll command zig-zags by about 130 deg/s from one loop to the next at any SITL speed-up, faster than ArduPlane's rate controller and the servos pass on; between identical nominal rolls that zig-zag is most of the difference in the raw label. The 5 Hz low-pass cuts the spread between nominal rolls from 44 to 19 deg/s RMS while keeping most of the difference the conditions make, and delays the command by about 30 ms.

## Roll dataset

`./aero dataset` flies many Lua rolls on the FT 3D, each from different conditions, and converts them. Output:

| Path | Contents |
|---|---|
| `data/raw/roll_dataset/` | SITL working folder: `logs/*.BIN` (one per SITL session), `eeprom.bin`, `flights.csv` (one row per roll flown, with its log), `sitl_NN.out` |
| `data/processed/roll_dataset/axial_roll_NNN.csv` | One clean roll, columns as above. `NNN` is the `roll` number in `manifest.csv` |
| `data/processed/roll_dataset/manifest.csv` | One row per roll flown, kept or not: conditions, entry state, quality checks |
| `data/processed/roll_dataset/run.json` | Seed, ranges, git commit, ArduPilot version, SHA-256 of `ft3d.ini` and `ft3d.parm` |

The seed fixes each roll's conditions, not the flight: a rerun gives the same `manifest.csv` conditions but slightly different rows, and can keep or reject a different few rolls (sim/README.md).

`manifest.csv` columns:

| Column | Unit | Meaning |
|---|---|---|
| `roll` | | Roll number, 1 = first flown |
| `csv` | | `axial_roll_NNN.csv`, blank if rejected |
| `status` | | `clean`, or the first failed check (see `sim/README.md`) |
| `nominal` | 0/1 | 1 for the reference rolls: 12 m/s, no wind, level entry |
| `log` | | `.BIN` in `data/raw/roll_dataset/logs/` |
| `fired_t_s` | s since boot | When the trick switch was set to go |
| `start_t_s`, `end_t_s` | s since boot | Lua start and `Finishing` messages, blank if not found |
| `airspeed_set_m_s` | m/s | `AIRSPEED_CRUISE` while circling before the entry |
| `alt_set_m` | m above home | `RTL_ALTITUDE` |
| `wind_spd_m_s` | m/s | `SIM_WIND_SPD` |
| `wind_dir_deg` | deg, wind from, true | Wind as flown in JSBSim; `SIM_WIND_DIR` is set to this + 180 (sim/README.md) |
| `turbulence` | 0/1 | `SIM_WIND_TURB` |
| `servo_speed_s` | s per 60 deg | `SIM_SERVO_SPEED` |
| `bank_set_deg`, `pitch_set_deg` | deg | FBWA attitude held before the trick switch |
| `entry_airspeed_m_s`, `entry_bank_deg`, `entry_pitch_deg`, `entry_alt_m` | m/s, deg, deg, m | `ARSP`, `ATT`, `POS` at `start_t_s` |
| `entry_groundspeed_m_s` | m/s | `GPS.Spd` at `start_t_s` |
| `ekf_wind_spd_m_s`, `ekf_wind_dir_deg` | m/s, deg from | `XKF2.VWN`, `VWE` (core 0) at `start_t_s`: wind as estimated from JSBSim's airspeed and the GPS. Lags a wind change, so lower than `wind_spd_m_s` on some rolls |
| `duration_s` | s | `end_t_s - start_t_s` |
| `roll_angle_deg` | deg | Change in bank (`ATT.Roll`, unwrapped) from `start_t_s` to `end_t_s`: 360 minus the entry bank plus the exit bank for one full turn |
| `alt_loss_m` | m | Entry altitude minus lowest altitude during the trick |
| `exit_bank_deg` | deg | `ATT.Roll` at `end_t_s` |
| `max_roll_cmd_deg_s`, `max_pitch_cmd_deg_s`, `max_yaw_cmd_deg_s` | deg/s | Largest `|AEXP.R|`, `|P|`, `|Y|` during the trick |
