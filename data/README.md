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
