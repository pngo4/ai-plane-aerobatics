# Training data

Raw logs and generated datasets stay on the shared drive or in gitignored
`data/raw/` and `data/processed/`. The first pipeline supports ArduPilot
DataFlash `.BIN`/`.log` files, not telemetry `.tlog` files.

## Workflow

1. Inspect the log with `./aero view` and identify each complete maneuver.
   Labels use boot seconds, while the viewer subtracts its first sample time;
   use the original `TimeUS` values when labeling. Conversion metadata includes
   `viewer_origin_boot_s`: add it to a viewer timestamp to obtain boot seconds.
2. Create an attempts CSV outside tracked source with the schema below. Mark
   aborted or poor demonstrations `rejected`. Assign entire attempts to splits;
   never split neighboring samples from one attempt across training and testing.
3. Convert using the actual recorded channel mapping and PWM calibration:

```bash
./aero data data/raw/flight.BIN --attempts data/raw/attempts.csv \
  --actions rcin --channels 1,2,4,3 \
  --pwm-min 1000,1000,1000,1000 --pwm-trim 1500,1500,1500,1500 \
  --pwm-max 2000,2000,2000,2000 --out data/processed/flight.csv
```

The numbers above are examples, not aircraft configuration. Channel order is
always aileron, elevator, rudder, throttle. `--reverse aileron,elevator` reverses
the named normalized axes if required by the intended action convention.
`rcin` uses pilot receiver inputs; `rcou` uses flight-controller servo outputs.
Lua demonstrations generally require `rcou`: `rcin` does not record Lua's control
actions. Servo mixing and stabilization mean these action sources are different
training targets; do not combine them without an explicit conversion.
Surface trim must lie strictly between minimum and maximum PWM. Throttle trim
is retained as calibration metadata but is unused by min/max normalization;
it may equal either endpoint.

The converter writes a CSV and adjacent `.metadata.json`, refusing to overwrite
either. It records the input and label SHA-256 hashes, calibration, sampling
settings, per-attempt retained/dropped counts and rejection reasons. Inspect the
report before using a dataset. The output retains numeric flight mode so
control semantics can be checked against the source firmware and configuration.
It does not decide whether a maneuver succeeded,
normalize state features, train a policy, or generate safety limits. Keep split
assignments consistent across repeated exports of the same flight/attempt. For
independent evaluation, also hold out entire flights or entry conditions.

## Attempt-label schema (version 1)

UTF-8 CSV with these required columns (additional columns ignored):

| Column | Meaning |
|---|---|
| `attempt_id` | Unique nonempty identifier within this flight |
| `maneuver` | Nonempty label, e.g. `roll`, `left_turn`, `loop` |
| `start_s`, `end_s` | Inclusive start, exclusive end; boot seconds (`TimeUS / 1e6`) |
| `status` | `accepted` or `rejected`; only accepted attempts are exported |
| `split` | `train`, `validation`, or `test`; applied to the whole attempt |

Example:

```csv
attempt_id,maneuver,start_s,end_s,status,split
roll_01,roll,95,103,accepted,train
roll_02,roll,121,130,rejected,train
roll_03,roll,150,159,accepted,test
```

Overlapping windows, duplicate IDs, invalid values and accepted windows outside
the attitude recording are errors. No automatic success or roll-completion label
is inferred from the maneuver name.

## Output CSV schema (version 1)

One row is a state/action pair at an observed `ATT` timestamp. The target rate
defaults to 20 Hz (a maximum rate; no artificial samples are interpolated).
All other topics use the most recent sample at or before that timestamp.
Samples more than `--max-age-s` old (default 0.25 s), missing topics, non-finite
values and PWM outside the supplied calibration are rejected. No future samples,
gap interpolation, extrapolation or sample clipping are used. First-instance
`IMU` and `ARSP` messages (`I=0`, or unindexed) are required.

| Columns | Units / frame / meaning |
|---|---|
| `attempt_id`, `maneuver`, `split` | Label and whole-attempt partition |
| `t_s` | Boot seconds (`TimeUS / 1e6`) |
| `mode_num` | Most recent `MODE.ModeNum`; interpret using the logged ArduPlane firmware |
| `roll_rad`, `pitch_rad`, `yaw_rad` | `ATT` Euler angles converted from degrees; ArduPilot NED/FRD attitude convention; yaw as logged |
| `roll_rate_rad_s`, `pitch_rate_rad_s`, `yaw_rate_rad_s` | `IMU.GyrX/Y/Z`, body FRD angular velocity |
| `airspeed_m_s` | `ARSP.Airspeed`, sensor airspeed, not ground speed |
| `alt_rel_home_m` | `POS.RelHomeAlt`, positive above home |
| `aileron_pwm`, `elevator_pwm`, `rudder_pwm`, `throttle_pwm` | Selected `RCIN.Cn` or `RCOU.Cn`, microseconds |
| `aileron`, `elevator`, `rudder` | PWM normalized piecewise about trim to [-1, 1], then optional sign reversal |
| `throttle` | PWM normalized from min/max to [0, 1], optionally reversed as `1-x` |
| `state_age_s` | Maximum age of the held IMU, airspeed and position samples |
| `action_age_s` | Age of the held action sample |

Mapping/calibration are offline interpretation only; the converter sends no
vehicle commands and does not modify parameters. Policy input normalization must
be fitted on the training split only and saved with the eventual training run.
