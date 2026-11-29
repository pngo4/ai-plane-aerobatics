# Roll policy (behavior cloning)

A small MLP learns the Lua roll's commands from the roll dataset (`data/README.md`), then flies the roll itself in SITL: rate targets and throttle as RC override in ACRO, the same command the Lua script sends.

```bash
./aero dataset                                   # training rolls (seed 1)
./aero dataset --seed 2 --out-dir data/processed/roll_dataset_test --raw-dir data/raw/roll_dataset_test
./aero train                                     # -> data/models/roll_bc.npz + .json (seed, settings, data, errors)
./aero sim --model ft3d --no-fg                  # terminal 1
./aero policy --rolls 3                          # terminal 2
./aero dataset --seed 2 --policy data/models/roll_bc.npz \
    --out-dir data/processed/policy_eval --raw-dir data/raw/policy_eval   # test conditions, flown by the policy
python3 ml/compare_rolls.py data/processed/roll_dataset_test data/processed/policy_eval
```

| File | Purpose |
|---|---|
| `policy.py` | Inputs (`RollState`), numpy MLP, save/load. numpy only, so it runs on the Pi unchanged. |
| `train_bc.py` | Trains on the clean rolls of a dataset run (Adam, MSE on normalized `*_cmd_lp_*` labels), holds out rolls for validation, reports RMS error on a test run. |
| `compare_rolls.py` | Pairs two dataset runs flown from the same conditions (Lua vs policy): clean rolls, altitude loss, duration, exit bank. |
| `../sim/tools/fly_policy.py` | Flies the policy in SITL (`./aero policy`); `roll_dataset.py --policy` uses it. |
| `../sim/tools/acro.py` | ACRO stick mapping: rate target to RC PWM. |

## Policy

| | |
|---|---|
| Inputs | sin and cos of roll, pitch, body rates p q r, airspeed, altitude change since the roll start, roll turned since the start (unwrapped). Time since the start is available (`--features`) but left out: with it the policy stopped about 20 deg short of a full roll, because it timed the roll instead of watching the roll angle. |
| Outputs | `roll_rate_cmd_lp_rad_s`, `pitch_rate_cmd_lp_rad_s`, `yaw_rate_cmd_lp_rad_s`, `throttle_cmd_lp_pct` |
| Network | 2 x 64 tanh, about 5k parameters |
| Step | Every ATTITUDE message, 25 Hz (requested by `fly_policy.py`) |

Heading change and entry bank (`yaw_change_rad`, `entry_roll_rad`) are available too; adding them did not change the clean count on the test conditions (43/60 both), so they are left out.

## Result (Nov 29, Ali's Nov 23 dataset, estimated FT 3D mass)

Over the 60 test conditions (seed 2): the policy finished the roll on 56, and 43 passed every clean-roll check (Lua: 60/60). On the 43 clean in both, medians: altitude lost 5.5 m (Lua 5.2), duration 4.1 s (3.9), exit bank 4.7 deg (2.6). Most misses lose 10-14 m from steep banked or nose-up entries.

## Runner

`fly_policy.py` flies the same entry as `fly_roll.py` (line up with the field, FBWA hold), switches to ACRO and hands back to FBWA once the plane has turned 330 deg and is within 15 deg of level; FBWA levels the wings, then RTL. It logs `Trick 1 started (Policy Roll)` and `Finishing Policy Roll!` like the Lua script, so `./aero csv` and `roll_dataset.py` score policy rolls the same way.

Safeguards: RTL on more than 15 m altitude loss, more than 10 s, more than roll length + 40 m straight, fence breach, telemetry stopping or Ctrl+C. If the mode leaves ACRO (pilot switch or failsafe) it releases the overrides at once and leaves the plane alone.

Limitation: the FT 3D model uses estimated mass and inertia (`sim/models/ft3d/ft3d.ini`) until the built airframe is weighed.
