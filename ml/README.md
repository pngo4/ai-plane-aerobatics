# Roll policy (behavior cloning)

A small MLP learns the Lua roll's commands from the roll dataset (`data/README.md`), then flies the roll itself in SITL: rate targets and throttle as RC override in ACRO, the same command the Lua script sends.

```bash
./aero dataset --rolls 300                       # training rolls (seed 1)
./aero dataset --rolls 300 --seed 3 --dart-rate 20 \
    --out-dir data/processed/roll_dataset_dart --raw-dir data/raw/roll_dataset_dart   # recovery rolls
./aero dataset --seed 2 --out-dir data/processed/roll_dataset_test --raw-dir data/raw/roll_dataset_test
./aero train --train data/processed/roll_dataset data/processed/roll_dataset_dart \
    --test data/processed/roll_dataset_test      # -> data/models/roll_bc.npz + .json (seed, settings, data, errors)
./aero sim --model ft3d --no-fg                  # terminal 1
./aero policy --rolls 3                          # terminal 2
./aero dataset --seed 2 --policy data/models/roll_bc.npz \
    --out-dir data/processed/policy_eval --raw-dir data/raw/policy_eval   # test conditions, flown by the policy (real time, ~50 min)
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
| Step | Every ATTITUDE message, 25 Hz (requested by `fly_policy.py`; `--hz`, `roll_dataset.py --policy-hz`). `fly_policy.py` prints the step rate and time per step on exit ([docs/setup-pi.md](../docs/setup-pi.md)) |

Heading change and entry bank (`yaw_change_rad`, `entry_roll_rad`) are available too; adding them did not change the clean count on the test conditions (43/60 both, at 8x), so they are left out.

## Recovery data (DART)

Trained on clean Lua rolls only, the policy never sees how to recover from its own small errors, and the closed-loop result depended on the training seed: three seeds on the same 300 rolls flew 48, 34 and 53 of 60 validation conditions (seed 4); flying one model twice gave 48 and 49, so the spread is training, not evaluation. `./aero dataset --dart-rate 20` adds 20 deg/s RMS noise to the Lua rate targets while the labels stay the clean targets (`baseline/README.md`), so the data shows the expert recovering. With 300 such rolls added, the three seeds flew 57, 54 and 59 of 60.

## Result (Dec 1, 25 m roll)

The 50 m roll took about 4 s and lost 5-6 m. Flying the Lua roll over 25 m (about 2 s) halves the loss; its peak rate then reaches about 500 deg/s in a tailwind, so `ACRO_ROLL_RATE` is 540 (`sim/params/ft3d.parm`). Lua on the validation conditions: 50 m, 60/60 clean, 5.3 m lost; 30 m (cap 360), 53/60 (7 over the cap), 3.6 m; 25 m (cap 540), 60/60, 3.2 m. A roll of fixed duration (2.3 s, whatever the groundspeed) made the Lua rolls very even, but the trained policy was not more even and lost 5.4 m, so the roll is set by distance.

Training as below, on rolls flown at 25 m; training seed 0 picked on the validation conditions (57, 54, 55 of 60, with an earlier 65 m straight-run limit that stopped some slow rolls). Over the 60 test conditions, in real time at 20 Hz:

| | Clean | Altitude lost (median) | Duration | Exit bank |
|---|---|---|---|---|
| Lua | 60/60 | 3.4 m | 1.9 s | 4.8 deg |
| Policy, 20 Hz (Pi target) | 59/60 | 3.1 m | 2.7 s | 4.9 deg |

Medians over the rolls clean in both. The miss lost 14 m. The policy rolls slower than Lua (2.0-5.0 s) and loses about as much height.

## Earlier result (Nov 30, 50 m roll, 545 g FT 3D, rudder throw 15 deg)

Training: 300 Lua rolls (seed 1) + 300 recovery rolls (seed 3, `--dart-rate 20`); 3 training seeds, picked on the validation conditions (seed 4: 58, 56, 58 of 60). Over the 60 test conditions (seed 2), in real time:

| | Clean | Altitude lost (median) | Duration | Exit bank |
|---|---|---|---|---|
| Lua | 60/60 | 5.4 m | 3.8 s | 2.6 deg |
| Policy, 25 Hz | 59/60 | 5.8 m | 4.0 s | 4.1 deg |
| Policy, 20 Hz (Pi target) | 59/60 | 6.0 m | 4.0 s | 4.2 deg |

Medians over the rolls clean in both. The miss lost more than 10 m. One policy step takes about 0.015 ms on a desktop CPU.

Robustness, same model and test conditions on the builder's measured tail geometry and about 25% stronger ailerons (tail areas 348/256 cm², tail arm 415 mm, fin height 120 mm, `cl_aileron` 0.84): 58/60 clean (Lua 60/60). With mass and inertia scaled: x0.8, 58/60 clean; x1.2, 53/60 (the 7 misses lost 10-15 m; Lua flies the heavy plane 60/60). Adding 600 rolls flown on x0.8 and x1.2 airframes made it worse: 52/60 on the normal plane, 46/60 on the heavy one. Likely cause: the inputs don't tell the policy which airframe it is flying, so it learns an average of the expert's commands; adapting would need inputs that reveal the airframe, such as recent states and commands.

## Earlier result (Nov 29, Ali's Nov 23 dataset, estimated FT 3D mass)

Over the 60 test conditions (seed 2), in real time: the policy flew **54 clean rolls** (Lua: 60/60); 3 lost more than 10 m and 3 hit the 15 m abort. On the 54 clean in both, medians: altitude lost 6.1 m (Lua 5.4), duration 3.9 s (3.9), exit bank 3.0 deg (2.6).

Evaluate in real time. At SITL `--speedup 8` the same policy scored 43/60: the policy runs in Python outside the autopilot, so each millisecond of processing is 8 ms of flight and its commands arrive late. The Lua script runs inside the autopilot and is unaffected, which is why `./aero dataset` can collect at 8x. `roll_dataset.py --policy` defaults to `--speedup 1`. At 8x, input noise during training, a 3-network ensemble, or doubling the training data (590 rolls) did not change the score (42-43/60).

## Runner

`fly_policy.py` flies the same entry as `fly_roll.py` (line up with the field, FBWA hold), switches to ACRO and hands back to FBWA once the plane has turned 330 deg and is within 15 deg of level; FBWA levels the wings, then RTL. It logs `Trick 1 started (Policy Roll)` and `Finishing Policy Roll!` like the Lua script, so `./aero csv` and `roll_dataset.py` score policy rolls the same way.

Safeguards: RTL on more than 15 m altitude loss, more than 10 s, more than 90 m straight, fence breach, telemetry stopping or Ctrl+C. If the mode leaves ACRO (pilot switch or failsafe), or the pilot's override switch (`RCn_OPTION` 46) goes low, it releases the overrides at once and leaves the plane alone.

Limitation: the FT 3D model's inertia and aerodynamics are estimates (`sim/models/ft3d/ft3d.ini`); mass and CG are from the built airframe.
