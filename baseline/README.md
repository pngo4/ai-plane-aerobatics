# Lua aerobatics baseline

ArduPlane's built-in `plane_aerobatics.lua` script flies scripted maneuvers. We use it as the non-AI baseline that the learned policy is compared against. Maneuver IDs and parameters are documented in `libraries/AP_Scripting/applets/Aerobatics/FixedWing/README.md` in the ArduPilot tree.

## Straight roll in SITL (trick on a switch)

Tested Nov 2026 in SITL with the `plane-3d` frame, launched with `-L ARC` (see `sim/README.md`).

**1. Copy the script** (Ubuntu terminal, SITL can be running):

```bash
mkdir -p ~/ardupilot/ArduPlane/scripts
cp ~/ardupilot/libraries/AP_Scripting/applets/Aerobatics/FixedWing/plane_aerobatics.lua ~/ardupilot/ArduPlane/scripts/
```

**2. Set parameters on the ground**, in the MAVProxy terminal. Type one block at a time and wait for the prompt to return after each `reboot`:

```
param set SCR_ENABLE 1
param set SCR_HEAP_SIZE 300000
param set SCR_VM_I_COUNT 200000
reboot
```

```
param set TRIK_ENABLE 1
reboot
```

```
param set TRIK_COUNT 1
reboot
```

```
param set TRIK1_ID 7
param set TRIK1_ARG1 50
param set TRIK1_ARG2 1
param set RC9_OPTION 300
param set RC10_OPTION 301
param set AIRSPEED_CRUISE 15
param set WP_LOITER_RAD 60
param set ALT_HOLD_RTL 4000
```

| Parameter | Value | Meaning |
|---|---|---|
| `TRIK1_ID` | 7 | Straight roll |
| `TRIK1_ARG1` | 50 | Roll length in meters |
| `TRIK1_ARG2` | 1 | Number of rolls |
| `RC9_OPTION` | 300 | Channel 9 is the trick activation switch (low = cancel, middle = ready, high = go) |
| `RC10_OPTION` | 301 | Channel 10 selects the trick (only matters with more than one) |
| `AIRSPEED_CRUISE` | 15 | Slower cruise (m/s) so LOITER stays over the field |
| `WP_LOITER_RAD` | 60 | 60 m loiter circle |
| `ALT_HOLD_RTL` | 4000 | RTL circles at 40 m (value in cm) |

Check with `param show TRIK1*`.

**3. Fly it.** Standard entry altitude is **40 m** above home. It is low enough to stay realistic for a small foamie and still leaves 20 m of margin under the 20 m altitude-loss limit per roll.


```
rc 9 1500
mode FBWA
arm throttle
rc 3 1800
```

At 40 m (type `mode RTL` and let it settle at 40 m first, or switch at 40 m during the climb):

```
mode LOITER
rc 9 2000
```

The plane flies one roll along its current heading, then returns to LOITER. `rc 9 1500` re-arms the switch, `rc 9 2000` runs it again, `rc 9 1000` cancels. `mode RTL` brings it home.

`rc <channel> <value>` fakes an RC transmitter input: about 1000 is low, 1500 is the middle, 2000 is high.
