# Lua aerobatics baseline

ArduPlane's `plane_aerobatics.lua` is the non-AI baseline. Maneuver IDs: `libraries/AP_Scripting/applets/Aerobatics/FixedWing/README.md` in ArduPilot.

## Automated roll

```bash
./aero sim                 # terminal 1
./aero roll --rolls 3      # terminal 2
```

`fly_roll.py` connects on TCP 5763, so MAVProxy and the GCS stay connected. It:

1. Sets the scripting/trick params on first run, rebooting as needed.
2. Uploads a field-shaped fence (breach = RTL), takes off, and circles home in RTL.
3. For each roll: waits until aligned with `--axis`, switches to FBWA, sets RC9 high, and returns to RTL when wings are level.
4. Prints altitude loss, total roll angle and max distance from home.

It aborts to RTL if the trick doesn't start within 1.5 s or the plane runs too far straight. Ctrl+C also sends it home.

| Option | Default | Meaning |
|---|---|---|
| `--rolls` | 1 | Number of rolls |
| `--alt` | 40 | Entry altitude AGL (m) |
| `--speed` | 12 | Cruise airspeed (m/s) |
| `--radius` | 25 | RTL circle radius (m) |
| `--roll-length` | 20 | Distance per roll, `TRIK1_ARG1` (m) |
| `--axis` | 120 | Field long-axis heading (deg) |
| `--fence-length`, `--fence-width` | 300, 160 | Fence size (m), centered on home |
| `--fence-shift` | 0 | Fence offset along `--axis` (m) |

## Automated left bank in FT 3D SITL

Start the simulator disarmed. The second command configures the Lua maneuver,
takes off, and lines up along the field at about 40 m above home and 12 m/s.
It commands a 90° left bank on a 30 m straight path, checks that the peak
bank is within 10° of the target, and waits for wings-level recovery before
returning to RTL. The same field fence applies. Ctrl+C cancels the maneuver
and requests RTL.

```bash
./aero sim --model ft3d  # terminal 1
./aero maneuver bank-left  # terminal 2
./aero csv               # after the flight log is flushed
```

Lua records the maneuver as `Straight Flight` in the DataFlash log. A
completed bank with usable data exports to `straight_flight_01.csv`; the
bank is visible in `roll_rad` near −1.57. The roll command configures trick
slot 1 for the axial roll again.

## Parameters

Set automatically by `aero roll`. Each `reboot` is required: `TRIK_*` params only exist after the script runs.

```
param set SCR_ENABLE 1
param set SCR_HEAP_SIZE 300000
param set SCR_VM_I_COUNT 200000
reboot
param set TRIK_ENABLE 1
reboot
param set TRIK_COUNT 1
reboot
param set TRIK1_ID 7        # axial roll
param set TRIK1_ARG2 1      # number of rolls
param set RC9_OPTION 300    # trick switch: 1000 cancel, 1500 ready, 2000 go
param set RC10_OPTION 301   # trick selector
```

## Manual roll (MAVProxy)

```
param set TRIK1_ARG1 20
param set AIRSPEED_CRUISE 12
param set RTL_RADIUS 25
param set RTL_ALTITUDE 40
rc 9 1500
mode FBWA
arm throttle
rc 3 1800
mode RTL
```

Once it is circling at 40 m and heading along the field: `mode FBWA`, `rc 9 2000`. Afterwards: `rc 9 1500`, `mode RTL`.
