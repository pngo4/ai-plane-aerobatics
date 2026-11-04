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

## Guarded left turn and loop (SITL only)

| Command / script | Maneuver | Lua slot 1 configuration |
|---|---|---|
| `./aero left-turn` / `sim/tools/fly_left_turn.py` | One 90-degree left turn, 30 m radius | ID 28, radius -30 m, bank computed from speed/radius (about -26 degrees), arc 90 degrees |
| `./aero loop` / `sim/tools/fly_loop.py` | One upright-entry inside loop, 20 m radius | ID 2, radius 20 m, bank 0 degrees, count 1 |
| `sim/tools/fly_trick.py` | Shared entry checks, configuration, monitoring and cleanup | Reuses the existing roll helper's MAVLink and fence utilities |

Start `./aero sim` first. Run one command in another terminal, with no other
process sending RC overrides. Both scripts require a disarmed local
Plane-4.6.3 SITL using the existing `plane-3d` setup. They verify the running
firmware version and the installed Lua script against the pinned upstream blob
before setting maneuver parameters. `ARDUPILOT_DIR` or `--ardupilot-dir` locates
the installed script; no network lookup is performed at runtime.

The receiver must already have an RC override-enable switch configured as
`RC8_OPTION=46` (or another channel selected with `--pilot-switch-channel`),
held high to authorize automation. This prerequisite is not configured by
`aero setup` or by these scripts. Keep the underlying physical RC9 trick switch
in CANCEL (low) throughout the run: disabling overrides then exposes that low
input to Lua and cancels its task. Moving the enable switch out of high or
selecting another flight mode stops automation and releases overrides without
overwriting the pilot's selected mode. The scripts never override the enable
switch channel.

Defaults are 40 m above home, 12 m/s, RTL circle radius 25 m and field axis
120 degrees. Entry requires altitude within 3 m, airspeed within 2 m/s,
roll/pitch within 10 degrees, alignment within 15 degrees of the field axis
or its reverse, and proximity to home. The fixed field fence is 300 x 160 m,
with a 120 m ceiling and breach action RTL; it is replaced only while disarmed.
The loop's planned top is 80 m at the default entry height. These settings have
offline tests and require SITL validation before interpreting maneuver results.

Autonomous aborts, timeout, stale telemetry, a Lua abort, or Ctrl+C cancel the
trick and request RTL. Success requires observed rotation, Lua completion and
level attitude; an abort is never reported as success. Exit codes are 0 for
verified completion, 1 for refusal/abort, and 2 for pilot takeover. The existing
`./aero roll` implementation is unchanged.

Use `./aero left-turn --help` or `./aero loop --help` for entry and geometry
options. The pinned maneuver definitions are in the
[Plane-4.6.3 Lua source](https://github.com/ArduPilot/ardupilot/blob/Plane-4.6.3/libraries/AP_Scripting/applets/Aerobatics/FixedWing/plane_aerobatics.lua).
