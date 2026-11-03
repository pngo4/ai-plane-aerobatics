# Lua aerobatics baseline

ArduPlane's built-in `plane_aerobatics.lua` flies scripted maneuvers. It is the non-AI baseline the learned policy is compared against. Maneuver IDs and arguments are in `libraries/AP_Scripting/applets/Aerobatics/FixedWing/README.md` in the ArduPilot tree.

Tested in SITL with the `plane-3d` frame, launched with `-L ARC` (see `sim/README.md`).

## One-time setup

`./aero setup` copies the script into `~/ardupilot/ArduPlane/scripts/`, and the first `./aero roll` sets the parameters below (with the reboots in between). The manual steps are here for reference.

<details><summary>Manual setup</summary>

**1. Copy the script** (Ubuntu terminal):

```bash
mkdir -p ~/ardupilot/ArduPlane/scripts
cp ~/ardupilot/libraries/AP_Scripting/applets/Aerobatics/FixedWing/plane_aerobatics.lua ~/ardupilot/ArduPlane/scripts/
```

**2. Set parameters** in the MAVProxy terminal, on the ground. Enter one block at a time and wait for each `reboot` to finish:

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
param set TRIK1_ARG2 1
param set RC9_OPTION 300
param set RC10_OPTION 301
```

`TRIK1_ID 7` is a straight roll and `TRIK1_ARG2` is the number of rolls. Channel 9 is the trick switch (1000 cancel, 1500 ready, 2000 go). Channel 10 picks the trick when there is more than one. Check with `param show TRIK1*`.

</details>

## Fly it automatically

Start SITL with `./aero sim` (from the repo folder), then in a second terminal:

```bash
./aero roll --rolls 3
```

The script uploads a field-shaped geofence (breach = RTL), takes off, and climbs to 40 m circling home in RTL. For each roll it waits until the plane is heading along the field, switches to FBWA, flips the trick switch, and goes back to RTL once the wings are level. It prints altitude loss, total roll angle and the farthest distance from home. It connects on TCP 5763, so MAVProxy and Mission Planner stay connected. Ctrl+C cancels and sends the plane home.

| Option | Default | Meaning |
|---|---|---|
| `--rolls` | 1 | Number of rolls |
| `--alt` | 40 | Entry altitude above home (m) |
| `--speed` | 12 | Cruise airspeed (m/s) |
| `--radius` | 25 | Circle radius around home (m) |
| `--roll-length` | 20 | Distance flown during the roll (m) |
| `--axis` | 120 | Field long-axis heading (deg) |
| `--fence-length`, `--fence-width` | 300, 160 | Fence rectangle size (m), centered on home along `--axis` |
| `--fence-shift` | 0 | Moves the fence along the axis (m), positive toward `--axis` |

## Fly it by hand

Set the same values the script uses, then take off and climb (MAVProxy):

```
param set TRIK1_ARG1 20
param set AIRSPEED_CRUISE 12
param set RTL_RADIUS 25
param set RTL_ALTITUDE 40
rc 9 1500
mode FBWA
arm throttle
rc 3 1800
```

Then `mode RTL`, wait until it circles home at 40 m, and when it is heading along the field:

```
mode FBWA
rc 9 2000
```

After the roll, `rc 9 1500` re-arms the switch and `mode RTL` brings it back. `rc <channel> <value>` fakes a transmitter input (about 1000 low, 1500 middle, 2000 high).
