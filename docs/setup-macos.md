# macOS setup

Same flow as [setup-windows.md](setup-windows.md), run natively in Terminal (zsh). Mission Planner is Windows-only, so use QGroundControl.

## 1. Installs

| Tool | Source |
|---|---|
| Xcode Command Line Tools | `xcode-select --install` |
| Homebrew | brew.sh (the prereq script installs it if missing) |
| QGroundControl | qgroundcontrol.com |
| FlightGear (optional) | flightgear.org/download, `FlightGear.app` in Applications |

## 2. Setup

The clone path must have no spaces and should not be iCloud-synced. ArduPilot's prereq script breaks on spaces and can write bad PATH lines to `~/.zshrc`.

```bash
cd ~
git clone https://github.com/pngo4/ai-plane-aerobatics.git
cd ai-plane-aerobatics
./aero setup
```

The prereq script runs interactively. `-y` would install pyenv and the ARM toolchain, which SITL doesn't need. Answer:

| Prompt | Answer |
|---|---|
| Install python using pyenv | N |
| Install STM32 toolchain | N |
| Add `Tools/autotest` to PATH | y |
| Bash completion | y |
| CCache | either |

Then reopen Terminal and rerun `./aero setup`. On macOS it also:

- Removes `PACKED` from `AP_FWVersion.h` before building. New Xcode lacks `-ld_classic`, so the link fails with `pointer not aligned in __ZN12AP_FWVersion5fwverE` ([ArduPilot #34890](https://github.com/ArduPilot/ardupilot/issues/34890)). The patch is local and uncommitted; `git stash` it before changing ArduPilot tags.
- Installs plain `pip install torch` (no CPU index).

`./aero sim` loads `sim/params/sitl-macos.parm` (`SIM_FLOAT_EXCEPT 0`). Apple Silicon traps a float exception in airspeed scaling at boot, which shows as `ArduPilot Ready` then `link 1 down`/`no link`.

## 3. Use

Commands are the same as on Windows. **QGroundControl** (optional, `./aero sim --gcs` opens it) auto-connects on UDP 14550. Fallback: Comm Links, TCP `127.0.0.1:5762`. Allow incoming connections for `arduplane`, `mavproxy` and QGC when macOS asks.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `no link` after `ArduPilot Ready` | Simulator died. Check the param file loaded; output is in `/tmp/ArduPlane.log` or the `arduplane` window. |
| `sim_vehicle.py: command not found` | `echo 'export PATH=$HOME/ardupilot/Tools/autotest:$PATH' >> ~/.zshrc`, then reopen Terminal |
| Leftover SITL | `./aero stop` |
