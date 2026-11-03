# Getting started on macOS (sim first)

This is the Mac version of [`setup-windows.md`](setup-windows.md). It gets a Mac to the point where you can fly the `plane-3d` frame in ArduPilot SITL, run the Lua aerobatics roll, and read the logs from Python. There is no WSL on a Mac: everything runs directly in Terminal.

Only the steps that differ from Windows are written out here. Where a step is the same, this guide points to the Windows section.

Budget about 1 to 2 hours, most of it waiting on the ArduPilot build. Keep 20 GB or more free.

## 1. Install on macOS

| What | Why | Where |
|---|---|---|
| Xcode Command Line Tools | Compiler and linker for the build | Terminal: `xcode-select --install` |
| Homebrew | Package manager the ArduPilot install script uses | brew.sh (the install script also installs it if it's missing) |
| VS Code | Editor (no WSL extension needed) | code.visualstudio.com |
| QGroundControl | Ground station: map, params, logs, joystick | qgroundcontrol.com (macOS .dmg) |
| GitHub account with access to this repo | Branches and PRs | ask the repo owner to add you |

Mission Planner is Windows-only, so Mac users use QGroundControl. It reads ArduPlane params and downloads dataflash logs fine. For deeper log review, use a teammate's Mission Planner or the Python tools in section 5.

The commands below assume the default macOS shell (zsh), whose settings file is `~/.zshrc`.

## 2. Build ArduPilot SITL

**Clone into your home folder (`~`), not into `Documents` or any folder whose path has a space in it** (for example `EECS 159`). The ArduPilot install script breaks on paths with spaces: it can stop partway through, or it can write broken `PATH` lines to `~/.zshrc`. Folders synced to iCloud also slow the build down.

```bash
cd ~
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout Plane-4.6.3        # a release tag (there is no Plane-4.6 branch); match the FC firmware
git submodule update --init --recursive
git describe --tags             # should print Plane-4.6.3
Tools/environment_install/install-prereqs-mac.sh
```

Don't pass `-y` to the Mac script. On a Mac, `-y` also installs pyenv with its own Python and the ARM firmware toolchain, and SITL needs neither. Answer the prompts like this instead:

| Prompt | Answer |
|---|---|
| Install python using pyenv | `N` |
| Install ArduPilot STM32 toolchain | `N` |
| Add `~/ardupilot/Tools/autotest` to your PATH | `y` |
| Add ArduPilot Bash Completion | `y` |
| Append CCache to your PATH | either (the path it adds only exists on Intel Macs) |

Then close Terminal and open a new window, and check:

```bash
which sim_vehicle.py            # should print /Users/<you>/ardupilot/Tools/autotest/sim_vehicle.py
which mavproxy.py               # should print a path, not "not found"
```

### Patch needed on current macOS (do this before building)

Current Xcode no longer includes the old "classic" linker. Without it, the SITL link step fails like this:

```
ld: warning: -ld_classic is no longer supported and will be ignored
ld: pointer not aligned in '__ZN12AP_FWVersion5fwverE'+0x34 (...)
clang++: error: linker command failed with exit code 1
```

This is ArduPilot issue [#34890](https://github.com/ArduPilot/ardupilot/issues/34890). Until a fix (PR [#34924](https://github.com/ArduPilot/ardupilot/pull/34924)) reaches a Plane release, remove `PACKED` from the firmware-version struct in your local copy:

```bash
cd ~/ardupilot
sed -i '' '/AP_FWVersion/s/PACKED //' libraries/AP_Common/AP_FWVersion.h
git diff --stat                 # should show only AP_FWVersion.h changed
```

The patch only matters for the Mac SITL build. Leave it uncommitted. It isn't needed for flight-controller firmware builds. Run `git stash` before you check out a different tag.

### Build

```bash
./waf configure --board sitl
./waf plane
```

The build is done when it prints `'plane' finished successfully`. The `-ld_classic is no longer supported` warning still appears, and it is harmless once the patch is in.

Then clone this repo into your home folder too, the same way as on Windows (section 2 of `setup-windows.md`: green **Code** button, personal access token):

```bash
cd ~
git clone <repo URL> ai-plane-aerobatics
```

A GitHub Desktop clone in `~/Documents/GitHub/ai-plane-aerobatics` also works, since that path has no spaces. Use it wherever this guide says `~/ai-plane-aerobatics`.

## 3. First flight in SITL

Adding the ARC location and the `mode FBWA` / `arm throttle` / `rc 3 1800` / `mode RTL` sequence are the same as section 3 of `setup-windows.md`. **The launch command is different on Mac.**

On Apple Silicon Macs, SITL turns on strict floating-point error checking, and a floating-point error stops the simulator. ArduPlane's airspeed-scaling code hits one right at startup, while airspeed is still 0. The console shows `AP: ArduPilot Ready`, then `link 1 down` and repeated `no link`. Turn the check off with the `SIM_FLOAT_EXCEPT` parameter. It's a developer debugging aid and doesn't change how the plane flies. It must be set before boot, so it goes in a parameter file. Create the file once:

```bash
echo "SIM_FLOAT_EXCEPT 0" > ~/sitl-macos.parm
```

Then always launch with it:

```bash
cd ~/ardupilot/ArduPlane
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC --add-param-file ~/sitl-macos.parm
```

Use `--add-param-file ~/sitl-macos.parm` wherever `setup-windows.md` or `baseline/README.md` shows a `sim_vehicle.py` command.

**Connecting QGroundControl:** start SITL first, then open QGroundControl. `sim_vehicle.py` forwards MAVLink to UDP port 14550, and QGroundControl listens there by default, so it connects automatically without a TCP link. If it doesn't, add a link in **Application Settings → Comm Links**: type TCP, host `127.0.0.1`, port `5762`.

If macOS asks whether `arduplane`, `mavproxy` or QGroundControl may accept incoming network connections, click **Allow**.

**Troubleshooting on Mac:**

- The WSL items in the Windows guide (time moving backwards, keypresses turning into numbers) don't apply.
- If a leftover SITL from an earlier run is still going, clear it with `pkill -f arduplane; pkill -f mavproxy` before launching again.
- `no link` right after `ArduPilot Ready` means the simulator process died. Check that you passed `--add-param-file ~/sitl-macos.parm`. To see the simulator's own error output, look for the `RiTW:` line in the terminal where you ran `sim_vehicle.py`. Depending on your setup, it either names a log file (usually `/tmp/ArduPlane.log`) or the output is in a second Terminal window running `arduplane`.
- `sim_vehicle.py: command not found` means the PATH line is missing or points at an old location. Fix it with the commands below, then open a new Terminal window:

  ```bash
  echo 'export PATH=$HOME/ardupilot/Tools/autotest:$PATH' >> ~/.zshrc
  echo 'source $HOME/ardupilot/Tools/completion/completion.zsh' >> ~/.zshrc
  ```

## 4. Run the Lua aerobatics roll (baseline)

Same as section 4 of `setup-windows.md`. The paths are identical (`~/ardupilot/ArduPlane/scripts/`, `~/ardupilot/ArduPlane/logs/*.BIN`), so follow [`baseline/README.md`](../baseline/README.md) as written, adding `--add-param-file ~/sitl-macos.parm` to any `sim_vehicle.py` command.

## 5. Python for logs and ML

There is no `apt` step. Python's `venv` is built in. On a Mac, plain `pip install torch` gets the right build, so don't use the CPU-only index URL from the Windows guide.

```bash
python3 -m venv ~/venvs/aero
source ~/venvs/aero/bin/activate
pip install pymavlink numpy pandas matplotlib jupyter
pip install torch
pip install gymnasium stable-baselines3   # for the RL stage later
```

The quick log check is the same as on Windows:

```bash
python -c "from pymavlink import mavutil; m=mavutil.mavlink_connection('$(ls -t ~/ardupilot/ArduPlane/logs/*.BIN | head -1)'); print(m.recv_match(type='ATT'))"
```

## 6. For later

Same as section 6 of `setup-windows.md` (JSBSim, Pi Zero 2 W).

## You're set up when

You can launch `plane-3d` in SITL, see it in QGroundControl, trigger one roll from the Lua script, and print an `ATT` message from the `.BIN` log in Python.
