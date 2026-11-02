# Getting started on Windows (sim first)

This gets one laptop to the point where you can fly the `plane-3d` frame in ArduPilot SITL, run the Lua aerobatics roll, and read the logs from Python. That covers box 1.1 in Proposal Update #2 (due Nov 9). Ali and Anthony can follow the same steps.

Budget about 2 hours, most of it waiting on the ArduPilot build.

## 1. Install on Windows

| What | Why | Where |
|---|---|---|
| WSL2 + Ubuntu 22.04 | ArduPilot SITL builds on Linux | PowerShell as admin: `wsl --install -d Ubuntu-22.04`, then reboot |
| Git for Windows | Optional, if you want git outside WSL too | git-scm.com |
| VS Code + "WSL" extension | Edit code that lives inside Ubuntu | code.visualstudio.com |
| Mission Planner | Ground station: map, params, logs, joystick | ardupilot.org/planner (Windows installer) |
| GitHub account access | Repo, branches, PRs | already have it (`pngo4`) |

QGroundControl also works, but Mission Planner is the better fit for ArduPlane params and reviewing dataflash logs, so start there.

Optional: a USB RC transmitter or gamepad so you can fly demonstration rolls by hand in SITL (box 1.2). Mission Planner can read it as a joystick.

## 2. Let Windows see SITL (one-time)

Create `C:\Users\duc20\.wslconfig` with:

```
[wsl2]
networkingMode=mirrored
```

Then run `wsl --shutdown` in PowerShell. With mirrored networking, Mission Planner on Windows can connect to SITL at `127.0.0.1` with no IP juggling. This needs Windows 11 22H2 or newer. On Windows 10, skip this and use the `--out` option in step 4.

## 3. Build ArduPilot SITL (inside Ubuntu)

```bash
sudo apt update && sudo apt install -y git
cd ~
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout Plane-4.6          # match the 4.6 firmware the MicoAir743 will run
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile                    # or close and reopen the terminal
./waf configure --board sitl
./waf plane
```

Keep the repo in the Ubuntu home folder (`~/`), not under `/mnt/c/`. Builds on the Windows drive are very slow.

## 4. First flight in SITL

```bash
cd ~/ardupilot/ArduPlane
sim_vehicle.py -v ArduPlane -f plane-3d --console --map
```

Windows 10 (no mirrored networking): add `--out=udp:$(ip route | awk '/default/ {print $3}'):14550` so Mission Planner gets the stream.

In the MAVProxy console:

```
mode FBWA
arm throttle
mode TAKEOFF        # or: rc 3 1800 to throttle up by hand
```

In Mission Planner, pick UDP, port 14550, Connect. You should see the plane on the map.

## 5. Run the Lua aerobatics roll (baseline)

```
param set SCR_ENABLE 1
```

Restart SITL, then copy the script into the SITL scripts folder:

```bash
mkdir -p ~/ardupilot/ArduPlane/scripts
cp ~/ardupilot/libraries/AP_Scripting/applets/Aerobatics/FixedWing/plane_aerobatics.lua ~/ardupilot/ArduPlane/scripts/
```

Restart SITL again. The README next to the script (`libraries/AP_Scripting/applets/Aerobatics/FixedWing/README.md`) lists the maneuver numbers and the `TRIK_` params for triggering a roll from an RC switch. Record the exact commands and params that work; that is the "done when" for the Lua baseline task.

Logs land in `~/ardupilot/ArduPlane/logs/*.BIN`. Do not commit them; put them on the shared drive.

## 6. Python for logs and ML (inside Ubuntu)

```bash
sudo apt install -y python3-venv
python3 -m venv ~/venvs/aero
source ~/venvs/aero/bin/activate
pip install pymavlink numpy pandas matplotlib jupyter
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install gymnasium stable-baselines3   # for the RL stage later
```

Quick check that pymavlink reads a log:

```bash
python -c "from pymavlink import mavutil; m=mavutil.mavlink_connection('$(ls -t ~/ardupilot/ArduPlane/logs/*.BIN | head -1)'); print(m.recv_match(type='ATT'))"
```

## 7. Later, not this week

- **JSBSim** for a custom model of Baha's plane: comes with the ArduPilot prereqs path (`sim_vehicle.py --model JSBSim`), but not needed until A5 is tested.
- **Pi Zero 2 W**: Raspberry Pi OS Lite (64-bit) via Raspberry Pi Imager, SSH on, `pip install pymavlink`. Anthony connects it to SITL over Wi-Fi UDP.

## Done when

You can launch `plane-3d` in SITL, see it in Mission Planner, trigger one roll from the Lua script, and print an `ATT` message from the `.BIN` log in Python.
