# Getting started on Windows (sim first)

This gets a Windows machine to the point where you can fly the `plane-3d` frame in ArduPilot SITL, run the Lua aerobatics roll, and read the logs from Python.

Budget about 2 hours, most of it waiting on the ArduPilot build. You need about 15 GB of disk space for everything (Ubuntu, ArduPilot and its toolchain, Python with PyTorch). Have 25 GB or more free so there is room for logs.

## 1. Install on Windows

| What | Why | Where |
|---|---|---|
| WSL2 + Ubuntu 22.04 | ArduPilot SITL builds on Linux | PowerShell as admin: `wsl --install -d Ubuntu-22.04` |
| VS Code + "WSL" extension | Edit code that lives inside Ubuntu | code.visualstudio.com |
| Mission Planner | Ground station: map, params, logs, joystick | ardupilot.org/planner (Windows installer) |
| Git for Windows | Optional, if you want git outside WSL too | git-scm.com |
| GitHub account with access to this repo | Branches and PRs | ask the repo owner to add you |

`wsl --install` drops you straight into Ubuntu and asks you to create a Linux username and password. If it asks you to reboot first, do that, then open "Ubuntu 22.04" from the Start menu.

Short on space on C:? Install Ubuntu on another drive with `wsl --install -d Ubuntu-22.04 --location D:\WSL\Ubuntu`.

QGroundControl also works, but Mission Planner is the better fit for ArduPlane params and reviewing dataflash logs, so start there.

Optional: a USB RC transmitter or gamepad so you can fly demonstration rolls by hand in SITL. Mission Planner can read it as a joystick.

## 2. Build ArduPilot SITL (inside Ubuntu)

Ubuntu opens in your Windows user folder (`/mnt/c/Users/...`). Always work from your Ubuntu home folder (`~`) instead, since builds on the Windows drive are very slow. The first command below takes you there.

```bash
cd ~
sudo apt update && sudo apt install -y git
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout Plane-4.6.3        # a release tag (there is no Plane-4.6 branch); match the FC firmware
git submodule update --init --recursive
git describe --tags             # should print Plane-4.6.3
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile                    # or close and reopen the terminal
./waf configure --board sitl
./waf plane
```

The build is done when it prints `'plane' finished successfully`. Expect 30 to 60 minutes the first time.

Then clone this repo into your Ubuntu home folder too. Get the URL from the green **Code** button on the repo's GitHub page. The repo is private, so git asks for your GitHub username and a [personal access token](https://github.com/settings/tokens) (not your password):

```bash
cd ~
git clone <repo URL> ai-plane-aerobatics
```

If you already use GitHub Desktop on Windows, a clone under `C:\Users\<your-username>\Documents\GitHub` works too. From Ubuntu it is at `/mnt/c/Users/<your-username>/Documents/GitHub/ai-plane-aerobatics`. Use that path wherever this guide says `~/ai-plane-aerobatics`.

## 3. First flight in SITL

Add the team's start location (the ARC fields at UCI) once:

```bash
mkdir -p ~/.config/ardupilot
cat ~/ai-plane-aerobatics/sim/locations.txt >> ~/.config/ardupilot/locations.txt
```

(Run it only once, or the line gets added twice.)

Then launch:

```bash
cd ~/ardupilot/ArduPlane
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC
```

Add `-w` the very first time to start from default parameters. Wait about a minute, until the console shows GPS lock and `EKF3 ... is using GPS`. Then type these into the same terminal (the prompt reads `MANUAL>`), one at a time:

```
mode FBWA
arm throttle
rc 3 1800
```

The plane takes off. Once it is about 50 m up, type `mode RTL` and it circles over the start point. In FBWA with no stick input it flies straight forever, so switch to RTL or LOITER before it leaves the field.

**Connect Mission Planner over TCP, not UDP:** in the top-right dropdown pick **TCP**, click Connect, host `127.0.0.1`, port `5762`. SITL keeps that port open for a second ground station, and it works with WSL2's default networking. The first connect takes about 30 seconds while it downloads parameters. If Windows Firewall asks about Mission Planner, click Allow.

**Troubleshooting issues:**

- MAVProxy may print `Warning, time moved backwards. Restarting timer.` over and over. Try `sudo systemctl disable --now systemd-timesyncd` on a WSL terminal and relaunch. The warnings don't affect the flight, but they can garble a command you are typing, so check the echoed line before pressing Enter.
- If keypresses start showing up as strings of numbers (for example after `wsl --shutdown`), close the terminal window and open a new one.
- If a leftover SITL from an earlier run is still going, clear it with `pkill -f arduplane; pkill -f mavproxy` before launching again.

## 4. Run the Lua aerobatics roll (baseline)

The exact parameters and steps live in [`baseline/README.md`](../baseline/README.md). In short: copy `plane_aerobatics.lua` into `~/ardupilot/ArduPlane/scripts/`, enable scripting, and set up one trick on an RC switch. Then let `sim/tools/fly_roll.py` take off, keep the plane inside a field-shaped fence and fly the roll for you:

```bash
cd ~/ai-plane-aerobatics
python3 sim/tools/fly_roll.py --rolls 3
```

It only needs pymavlink, which the ArduPilot install already put in place.

Type parameter changes **one block at a time** and wait for the prompt to come back after each `reboot`. The `TRIK_` parameters only appear after the script has run and the board has rebooted, so pasting everything at once fails with "Unable to find parameter".

Logs land in `~/ardupilot/ArduPlane/logs/*.BIN`. Do not commit them; put them on the shared drive.

## 5. Python for logs and ML (inside Ubuntu)

```bash
sudo apt install -y python3-venv
python3 -m venv ~/venvs/aero
source ~/venvs/aero/bin/activate
pip install pymavlink numpy pandas matplotlib plotly jupyter
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install gymnasium stable-baselines3   # for the RL stage later
```

Quick check that pymavlink reads a log:

```bash
python -c "from pymavlink import mavutil; m=mavutil.mavlink_connection('$(ls -t ~/ardupilot/ArduPlane/logs/*.BIN | head -1)'); print(m.recv_match(type='ATT'))"
```

To see a flight in 3D, run `python sim/tools/view3d.py <log>.BIN` from the repo folder (see [3d-viewing.md](3d-viewing.md)).

## 6. For later

- **JSBSim** for a custom model of our airframe: install JSBSim and launch with `sim_vehicle.py --model JSBSim`. Not needed until the stock `plane-3d` model stops being good enough.
- **Pi Zero 2 W**: Raspberry Pi OS Lite (64-bit) via Raspberry Pi Imager, SSH on, `pip install pymavlink`, then connect it to SITL over Wi-Fi UDP.

## You're set up when

You can launch `plane-3d` in SITL, see it in Mission Planner, trigger one roll from the Lua script, and print an `ATT` message from the `.BIN` log in Python.
