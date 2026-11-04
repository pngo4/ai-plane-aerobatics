# Windows setup

SITL runs in WSL2 Ubuntu. Mission Planner and FlightGear run on Windows. Needs about 25 GB free and about 1 hour, mostly the ArduPilot build.

## 1. Windows installs

| Tool | Source |
|---|---|
| WSL2 + Ubuntu 22.04 | Admin PowerShell: `wsl --install -d Ubuntu-22.04` (add `--location D:\WSL\Ubuntu` for another drive) |
| VS Code + WSL extension | code.visualstudio.com |
| Mission Planner | ardupilot.org/planner |
| FlightGear | flightgear.org/download (first-run notes in [3d-viewing.md](3d-viewing.md)) |

## 2. Setup (Ubuntu)

Clone into the Ubuntu home folder: builds on `/mnt/c` are slow. The repo is private, so git asks for a GitHub [personal access token](https://github.com/settings/tokens) as the password.

```bash
cd ~
git clone <repo URL> ai-plane-aerobatics
cd ai-plane-aerobatics
./aero setup
```

A GitHub Desktop clone also works from `/mnt/c/Users/<user>/Documents/GitHub/ai-plane-aerobatics`. ArduPilot still goes in `~/ardupilot`.

`./aero setup` is idempotent:

1. Clones ArduPilot `Plane-4.6.3` into `~/ardupilot`.
2. Runs `install-prereqs-ubuntu.sh -y`, which asks for sudo. Reopen the terminal afterwards so `sim_vehicle.py` is on PATH.
3. Builds `./waf configure --board sitl && ./waf plane` (30 to 60 min the first time).
4. Copies `plane_aerobatics.lua` into `ArduPlane/scripts/`.
5. Writes the `ARC` line to `~/.config/ardupilot/locations.txt`.
6. Creates the venv `~/venvs/aero`: CPU torch, then `requirements.txt`.

## 3. Use

| Command | Action |
|---|---|
| `./aero sim` | FlightGear (Windows) + SITL at ARC. MAVProxy in this terminal. `--gcs` also opens Mission Planner, `--map` the MAVProxy console and map, `--no-fg` skips FlightGear, `-w` wipes params. |
| `./aero roll` | Automated roll ([baseline/README.md](../baseline/README.md)). |
| `./aero view [log]` | Browser 3D replay ([3d-viewing.md](3d-viewing.md)). |
| `./aero stop` | Kill SITL, MAVProxy and FlightGear. |

**Mission Planner** (optional, for watching; `./aero sim --gcs` opens it from the default install folder, or set `MISSION_PLANNER` to its Windows path): connect over TCP to `127.0.0.1:5762` (not UDP). Allow it through the firewall. `./aero roll` does not need it; it waits for GPS/EKF pre-arm checks (about a minute after SITL starts) before arming.

Logs go to `~/ardupilot/ArduPlane/logs/*.BIN`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `time moved backwards` spam | `sudo systemctl disable --now systemd-timesyncd`, then relaunch |
| Keypresses print as numbers | Open a new terminal |
| `SITL is already running` | `./aero stop` |
| Plane missing in FlightGear | See [3d-viewing.md](3d-viewing.md#troubleshooting) |

## Later

- **JSBSim:** custom airframe model, `sim_vehicle.py --model JSBSim`.
- **Pi Zero 2 W:** Raspberry Pi OS Lite 64-bit, SSH, `pip install pymavlink`, MAVLink to SITL over Wi-Fi UDP.
