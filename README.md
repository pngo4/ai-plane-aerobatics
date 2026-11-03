# AI Fixed-Wing Aerobatics

UCI EECS 159A/B senior project. A small neural network policy flies aerobatic maneuvers (starting with a roll) on an ArduPlane aircraft. The policy runs on a Raspberry Pi Zero 2 W and sends MAVLink commands to the flight controller. The safety pilot can always take control back with one switch.

Stages: simulation (fall), bench with the real Pi and flight controller (winter), then real flight with simple maneuvers.

Team: Paul Ngo (FC/ArduPlane), Baha Meral (airframe, electronics), Ali Mortada (sim, ML), Anthony Tran (Pi-to-FC interface, data pipeline). Advisor: Prof. Peter Burke.

## Layout

| Folder | What goes there |
|---|---|
| `docs/` | Setup guides, checklists, figures for reports |
| `sim/` | SITL start locations and `sim/tools/` scripts (e.g. the automated roll) |
| `baseline/` | ArduPlane Lua aerobatics baseline: params and commands that fly a roll |
| `data/` | Dataset descriptions and attempt lists (not the logs themselves) |
| `ml/` | Behavior cloning and RL training code |
| `onboard/` | Code that runs on the Pi: MAVLink reader, policy runner, command sender |
| `hardware/` | Wiring notes, parts list, FC param files |

## Getting started

```bash
./aero setup     # one time: ArduPilot SITL, aerobatics script, Python env
./aero sim       # FlightGear + SITL at the ARC field
./aero roll      # in a second terminal: fly the Lua roll
./aero view      # 3D replay of the newest log
```

`./aero` with no arguments lists every command. New repeatable steps get added to it as the project grows.

1. Windows setup (WSL2, ArduPilot SITL, Mission Planner, Python): [docs/setup-windows.md](docs/setup-windows.md).
- macOS setup and Apple Silicon notes (linker patch, `SIM_FLOAT_EXCEPT` param file, QGroundControl): [docs/setup-macos.md](docs/setup-macos.md).
2. Fly the baseline roll in SITL: [baseline/README.md](baseline/README.md).
3. See the flight in 3D: [docs/3d-viewing.md](docs/3d-viewing.md).

## Rules

- No `.BIN` logs, videos, datasets or model files in git. Put them on the shared drive and link them.
- Work on a branch and open a PR for new features
