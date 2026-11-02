# AI Fixed-Wing Aerobatics

UCI EECS 159A/B senior project. A small neural network policy flies aerobatic maneuvers (starting with a roll) on an ArduPlane aircraft. The policy runs on a Raspberry Pi Zero 2 W and sends MAVLink commands to the flight controller. The safety pilot can always take control back with one switch.

Stages: simulation (fall), bench with the real Pi and flight controller (winter), then real flight with simple maneuvers.

Team: Paul Ngo (lead, FC/ArduPlane), Baha Meral (airframe, electronics), Ali Mortada (sim, ML), Anthony Tran (Pi-to-FC interface, data pipeline). Advisor: Prof. Peter Burke.

## Layout

| Folder | What goes there |
|---|---|
| `docs/` | Setup guides, checklists, figures for reports |
| `sim/` | ArduPilot SITL launch commands, params, `sim/tools/` log converters |
| `baseline/` | ArduPlane Lua aerobatics baseline: params and commands that fly a roll |
| `data/` | Dataset descriptions and attempt lists (not the logs themselves) |
| `ml/` | Behavior cloning and RL training code |
| `onboard/` | Code that runs on the Pi: MAVLink reader, policy runner, command sender |
| `hardware/` | Wiring notes, parts list, FC param files |

## Getting started

Windows setup (WSL2, ArduPilot SITL, Mission Planner, Python): [docs/setup-windows.md](docs/setup-windows.md).

## Rules

- No `.BIN` logs, videos, datasets or model files in git. Put them on the shared drive and link them.
- Work on a branch and open a PR. Paul reviews.
