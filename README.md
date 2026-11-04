# AI Fixed-Wing Aerobatics

UCI EECS 159A/B. A neural network policy on a Raspberry Pi Zero 2 W flies aerobatics (starting with a roll) on an ArduPlane aircraft over MAVLink. The safety pilot's RC switch always overrides it.

Stages: SITL (fall), Pi + FC bench (winter), real flight (spring).

Team: Paul Ngo (FC/ArduPlane), Baha Meral (airframe, electronics), Ali Mortada (sim, ML), Anthony Tran (Pi-FC interface, data). Advisor: Prof. Peter Burke.

## Quick start

```bash
./aero setup     # one time: ArduPilot Plane-4.6.3 SITL, Lua aerobatics, Python venv
./aero sim       # FlightGear + SITL at ARC (--gcs: Mission Planner/QGC, --map: MAVProxy map)
./aero roll      # second terminal: automated Lua roll
./aero view      # 3D replay of the newest log
./aero stop      # kill SITL, MAVProxy, FlightGear
```

| Doc | Covers |
|---|---|
| [docs/setup-windows.md](docs/setup-windows.md) | WSL2, Mission Planner, FlightGear |
| [docs/setup-macos.md](docs/setup-macos.md) | macOS differences, QGroundControl |
| [docs/3d-viewing.md](docs/3d-viewing.md) | FlightGear live view, browser replay |
| [baseline/README.md](baseline/README.md) | Lua maneuvers: params, `aero roll` options, manual flying |
| [sim/README.md](sim/README.md) | Start locations, sim tools |
| [data/README.md](data/README.md) | Training log conversion, labeling, schema and quality checks |

## Commands

| Command | Purpose |
|---|---|
| `./aero left-turn --help` | SITL left-turn script; see `baseline/README.md` |
| `./aero loop --help` | SITL loop script; see `baseline/README.md` |
| `./aero data --help` | Labeled DataFlash log to causal state/action CSV and quality metadata |

See [data/README.md](data/README.md) for labeling, channel calibration, output schema and split rules.

## Layout

| Folder | Contents |
|---|---|
| `docs/` | Setup guides, report figures |
| `sim/` | Start locations, params, `tools/` scripts |
| `baseline/` | Lua aerobatics baseline |
| `data/` | Dataset descriptions (no logs) |
| `ml/` | Behavior cloning and RL |
| `onboard/` | Pi code: MAVLink in, policy, commands out |
| `hardware/` | Wiring, parts, FC params |

## Rules

- No logs, videos, datasets or models in git. Use the shared drive.
- Branch + PR for every change. New repeatable steps go in `./aero` as a `cmd_<name>` function.
