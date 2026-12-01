# AI Fixed-Wing Aerobatics

UCI EECS 159A/B. A neural network policy on a Raspberry Pi Zero 2 W flies aerobatics (starting with a roll) on an ArduPlane aircraft over MAVLink. The safety pilot's RC switch always overrides it.

Stages: SITL (fall), Pi + FC bench (winter), real flight (spring).

Team: Paul Ngo (FC/ArduPlane), Baha Meral (airframe, electronics), Ali Mortada (sim, ML), Anthony Tran (Pi-FC interface, data). Advisor: Prof. Peter Burke.

## Quick start

```bash
./aero setup     # one time: ArduPilot Plane-4.6.3 SITL, Lua aerobatics, Python venv
./aero sim       # FlightGear + SITL at ARC (--gcs: Mission Planner/QGC, --map: MAVProxy map)
                 # --model ft3d: our FT 3D airframe instead of ArduPilot's plane-3d
./aero model     # build and check the FT 3D model (sim/models/ft3d/ft3d.ini) without SITL
./aero roll      # second terminal: automated Lua roll
./aero view      # 3D replay of the newest log
./aero logcheck  # check the newest log has the training data at 20 Hz+
./aero csv       # logcheck, then one training CSV per Lua trick in data/processed/
./aero dataset   # unattended: 60 FT 3D rolls from varied conditions -> data/processed/roll_dataset/
./aero train     # behavior cloning: train the roll policy on the dataset -> data/models/roll_bc.npz
./aero policy    # second terminal: the learned policy flies the roll in ACRO
./aero stop      # kill SITL, MAVProxy, FlightGear
```

| Doc | Covers |
|---|---|
| [docs/setup-windows.md](docs/setup-windows.md) | WSL2, Mission Planner, FlightGear |
| [docs/setup-macos.md](docs/setup-macos.md) | macOS differences, QGroundControl |
| [docs/3d-viewing.md](docs/3d-viewing.md) | FlightGear live view, browser replay |
| [docs/setup-pi.md](docs/setup-pi.md) | Raspberry Pi: policy timing against SITL over Wi-Fi |
| [baseline/README.md](baseline/README.md) | Lua maneuvers: params, `aero roll` options, manual flying |
| [sim/README.md](sim/README.md) | Start locations, airframe models, sim tools |
| [data/README.md](data/README.md) | Training CSV columns, units and source messages |
| [ml/README.md](ml/README.md) | Roll policy: training, flying it in SITL, comparing with Lua |

## Layout

| Folder | Contents |
|---|---|
| `docs/` | Setup guides, report figures |
| `sim/` | Start locations, airframe models, params, `tools/` scripts |
| `baseline/` | Lua aerobatics baseline |
| `data/` | Dataset descriptions (no logs) |
| `ml/` | Behavior cloning and RL |
| `onboard/` | Pi code: MAVLink in, policy, commands out |
| `hardware/` | Wiring, parts, FC params |
| `tests/` | pytest suite, no SITL (`python3 -m pytest tests`) |

## Rules

- No logs, videos, datasets or models in git. Use the shared drive.
- Branch + PR for every change. New repeatable steps go in `./aero` as a `cmd_<name>` function.
