# AGENTS.md

Operating rules, safety constraints, and design standards for AI agents working in the `ai-plane-aerobatics` repository. The project develops a learned control policy for fixed-wing aerobatics on ArduPlane, progressing from ArduPilot SITL to a Raspberry Pi + flight controller bench, then to flight test.

---

## 1. Repository Layout

```text
ai-plane-aerobatics/
├── AGENTS.md          # agent operating rules (this file)
├── aero               # CLI: setup, sim, roll, view, stop
├── docs/              # platform setup (WSL2, macOS), 3D viewing
├── sim/
│   ├── locations.txt  # SITL start locations
│   ├── params/        # SITL parameter files (e.g. macOS float-exception fix)
│   └── tools/         # SITL launcher, FlightGear view, automated roll, log replay
├── baseline/          # ArduPilot Lua aerobatics baseline (non-AI reference)
├── ml/                # behavior cloning and RL training
├── onboard/           # Raspberry Pi runtime: MAVLink I/O, policy inference
├── data/              # dataset schema and notes (no raw logs)
├── hardware/          # wiring, parts, flight controller parameters
└── tests/             # pytest suite, no SITL required
```

Read `README.md` first, then the README or doc for the area being changed.

---

## 2. Version Control

* **Remote operations require explicit user permission**: `git push`, `git pull`, `git merge`.
* **Destructive operations are prohibited**: do NOT delete branches, force-push, rebase, `git reset --hard`, or otherwise rewrite history unless the user explicitly requests that specific operation. Even then, prefer a non-destructive alternative (new branch, `git revert`, new commit) and propose it first.
* All work happens on a feature branch, never directly on `main`.
* Stage or present changes locally for user review before any commit or synchronization.

---

## 3. Flight Safety and Assumptions

* **Assumption disclosure**: before implementing or executing anything that affects vehicle behavior, state the assumptions involved and obtain user approval. This covers:
  * ArduPilot parameters: flight modes, failsafes, geofence, scripting and `TRIK*` settings.
  * Maneuver entry conditions: altitude, airspeed, heading, distance from home.
  * Aircraft model values: mass, inertia, control-surface limits, SITL frame.
  * Any MAVLink command or RC override sent to a vehicle.
* **Required safeguards**: code that commands a vehicle must preserve pilot RC override, RTL on abort or `SIGINT`, and geofence enforcement. These must not be weakened or removed without permission.
* `onboard/` and `hardware/` contain code and parameters intended for the physical aircraft. Apply the same review standard as flight-critical code.
* **SITL-only scripts** (`sim/tools/`) may arm, take off, set SITL parameters and upload the field geofence through the existing `fly_roll.py` setup without a pilot in the loop. Keep them short, reuse that setup rather than adding new preflight checks, and run them in SITL before committing.

---

## 4. Software Design

* **DRY**: one implementation per responsibility. Before writing a MAVLink connection, log reader, or unit conversion, check `sim/tools/` and existing modules. When two scripts need the same logic, extract it into a shared module.
* **Single responsibility**: each module and function does one job. Separate I/O (MAVLink, file access, plotting) from pure logic (parsing, transforms, scoring, policy math).
* **Testability**: pure logic must run without SITL or hardware. Tests live in `tests/` and run with `pytest`.
* **KISS / YAGNI**: implement what the current stage requires. No speculative abstraction, configuration, or generality.
* **Explicit interfaces**: type hints on public functions. Units are encoded in names (`alt_m`, `roll_deg`, `t_s`); SI units by default.
* **Fail loudly**: validate inputs at boundaries and raise or exit with a clear message. No silent fallbacks on flight-relevant values.
* **Reproducibility**: notebooks are for exploration only; any repeatable step moves into a script. Training runs record seed, config, and data source.

---

## 5. Scripts and Runtime

* `aero` (repo root) is the single entry point for repeatable workflows; `./aero` lists commands. New workflows are added as a `cmd_<name>` function rather than documented as manual steps.
* Platform-specific handling belongs in `aero` and `sim/tools/start_sitl.sh` (e.g. the macOS linker patch in `aero setup`, `sim/params/sitl-macos.parm` added automatically on macOS). Do not reintroduce manual per-platform steps in docs.
* FlightGear is optional; `./aero sim --no-fg` runs SITL without it. Nothing may depend on FlightGear being present.
* Target platforms: Ubuntu (including WSL2) and macOS. Account for GNU/BSD differences (`sed -i`, `pgrep`, `readlink`).
* Python 3.10+. Each script has a module docstring with a usage example and an `argparse` CLI.
* Dependencies are declared in `requirements.txt`. `onboard/` is limited to `pymavlink`, `numpy`, and the inference runtime due to Pi Zero 2 W memory constraints.
* Line endings are governed by `.gitattributes` and must not be changed.

---

## 6. Paths and Data

* Version-controlled files use paths relative to the repository, or derived from `$HOME`, `$ARDUPILOT_DIR`, or `Path(__file__).resolve()`. Absolute or user-specific paths and usernames are prohibited in tracked files, including documentation.
* Flight logs (`.BIN`, `.tlog`), video, datasets, and model weights are never committed. Generated output is written outside the repository or to a gitignored directory.
* Notify the user when creating or modifying any untracked or gitignored file, with the path and a summary of the change.

---

## 7. Documentation

* Technically concise: no conversational filler or generic tutorial content.
* Written for any contributor on any machine.
* New scripts and commands are added to the tables in `README.md` and the relevant folder README.
* Data schemas (CSV columns, units, frames) are defined once in `data/README.md` and updated there first.
