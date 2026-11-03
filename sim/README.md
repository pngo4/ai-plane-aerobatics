# Simulation

## Start location

`locations.txt` holds named SITL start points. Add them to your local list once:

```bash
mkdir -p ~/.config/ardupilot
cat sim/locations.txt >> ~/.config/ardupilot/locations.txt
```

Then launch with `-L <name>`, for example:

```bash
sim_vehicle.py -v ArduPlane -f plane-3d --console --map -L ARC
```

Or just run `./aero sim` from the repo folder, which does this from the right folder and opens FlightGear too.

| Name | Where | Notes |
|---|---|---|
| `ARC` | ARC fields (Anteater Recreation Center), UC Irvine | Middle of the field. Heading 120 runs along the field's long axis (NW to SE). Altitude 45 m matches the FlightGear terrain there (about 44.7 m), so the plane sits on the ground in both. |

## Tools

| Script | What it does |
|---|---|
| `tools/fly_roll.py` | Takes off, circles home and flies the Lua aerobatics roll automatically inside a field-shaped geofence. See `baseline/README.md`. |
| `tools/view3d.py` | Replays a `.BIN` or `.tlog` log in a 3D browser player (chase camera, roll-colored trail, jump to each trick). See `docs/3d-viewing.md`. |
| `tools/fg_view.bat`, `tools/fg_view.sh` | Opens FlightGear as a live 3D view of SITL (Windows / Mac and Linux). See `docs/3d-viewing.md`. |
| `tools/start_sitl.sh` | Starts plane-3d SITL at ARC from `~/ardupilot/ArduPlane` with the FlightGear view on (handles the WSL2 address). |
