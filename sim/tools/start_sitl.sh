#!/bin/bash
# Start ArduPlane SITL (plane-3d at the ARC field) with the FlightGear view on.
# MAVProxy runs in this terminal without its console and map windows.
#
#   ./sim/tools/start_sitl.sh            # from the repo folder, any OS
#   ./sim/tools/start_sitl.sh --no-fg    # without the FlightGear view
#   ./sim/tools/start_sitl.sh --map      # also open the MAVProxy console and map
#   ./sim/tools/start_sitl.sh -w         # extra options go to sim_vehicle.py (-w wipes params)
#
# Always launches from ~/ardupilot/ArduPlane (or $ARDUPILOT_DIR/ArduPlane), because
# the aerobatics script and the saved parameters live there. Starting SITL from
# another folder gives a plane without them.

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
cd "$ARDUPILOT_DIR/ArduPlane" || { echo "No $ARDUPILOT_DIR/ArduPlane. Set ARDUPILOT_DIR."; exit 1; }

FG=(--enable-fgview)
MAP=()
while true; do
    case "$1" in
        --no-fg) FG=(); shift ;;
        --map)   MAP=(--console --map); shift ;;
        *) break ;;
    esac
done
if [ ${#FG[@]} -gt 0 ] && grep -qi microsoft /proc/version 2>/dev/null; then
    # WSL2: FlightGear runs on Windows. Unless WSL mirrors the Windows network,
    # 127.0.0.1 stays inside WSL, so send the view to the Windows host instead.
    mode=$(wslinfo --networking-mode 2>/dev/null)
    if [ "$mode" != "mirrored" ]; then
        WIN_IP=$(ip route show default | awk '{print $3; exit}')
        FG+=(-A "--fg $WIN_IP")
        echo "FlightGear view -> $WIN_IP:5503 (Windows)"
    fi
fi

# Apple Silicon: turn off SITL's floating-point traps (see sim/params/sitl-macos.parm).
EXTRA=()
if [ "$(uname)" = "Darwin" ]; then
    EXTRA=(--add-param-file "$(cd "$(dirname "$0")/../params" && pwd)/sitl-macos.parm")
fi

exec sim_vehicle.py -v ArduPlane -f plane-3d -L ARC "${MAP[@]}" "${FG[@]}" "${EXTRA[@]}" "$@"
