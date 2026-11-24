#!/bin/bash
# Start ArduPlane SITL at the ARC field with the FlightGear view on.
# MAVProxy runs in this terminal without its console and map windows.
#
#   ./sim/tools/start_sitl.sh               # plane-3d (ArduPilot's built-in model), any OS
#   ./sim/tools/start_sitl.sh --model ft3d  # our FT 3D, built from sim/models/ft3d/ft3d.ini
#   ./sim/tools/start_sitl.sh --no-fg       # without the FlightGear view
#   ./sim/tools/start_sitl.sh --map         # also open the MAVProxy console and map
#   ./sim/tools/start_sitl.sh -w            # extra options go to sim_vehicle.py (-w wipes params)
#   ./sim/tools/start_sitl.sh --model ft3d --headless DIR --speedup 8
#                                           # unattended: SITL only, no MAVProxy or FlightGear,
#                                           # fresh params, eeprom/logs in DIR, MAVLink on TCP 5760
#
# Always launches from ~/ardupilot/ArduPlane (or $ARDUPILOT_DIR/ArduPlane), because
# the aerobatics script and the saved parameters live there. Starting SITL from
# another folder gives a plane without them.

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ARDUPILOT_DIR/ArduPlane" || { echo "No $ARDUPILOT_DIR/ArduPlane. Set ARDUPILOT_DIR."; exit 1; }

FG=(--enable-fgview)
MAP=()
MODEL=plane-3d
HEADLESS=""
SPEEDUP=1
while true; do
    case "$1" in
        --no-fg) FG=(); shift ;;
        --map)   MAP=(--console --map); shift ;;
        --model) MODEL="$2"; shift 2 ;;
        --headless) HEADLESS="$2"; shift 2 ;;
        --speedup)  SPEEDUP="$2"; shift 2 ;;
        *) break ;;
    esac
done
if [ -n "$HEADLESS" ] && [ "$MODEL" = plane-3d ]; then
    echo "--headless needs a JSBSim model (--model ft3d)."; exit 1
fi

if [ "$MODEL" = plane-3d ]; then
    FRAME=(-f plane-3d)
else
    # JSBSim model built from sim/models/<name>/<name>.ini. SITL runs JSBSim from
    # Tools/autotest and loads aircraft/<name>/<name>.xml, so link the folder in there.
    src="$SIM_DIR/models/$MODEL"
    "${AERO_PYTHON:-python3}" -c "import jsbsim" 2>/dev/null \
        || { echo "The jsbsim Python package is missing. Run ./aero setup."; exit 1; }
    "${AERO_PYTHON:-python3}" "$SIM_DIR/tools/build_model.py" "$MODEL" || exit 1
    link="$ARDUPILOT_DIR/Tools/autotest/aircraft/$MODEL"
    if [ -e "$link" ] && [ ! -L "$link" ]; then
        echo "$link exists and is not a link to $src. Move it away first."; exit 1
    fi
    ln -sfn "$src" "$link"
    export PATH="$SIM_DIR/tools/jsbsim_cmd:$PATH"   # "JSBSim" command (pip package wrapper)
    FRAME=(-f jsbsim --model "jsbsim:$MODEL")
    [ -f "$SIM_DIR/params/$MODEL.parm" ] && FRAME+=(--add-param-file "$SIM_DIR/params/$MODEL.parm")
    echo "Model: $MODEL (JSBSim, $src)"
fi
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
    EXTRA=(--add-param-file "$SIM_DIR/params/sitl-macos.parm")
fi

if [ -n "$HEADLESS" ]; then
    # The SITL binary directly, without sim_vehicle.py: that opens a terminal window,
    # tmux pane or /tmp log depending on the desktop, and starts MAVProxy.
    # Same parameter files as sim_vehicle.py would load, in the same order.
    BIN="$ARDUPILOT_DIR/build/sitl/bin/arduplane"
    [ -x "$BIN" ] || { echo "No $BIN. Run ./aero setup."; exit 1; }
    DEFAULTS="$ARDUPILOT_DIR/Tools/autotest/default_params/plane-jsbsim.parm"
    for ((i = 0; i < ${#FRAME[@]}; i++)); do
        [ "${FRAME[$i]}" = --add-param-file ] && DEFAULTS+=",${FRAME[$((i + 1))]}"
    done
    [ ${#EXTRA[@]} -gt 0 ] && DEFAULTS+=",${EXTRA[1]}"
    HOME_ARC=$(grep '^ARC=' "$SIM_DIR/locations.txt" | cut -d= -f2)
    [ -n "$HOME_ARC" ] || { echo "No ARC line in $SIM_DIR/locations.txt"; exit 1; }
    mkdir -p "$HEADLESS"
    # The aerobatics script is loaded from ./scripts
    ln -sfn "$ARDUPILOT_DIR/ArduPlane/scripts" "$HEADLESS/scripts"
    cd "$HEADLESS" || exit 1
    exec "$BIN" -S -w --model "jsbsim:$MODEL" --speedup "$SPEEDUP" --defaults "$DEFAULTS" \
        --home "$HOME_ARC" -I0 "$@"
fi

if [ "$MODEL" != plane-3d ] && [ "$(uname)" = "Darwin" ] && [ -n "$DISPLAY" ]; then
    # With DISPLAY set (XQuartz sets it for every Mac app), sim_vehicle.py opens SITL in a new
    # Terminal window whose fresh login shell has neither jsbsim_cmd on PATH nor AERO_PYTHON,
    # so SITL can't start JSBSim. Without DISPLAY it runs SITL in the background with this
    # environment and writes its console to /tmp/ArduPlane.log.
    unset DISPLAY
    echo "SITL console: /tmp/ArduPlane.log"
fi

exec sim_vehicle.py -v ArduPlane "${FRAME[@]}" -L ARC "${MAP[@]}" "${FG[@]}" "${EXTRA[@]}" "$@"
