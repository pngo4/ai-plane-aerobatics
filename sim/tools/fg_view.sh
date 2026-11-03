#!/bin/sh
# Live 3D view of ArduPilot SITL in FlightGear (Mac and Linux).
# Start this first, then start SITL with --enable-fgview (see docs/3d-viewing.md).
# Extra FlightGear options can be added, e.g. ./fg_view.sh --aircraft=ufo

if command -v fgfs >/dev/null 2>&1; then
    FGFS=fgfs
elif [ -x /Applications/FlightGear.app/Contents/MacOS/fgfs ]; then
    FGFS=/Applications/FlightGear.app/Contents/MacOS/fgfs
else
    echo "FlightGear not found. Mac: install it from https://www.flightgear.org/download/ ;" \
         "Ubuntu: sudo apt install flightgear"
    exit 1
fi
echo "Using $FGFS"
echo "Waiting for SITL on UDP port 5503 ..."

# Start over the ARC field (sim/locations.txt). SITL moves the plane once it connects.
exec "$FGFS" \
    --native-fdm=socket,in,10,,5503,udp \
    --fdm=external \
    --aircraft=c172p \
    --lat=33.64311 --lon=-117.82610 --heading=120 \
    --enable-terrasync \
    --timeofday=noon \
    --wind=0@0 \
    --disable-sound \
    --disable-ai-models \
    --disable-random-objects \
    --fog-disable \
    --disable-fullscreen \
    --geometry=1280x800 \
    "$@"
