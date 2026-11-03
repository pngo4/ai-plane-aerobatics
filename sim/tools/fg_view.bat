@echo off
REM Live 3D view of ArduPilot SITL in FlightGear (Windows).
REM Start this first, then start SITL with --enable-fgview (see docs/3d-viewing.md).
REM Extra FlightGear options can be added after the script name, e.g. fg_view.bat --aircraft=ufo

set "FGBIN="
for /d %%D in ("%ProgramFiles%\FlightGear*") do if exist "%%D\bin\fgfs.exe" set "FGBIN=%%D\bin\fgfs.exe"
if not defined FGBIN (
    echo FlightGear not found in "%ProgramFiles%". Install it from https://www.flightgear.org/download/
    pause
    exit /b 1
)
echo Using %FGBIN%
echo Waiting for SITL on UDP port 5503 ...

REM Start over the ARC field (sim/locations.txt). SITL moves the plane once it connects.
"%FGBIN%" ^
    --native-fdm=socket,in,10,,5503,udp ^
    --fdm=external ^
    --aircraft=c172p ^
    --lat=33.64311 --lon=-117.82610 --heading=120 ^
    --enable-terrasync ^
    --timeofday=noon ^
    --wind=0@0 ^
    --disable-sound ^
    --disable-ai-models ^
    --disable-random-objects ^
    --fog-disable ^
    --disable-fullscreen ^
    --geometry=1280x800 ^
    %*
