#!/bin/sh
# Headless simulator for the wpilib-simulator CLI: no GUI, no scripted test. The WebSocket server
# listens on ws://localhost:3300/wpilibws and the CLI (or its agent skill) drives the robot:
#
#   JAVA_HOME=~/wpilib/2027_alpha7/jdk sh tools/sim-ws.sh        # leave it running, then:
#   wpilib-simulator status
#   wpilib-simulator send SimDevice SimDS '{">opmode": "Match"}'  # pick the opmode (see below)
#   wpilib-simulator enable                                       # no --mode: the opmode sets it
#   wpilib-simulator joystick 0 --axes 0,-0.5                     # driver: left stick forward
#   wpilib-simulator joystick 0                                   # release the sticks
#   wpilib-simulator disable
#
# Install the CLI once: npm install -g wpilib-simulator, then (alpha 7 only)
# sh ~/systemcore/sim/patch-wpilib-simulator.sh: without the patch every command hangs.
# Stop the sim with Ctrl-C. Output: build/sim-ws.log. AdvantageScope connects as usual (NT 5810).
# The robot code runs with no calibration file (constants only), whatever a GUI sim saved. Set
# CALIBRATION_FILE to a file to use it.
#
# Opmodes: WPILib 2027 alpha 7 cannot select one over the WebSocket (allwpilib#9660 is newer), so
# `enable --opmode` does not work and `status` always shows "OpMode: none". With SIM_WS=1 the robot
# code reads the SimDevice "SimDS" instead (frc.robot.sim.SimWsOpModes): its ">opmode" value is an
# opmode name from the DS list, printed at startup ("SimDS opmodes: ..." in build/sim-ws.log).
# A change made while enabled waits for the disable, as on the DS.
# Driver gamepad (port 0) axes: 0 left X, 1 left Y (negative = forward), 2 right X (turn),
# 4 left trigger (intake). Joystick input sent this way does reach the Gamepad.
set -u
cd "$(dirname "$0")/.."
LIB="$PWD/build/jni/release"
LOG="$PWD/build/sim-ws.log"
# A sim of this project left from an earlier run holds the NetworkTables port (5810) and the
# WebSocket port (3300). Stop it first.
OLD=$(pgrep -f "bin/java .*$PWD/build/classes/java/main.* frc.robot.Main" || true)
if [ -n "$OLD" ]; then
    echo "Stopping a sim of this project left from an earlier run (PID $OLD)"
    kill $OLD
    sleep 2
fi
echo "Starting the sim (log: $LOG). The WebSocket server is up when 'wpilib-simulator status' answers."
SIM_WS=1 CALIBRATION_FILE="${CALIBRATION_FILE:-$PWD/build/no-calibration.json}" \
    DYLD_LIBRARY_PATH="$LIB" LD_LIBRARY_PATH="$LIB" JAVA_TOOL_OPTIONS="-Djava.library.path=$LIB" \
    sh ./gradlew run -q > "$LOG" 2>&1
