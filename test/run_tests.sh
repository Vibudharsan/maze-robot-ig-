#!/usr/bin/env bash
# Desktop checks (no hardware): planner/explorer simulation + host compile of the firmware.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/meshmerize-test"
mkdir -p "$OUT"
FLAGS="-std=c++11 -O2 -Wall -Wextra -Werror"
g++ $FLAGS -I../Meshmerize test_coursemap.cpp ../Meshmerize/CourseMap.cpp -o "$OUT/test_coursemap"
"$OUT/test_coursemap"
g++ $FLAGS -Wshadow -Imock -I../Meshmerize -x c++ ../Meshmerize/Robot.cpp ../Meshmerize/CourseMap.cpp \
    mock/mock_main.cpp -o "$OUT/robot_host"
"$OUT/robot_host" | head -3
echo "host build OK"
# Closed-loop simulation of the unmodified firmware: nominal + model-error corners.
g++ $FLAGS -Imock -I../Meshmerize -x c++ ../Meshmerize/Robot.cpp ../Meshmerize/CourseMap.cpp \
    sim_robot.cpp -o "$OUT/sim_robot"
for cfg in "1.04 0.035 6 1.7 7" "0.88 0.080 20 -6 11" "1.15 0.080 20 6 12"; do
  set -- $cfg
  printf "sim vscale=%s tau=%s noise=%s angle=%s: " "$1" "$2" "$3" "$4"
  SIM_VSCALE=$1 SIM_TAU=$2 SIM_NOISE=$3 SIM_ANGLE=$4 SIM_SEED=$5 "$OUT/sim_robot" > "$OUT/sim.log" \
    || { tail -30 "$OUT/sim.log"; exit 1; }
  grep SUMMARY "$OUT/sim.log" | sed 's/SUMMARY //'
done
# Real target build (needs arduino-cli + arduino:avr core):
#   arduino-cli compile --fqbn arduino:avr:nano --warnings all ../Meshmerize
