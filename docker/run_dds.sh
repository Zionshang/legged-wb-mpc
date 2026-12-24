#!/usr/bin/env bash
# The pipeline of the readme: unitree_mujoco (viewer in a virtual display) and wbmpc over DDS on "lo", keys by a pty.
# Usage: run_dds.sh [variant] [vx] [seconds of trot] [threads] [scene]
set -eu
cd "$(dirname "$0")/.."
VARIANT="${1:-CFWD}"; VX="${2:-0.5}"; SECS="${3:-10}"; THREADS="${4:-3}"; SCENE="${5:-scene_flat.xml}"
OUT="${OUT:-$(mktemp -d)}"
# this changes the copy inside the container, not the repository
sed -i -E "s/^ocp_variant: *[A-Z]+/ocp_variant: $VARIANT/; s/^num_threads: *[0-9]+/num_threads: $THREADS/" config/parm.yaml
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=1 DISPLAY=:99
Xvfb :99 -screen 0 320x240x24 > "$OUT/xvfb.txt" 2>&1 &
XV=$!
sleep 2
./simulate/build/unitree_mujoco -s "$SCENE" > "$OUT/sim_$VARIANT.txt" 2>&1 &
SIM=$!
trap 'kill $SIM $XV 2>/dev/null || true' EXIT
sleep 5
python3 docker/drive_keys.py "$OUT/ctl_$VARIANT.txt" "$OUT/pose_$VARIANT.csv" "$VX" "$SECS"
python3 docker/check_dds.py "$OUT/pose_$VARIANT.csv" "$OUT/ctl_$VARIANT.txt" "$VX"
