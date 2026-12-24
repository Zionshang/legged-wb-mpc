#!/usr/bin/env bash
# Benchmark of the four formulations on one simulated clock (no DDS, no display).
#   default      solve times on the same inputs, and two walks (0.6 and 1.2 m/s) per formulation
#   PUSH=1       also 12 pushes per formulation (our own choice of pushes)
#   MODE=full    all cases of docker/REPLICATION_LOG.md
#   THREADS=8    solver threads of the timing part (default 2; at least 2)
set -eu
cd "$(dirname "$0")/.."
MODE="${MODE:-quick}"
OUT="${OUT:-$(mktemp -d)}"
JOBS="${JOBS:-2}"
BENCH=docker/bench/build/lockstep
mkdir -p "$OUT/logs"
python3 docker/make_cases.py "$OUT" "$MODE" "${PUSH:-0}"

docker/bench/build/check_jacobians config/parm.yaml 2>&1 | grep '^.jacobian'

if [ -z "${LISTS:-}" ]; then
  # solve times: all four formulations solve the same recorded MPC inputs, interleaved
  if [ "$MODE" = full ]; then threads="${THREADS:-2 3}"; reps=3; else threads="${THREADS:-2}"; reps=1; fi
  for th in $threads; do
    echo "[demo] solve times with $th solver threads ..."
    "$BENCH" replay config/parm.yaml robot/go2/scene_flat.xml 0.6 "$OUT/replay_t$th.csv" "$th" "$reps" > "$OUT/logs/replay_t$th.txt" 2>&1
  done
fi

# closed loop, one process per formulation and case list
run_list() {
  scene=robot/go2/scene_flat.xml
  if [ "$2" = step ]; then scene=robot/go2/scene.xml; fi
  awk -F, -v v="$3" 'NR == 1 || $2 == v' "$1/$2.csv" > "$1/logs/$2_$3.cases"
  echo "[demo] $2: $3 ..."
  "$4" sim config/parm.yaml "$scene" "$1/logs/$2_$3.cases" "$1/res_$2_$3.csv" 2 "$1/logs/$2_$3.traj.csv" \
    > "$1/logs/$2_$3.txt" 2>&1
}
export -f run_list
for list in ${LISTS:-nominal step push nominal_lat10 push_lat10 vertical}; do
  [ -f "$OUT/$list.csv" ] || continue
  for v in FWD CFWD ID CID; do echo "$list $v"; done
done | xargs -P "$JOBS" -L 1 bash -c 'run_list "$0" "$2" "$3" "$1"' "$OUT" "$BENCH"

if [ -z "${LISTS:-}" ]; then python3 docker/analyze.py "$OUT" "$MODE"; fi
