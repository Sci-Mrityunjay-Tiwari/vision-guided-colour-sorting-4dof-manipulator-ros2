#!/usr/bin/env bash
# Copyright 2026 Mrityunjay Tiwari
# SPDX-License-Identifier: Apache-2.0
#
# run_batch.sh - run a large randomised experiment (e.g. 100 or 1000 trials) as a series of shorter batches.
#
# Why batches: a long simulation can stall or crash (VM sleep, out of memory, Gazebo hiccup). Each batch is a
# fresh launch of the whole system with its own seed, so a failure costs at most one batch, every finished object
# is already saved in the CSV, and the full run stays reproducible (batch i always uses seed BASE_SEED + i).
#
# Usage:   scripts/run_batch.sh TOTAL_TRIALS [TRIALS_PER_BATCH] [BASE_SEED] [extra launch arguments...]
# Examples:
#   scripts/run_batch.sh 100                     # 100 trials = 10 batches of 10, seeds 1..10
#   scripts/run_batch.sh 1000 20 1               # 1000 trials = 50 batches of 20, seeds 1..50
#   scripts/run_batch.sh 100 10 1 use_ground_truth:=true      # same layouts, ground-truth targets
# Environment variables (optional):
#   OUTPUT_DIR   where pick_place_metrics.csv and logs go   (default: ~/pick_place_results)
#   RAND_XY      random x/y offset per object in m           (default: 0.06)
#   RAND_YAW     random yaw offset per object in rad         (default: 0.5)
#   SECONDS_PER_TRIAL_LIMIT  watchdog per trial before a batch is aborted (default: 400)

# --- arguments ---------------------------------------------------------------------------------------------
TOTAL=${1:?usage: scripts/run_batch.sh TOTAL_TRIALS [TRIALS_PER_BATCH] [BASE_SEED] [extra launch args]}
CHUNK=${2:-10}
BASE_SEED=${3:-1}
shift $(( $# < 3 ? $# : 3 ))
OUT=${OUTPUT_DIR:-$HOME/pick_place_results}
RAND_XY=${RAND_XY:-0.06}
RAND_YAW=${RAND_YAW:-0.5}
LIMIT=${SECONDS_PER_TRIAL_LIMIT:-400}

# --- environment: ROS 2 + this workspace (the repository root is the colcon workspace) ----------------------
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [ ! -f "$REPO/install/setup.bash" ]; then
  echo "Workspace not built. Run: cd $REPO && colcon build" >&2; exit 1
fi
source "$REPO/install/setup.bash"
mkdir -p "$OUT/logs"

cleanup() {   # kill any simulator/ROS process left over from a previous batch
  pkill -f "ign gazebo" 2>/dev/null; pkill -f "gz sim" 2>/dev/null; pkill -f move_group 2>/dev/null
  pkill -f rviz2 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; sleep 3
}
trap 'echo; echo "Interrupted - stopping."; cleanup; exit 130' INT TERM

BATCHES=$(( (TOTAL + CHUNK - 1) / CHUNK ))
echo "Running $TOTAL trials in $BATCHES batch(es) of up to $CHUNK, seeds $BASE_SEED..$((BASE_SEED + BATCHES - 1))"
echo "Results: $OUT/pick_place_metrics.csv   Logs: $OUT/logs/"
START=$(date +%s)

# --- batch loop ----------------------------------------------------------------------------------------------
for (( i = 0; i < BATCHES; i++ )); do
  TRIALS=$(( TOTAL - i * CHUNK < CHUNK ? TOTAL - i * CHUNK : CHUNK ))
  SEED=$(( BASE_SEED + i ))
  LOG="$OUT/logs/batch_$(printf '%03d' "$i")_seed_${SEED}.log"
  echo "[$(date +%H:%M:%S)] batch $((i + 1))/$BATCHES: $TRIALS trials, seed $SEED -> $(basename "$LOG")"
  cleanup
  # headless, no viewers, and shut down by itself when the experiment node finishes
  timeout --signal=INT $(( TRIALS * LIMIT + 600 )) \
    ros2 launch manipulator_controller pick_place_experiment.launch.py \
      trials:="$TRIALS" seed:="$SEED" randomize_xy:="$RAND_XY" randomize_yaw:="$RAND_YAW" \
      gui:=false rviz:=false image_view:=false shutdown_on_finish:=true output_dir:="$OUT" "$@" \
      > "$LOG" 2>&1
  CODE=$?
  SUMMARY=$(grep -o "RUN [0-9_]*: .*objects sorted correctly[^.]*" "$LOG" | tail -1)
  if [ -n "$SUMMARY" ]; then echo "    $SUMMARY"; else echo "    batch ended without a summary (exit $CODE) - see log"; fi
done
cleanup

# --- analysis over all rows in the CSV -----------------------------------------------------------------------
echo "Finished in $(( ($(date +%s) - START) / 60 )) min. Analysing..."
ros2 run manipulator_controller analyze_results.py "$OUT/pick_place_metrics.csv"
