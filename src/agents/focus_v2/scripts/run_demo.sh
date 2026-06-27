#!/bin/bash
# Headless Focus V2 mark-rounding demo: xdyn co-sim server + Gazebo + helmsman.
# Assumes ROS 2 and the LOTUSim core + this workspace are sourced, and that
# LOTUSIM_PATH points at the LOTUSim core checkout. Usage: run_demo.sh [duration_s]
set +e
: "${LOTUSIM_PATH:?set LOTUSIM_PATH to the LOTUSim core checkout}"
PORT=12345; DT=0.02; DUR=${1:-80}

cleanup(){ kill "$XPID" "$GPID" "$HPID" 2>/dev/null; }
trap cleanup EXIT

# 1. xdyn co-simulation server for the sailboat (run from the models dir so the
#    mesh path in focus_v2.yaml resolves).
( cd "$LOTUSIM_PATH/assets/models" \
  && xdyn-for-cs focus_v2/focus_v2.yaml --address 127.0.0.1 --port "$PORT" --dt "$DT" -s rk4 ) &
XPID=$!; sleep 4

# 2. Gazebo server (headless) running the demo world.
export GZ_SIM_RESOURCE_PATH="$LOTUSIM_PATH/assets/models:$GZ_SIM_RESOURCE_PATH"
gz sim -s -r "$LOTUSIM_PATH/assets/worlds/focus_v2_demo.world" &
GPID=$!; sleep 8

# 3. Closed-loop helmsman: sails to the mark and rounds it.
ros2 run focus_v2 helmsman &
HPID=$!

sleep "$DUR"
