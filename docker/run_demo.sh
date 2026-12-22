#!/bin/bash
# Headless demo. Env: DEMO_OUT (output folder), DATA (default /data), BAG_RATE (1.0),
# SKIP_CLOSED_LOOP=1 (reuse the closed-loop files already in DEMO_OUT)
set -o pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${DEMO_OUT:-$(mktemp -d)}
DATA=${DATA:-/data}
RATE=${BAG_RATE:-1.0}
mkdir -p "$OUT"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$HOME/haloball/install/setup.bash"
export RCUTILS_COLORIZED_OUTPUT=0

pids=()
stop_nodes() {
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 2
  for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done
  wait "${pids[@]}" 2>/dev/null
  pids=()
}
trap stop_nodes EXIT
# Both solvers are called libacados_ocp_solver_haloball.so: choose the right one
solver() { echo "$HOME/haloball/src/$1/scripts/c_generated_code:$LD_LIBRARY_PATH"; }
bin() { echo "$HOME/haloball/install/$1/lib/$1/$2"; }

closed_loop() { # robot curve gain lag seconds
  local out="$OUT/cl_$1_$2_$3_$4" topic=/global_path
  if [ "$1" = 25cm ]; then
    topic=/trajectory
    # weights of nmpc_acados/launch/nmpc.launch.py
    LD_LIBRARY_PATH=$(solver nmpc_acados) "$(bin nmpc_acados nmpc_acados_node)" --ros-args -p weight_x:=5.0 -p weight_y:=5.0 \
      -p weight_yaw:=0.015 -p weight_right_wheel_angular_vel:=0.025 \
      -p weight_left_wheel_angular_vel:=0.025 >"$out.log" 2>&1 &
  else
    # weights of mpc_controller/launch/mpc_controller.launch.py
    LD_LIBRARY_PATH=$(solver mpc_controller) "$(bin mpc_controller mpc_controller)" --ros-args -p weight_x:=5.0 -p weight_y:=5.0 \
      -p weight_yaw:=0.75 -p weight_linear_vel:=10.0 -p weight_angular_vel:=0.2 >"$out.log" 2>&1 &
  fi
  pids+=($!)
  if [ "$1" = 25cm ] && [ "$2" = fig8 ]; then
    "$(bin nmpc_acados trajectory_publisher_node)" >/dev/null 2>&1 &
  else # the 25 cm publisher has the curve hard-coded, so take the other one
    "$(bin mpc_controller trajectory_publisher_node)" --ros-args \
      -p trajectory_type:="$2" -r /global_path:=$topic >/dev/null 2>&1 &
  fi
  pids+=($!)
  python3 "$here/closed_loop.py" --robot "$1" --path-topic $topic --gain "$3" --lag "$4" \
    --seconds "$5" --out "$out.csv"
  stop_nodes
}

lio() { # run
  ros2 launch fast_lio mapping.launch.py rviz:=false >"$OUT/lio_$1.log" 2>&1 &
  pids+=($!)
  sleep 4
  python3 "$here/record_lio.py" --csv "$OUT/lio_$1.csv" --map "$OUT/lio_$1.npy" &
  local rec=$!
  sleep 2
  ros2 bag play -s mcap "$DATA/$1/bag.mcap" -r "$RATE" \
    --topics /livox/lidar /livox/imu >"$OUT/bag_$1.log" 2>&1
  wait $rec
  stop_nodes
}

echo "[demo] 1/3 closed loop of the MPC controllers in a kinematic simulator (own addition)"
robots="16cm 25cm"
[ -n "$SKIP_CLOSED_LOOP" ] && robots=""
for robot in $robots; do
  for curve in circle oval fig8; do
    seconds=130 # the 16 cm controller needs up to two minutes for one lap
    [ $robot = 25cm ] && seconds=45
    [ $robot = 25cm ] && [ $curve = fig8 ] && seconds=78
    closed_loop $robot $curve 1.0 0.0 $seconds
    closed_loop $robot $curve 0.9 0.2 $seconds
  done
done
if [ -s "$DATA/haloball_fig8/bag.mcap" ] && [ -s "$DATA/car_fig8/bag.mcap" ]; then
  echo "[demo] 2/3 FAST-LIO on the authors' figure-8 bags, rate $RATE"
  lio haloball_fig8
  lio car_fig8
else
  echo "[demo] 2/3 no bags in $DATA (see docker/fetch_data.sh): FAST-LIO skipped"
fi
echo "[demo] 3/3 evaluation"
python3 "$here/evaluate.py" --out "$OUT" --data "$DATA" --recordings "$HOME/recordings_25cm"
