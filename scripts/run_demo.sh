#!/usr/bin/env bash
# Runs inside the ROS 2 container. Use ~/fsai/demo.sh from your own terminal.
#   run_demo.sh <gazebo window: true|false> <mission> <track> <laps, 0 = normal>
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
source /usr/share/gazebo/setup.sh
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
GUI=${1:-true}
MISSION=${2:-trackdrive}
TRACK=${3:-small_track}
LAPS=${4:-0}

pids=()
cleanup() {
  trap - EXIT INT TERM
  echo; echo "Stopping..."
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 4
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
}
trap cleanup EXIT
trap 'exit 0' INT TERM

echo "Starting the simulator: $MISSION on $TRACK (about a minute)..."
setsid ros2 launch eufs_launcher simulation.launch.py track:="$TRACK" \
  gazebo_gui:="$GUI" rviz:=false show_rqt_gui:=false launch_group:=no_perception \
  > /ws/.home/sim.log 2>&1 &
pids+=($!)

# --no-daemon: ask the simulator directly. ROS's background helper can stop answering
# after an earlier run, and then this script would wait for a simulator that is already up.
simulator_ready() {
  ros2 topic list --no-daemon --spin-time 3 2>/dev/null | grep -q /ground_truth/cones
}
for _ in $(seq 60); do
  simulator_ready && break
  sleep 3
done
if ! simulator_ready; then
  echo "The simulator did not start. See ~/fsai/ws/.home/sim.log"
  exit 1
fi

echo "Starting the controller (C++) and planner (Python). Ctrl+C to stop."
setsid ros2 run fsai_control controller_node --ros-args -p use_sim_time:=true &
pids+=($!)
setsid python3 /planning/planner_node.py --ros-args -p use_sim_time:=true -p mission:="$MISSION" -p laps:="$LAPS" &
pids+=($!)
wait "${pids[-1]}"
