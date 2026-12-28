#!/usr/bin/env bash
# Opens a ROS 2 Humble shell. Run it again in another terminal to join the same container.
#   ros2.sh              interactive shell
#   ros2.sh <command>    run one command
set -euo pipefail

NAME=fsai-ros2
ROOT="$HOME/fsai"

if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  # Let the container open GUI windows (rviz2, rqt_graph, Gazebo).
  command -v xhost >/dev/null && xhost "+si:localuser:$USER" >/dev/null || true
  gpu=()
  [[ -d /dev/dri ]] && gpu=(--device /dev/dri)
  for g in $(stat -c %g /dev/dri/* 2>/dev/null | sort -u); do gpu+=(--group-add "$g"); done
  docker run -d --name "$NAME" --net=host --ipc=host \
    --user "$(id -u):$(id -g)" "${gpu[@]}" \
    -e HOME=/ws/.home -e EUFS_MASTER=/ws -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro \
    -e GAZEBO_MODEL_DATABASE_URI= \
    -v "$ROOT/ws:/ws" -v "$ROOT/tracks:/tracks:ro" -v "$ROOT/planning:/planning" \
    -w /ws fsai/ros2:humble sleep infinity >/dev/null
fi

flags=(-i)
[[ -t 0 ]] && flags+=(-t)
if (( $# )); then
  exec docker exec "${flags[@]}" "$NAME" bash -ic "$*"
else
  exec docker exec "${flags[@]}" "$NAME" bash
fi
