#!/usr/bin/env bash
# Watch the car drive itself. Ctrl+C to stop.
#
#   ~/fsai/demo.sh                          trackdrive: 10 laps, then stops
#   ~/fsai/demo.sh trackdrive --laps 3      shorter version
#   ~/fsai/demo.sh acceleration             75 m sprint
#   ~/fsai/demo.sh skidpad                  figure of eight
#   ~/fsai/demo.sh autocross comp_2021      one lap of another track
#
# Add --no-window for text output only.
set -euo pipefail
gui=true mission=trackdrive track="" laps=0
while (( $# )); do
  case $1 in
    --no-window) gui=false ;;
    --laps) laps=${2:?--laps needs a number}; shift ;;
    trackdrive|autocross|acceleration|skidpad) mission=$1 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) track=$1 ;;
  esac
  shift
done
if [[ -z $track ]]; then
  case $mission in
    acceleration|skidpad) track=$mission ;;
    *) track=small_track ;;
  esac
fi
if [[ ! -f $HOME/fsai/tracks/$track.csv ]]; then
  echo "No track called '$track'. Choose from:"
  ls "$HOME/fsai/tracks" | sed 's/\.csv$//'
  exit 1
fi
command -v xhost >/dev/null && xhost "+si:localuser:$USER" >/dev/null || true
exec "$HOME/fsai/ros2.sh" "bash /planning/run_demo.sh $gui $mission $track $laps"
