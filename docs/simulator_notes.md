# Simulator & Integration Notes

## EUFS_Sim Setup

The local simulation environment uses the FSLART fork of `eufs_sim` (base commit `e936f92`) and `eufs_msgs`. It is intentionally not vendored into this repo to keep the repository lightweight.

When running with `eufs_sim`, `scripts/run_demo.sh` passes `launch_group:=no_perception` to turn off camera/LiDAR rendering so the simulator runs fast on CPU-only laptops.

## Lessons Already Learned (Do Not Undo)

1. **Steering delay:** EUFS acts on commands `0.2 s` late and turns wheels at `1.04 rad/s`. `DelayCompensator` predicts pose ahead before calling Pure Pursuit so the car doesn't weave.
2. **Timestamp cone detections:** Always place cones using the pose at the message's `header.stamp`, not the latest pose. Placing them at the latest pose caused 18% of cones to be >0.5 m off and created phantom tracks.
3. **Car turning limit:** Minimum turning radius is `2.76 m` (wheelbase `1.58 m`, max steer `0.52 rad`). `racing_line` penalises turns tighter than `3.0 m`; `swing_wide` widens lap-1 turns tighter than `2.2 m`.
4. **Track width thresholds:** `MAX_EDGE = 10.0 m` and `MAX_GAP = 9.5 m`. Tighter limits lose the path on wider tracks.
5. **Controller sync:** `src/fsai_planning/control.py` and `src/fsai_control/include/fsai_control/controller.hpp` are mirrored copies. Change both together.
