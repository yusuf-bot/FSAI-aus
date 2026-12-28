# fsai_perception

Placeholder for the cone perception node.

## Interface Contract with Path Planning

`src/fsai_planning/planner_node.py` currently subscribes to `/ground_truth/cones` using **`eufs_msgs/msg/ConeArrayWithCovariance`**.

To plug in the trained cone detector with minimal changes, publish the same message format (or provide a small adapter node) with:

- **Cone arrays by colour:**
  - `blue_cones`
  - `yellow_cones`
  - `orange_cones`
  - `big_orange_cones`
  - `unknown_color_cones`
- **Coordinates:** each cone's `point.x` and `point.y` in **metres relative to the car** (`x` forward, `y` left; `base_footprint` frame).
- **Timestamp (`header.stamp`):** **must be the camera frame capture time**, *not* the time inference finishes. The planner interpolates the car's pose at `header.stamp` — using the latest pose instead puts cones significantly off whenever the car is turning.
- **Noise tolerance:** detections do not need to be 100% spotless. `ConeMap` in `src/fsai_planning/planner.py`:
  - ignores false detections until seen `CONFIRM = 3` times within `MERGE = 1.0 m`,
  - averages cone positions to cancel jitter,
  - picks each cone's colour by majority vote.
