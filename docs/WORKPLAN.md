# Path planning work plan

From "FS-AI 2027 Autonomous Software Development Roadmap" (task numbers are theirs).

## Your tasks, in order

| # | Task | Needs ROS? | Done when |
|---|------|-----------|-----------|
| 4 | Centreline from blue/yellow cones: Delaunay triangulation, then spline smoothing | No | Works on every CSV in `tracks/`, including hairpins and with some cones deleted |
| 5 | Pure Pursuit in C++, then Stanley | No | Steers toward the centreline with a steering limit applied |
| 6 | 2D kinematic bicycle model (dt = 0.01 s) in Python + matplotlib | No | Car completes the tracks; cross-track error and corner cutting are plotted |
| 10 | Wrap the controller in a ROS 2 node | Yes | Publishes `AckermannDriveStamped` on `/cmd` |
| 16 | Drive it in EUFS_Sim | Yes | Completes a lap of `small_track` |

Tasks 3 (PID) and 5 are controls work in the roadmap too; check with the team who owns them.

## Step 1 for Task 4

1. Load `tracks/small_track.csv` (columns `tag,x,y,...`; use `blue` and `yellow`).
2. Run `scipy.spatial.Delaunay` on all cone positions.
3. Keep only edges joining a blue cone to a yellow cone. Their midpoints lie on the centreline.
4. Order the midpoints starting from the car, always taking the nearest unvisited one ahead.
5. Smooth with `scipy.interpolate.splprep` / `splev`.
6. Plot cones and path.

The path may only use cones seen during the current run (rules D6.3.2, D8.2.4).

## What to read in each repo

| Repo | Where | Use it for | Caveat |
|------|-------|-----------|--------|
| f1tenth_planning | `ref/f1tenth_planning/f1tenth_planning/control/` | `pure_pursuit/`, `stanley/`, later `lqr/`, `*_mpc/` | Python, wheelbase 0.33 m (1/10 scale car); use the ADS-DV value |
| f1tenth_lab5_template | `ref/f1tenth_lab5_template/pure_pursuit/` | C++ ROS 2 node skeleton | Only TODOs, no solution |
| eufs_sim | `ws/src/eufs_sim` | Simulator. Car listens on `/cmd` | README says Galactic; default branch is `humble-devel` |
| eufs_msgs | `ws/src/eufs_msgs` | Cone and car state message types | |
| FS-AI_API | `ref/FS-AI_API` | CAN interface to the real car (Task 13, not path planning) | 2021 code; check against the current DBC |

F1TENTH plans from LiDAR and saved maps. FS-AI is camera cones with no map from earlier runs,
so reuse the controllers, not the planning pipeline.

## Run it

    ~/fsai/demo.sh                          # trackdrive: 10 laps, then stops
    ~/fsai/demo.sh trackdrive --laps 3      # shorter version
    ~/fsai/demo.sh acceleration             # 75 m sprint
    ~/fsai/demo.sh skidpad                  # figure of eight
    ~/fsai/demo.sh autocross comp_2021      # one lap of another track

Add `--no-window` for text only. Ctrl+C stops it. Simulator log: `ws/.home/sim.log`.

Every event drives through the finish, then stops about 10 m past it.

Without ROS (from `planning/`):

    python3 follow.py ../tracks/small_track.csv --racing    # animated controller test
    python3 stress_test.py ../tracks/small_track.csv        # bad camera data
    python3 test_missions.py                                # every event and track

## Code

| File | What it does |
|------|--------------|
| `planning/centerline.py` | Centreline from cones |
| `planning/geometry.py` | Small shared maths used by the others |
| `planning/racing_line.py` | Racing line, limited to the car's turning radius |
| `planning/planner.py` | Cone map, noise handling, the four events, stopping |
| `planning/planner_node.py` | ROS 2 wrapper, publishes `/planning/path` |
| `ws/src/fsai_control/` | C++ Pure Pursuit + PID with delay compensation |
| `planning/control.py` | Same controller in Python, for the simulations |

Change controller settings in both `control.py` and `controller.hpp`.

## After editing C++

    ~/fsai/ros2.sh
    cd /ws && colcon build --symlink-install --packages-select fsai_control
    colcon test --packages-select fsai_control && colcon test-result --verbose

## Assumptions to check against the 2027 rules

Set at the top of `planning/planner.py`:

- Acceleration finish is 78 m from where the car starts (3 m to the start line + 75 m).
- Skidpad is driven from known geometry: crossing 14.4 m ahead, circle radius 9.125 m,
  right circle twice, then left twice. It does not use cones to correct position.
- Trackdrive is 10 laps.
