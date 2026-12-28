# AUS Racing — FS-AI Autonomous Software

ROS 2 software repository for Formula Student AI (FS-AI) Dynamic Driving Task (DDT) development, targeting the IMechE ADS-DV platform.

> **Current status:** Path planning (Python) and control (C++) work end-to-end in the [EUFS Gazebo simulator](https://github.com/FSLART/eufs_sim) for all 4 events (`trackdrive`, `autocross`, `acceleration`, `skidpad`), driving through the finish and stopping ~10 m past it. Currently uses simulator ground-truth cones and car pose; real perception, state estimation, and CAN/VCU integration are next.

## Repository Structure

Follows a standard ROS 2 `colcon` workspace layout aligned with FS-AI DDT software layers:

```text
FSAI/
├── config/                         # Vehicle, controller, and CAN DBC configs
├── docker/
│   └── Dockerfile                  # ROS 2 Humble + Gazebo development image
├── docs/
│   ├── WORKPLAN.md                 # Task breakdown and roadmap notes
│   └── simulator_notes.md          # EUFS_Sim setup notes & known lessons
├── scripts/
│   ├── demo.sh                     # Host launcher for the 3D simulation demo
│   ├── ros2.sh                     # Starts/attaches to the ROS 2 container
│   └── run_demo.sh                 # Runs inside Docker (sim + controller + planner)
├── tracks/                         # 13 EUFS cone layout CSVs for offline testing
└── src/
    ├── fsai_perception/            # Cone detection & depth (integration spec in README)
    ├── fsai_planning/              # Python path planner + offline 2D sims & tests
    │   ├── planner.py              # Core logic (no ROS): ConeMap, missions, stopping
    │   ├── planner_node.py         # ROS 2 wrapper (/ground_truth/cones -> /planning/path)
    │   ├── centerline.py           # Delaunay midpoints + ordering + spline smoothing
    │   ├── racing_line.py          # Curvature-constrained racing line + speed profile
    │   ├── geometry.py             # Shared 2D geometry helpers
    │   ├── control.py              # Python copy of controller (for offline sims)
    │   ├── follow.py               # 2D kinematic bicycle simulator
    │   ├── sim2d.py               # Live 2D sim: lap 1 centreline, lap 2 racing line, FOV, steering/throttle
    │   ├── stress_test.py          # Faulty/noisy camera stress test (18 runs)
    │   └── test_missions.py        # All-event offline regression suite
    ├── fsai_control/               # C++ ROS 2 controller package
    │   ├── include/fsai_control/
    │   │   └── controller.hpp      # Pure Pursuit, SpeedPid, DelayCompensator (no ROS)
    │   ├── src/
    │   │   └── controller_node.cpp # ROS 2 wrapper (/planning/path -> /cmd)
    │   ├── test/
    │   │   └── test_controller.cpp # 6 GoogleTest unit tests
    │   ├── CMakeLists.txt
    │   └── package.xml
    └── fsai_vehicle_interface/     # ADS-DV SocketCAN / VCU interface (planned)
```

## Architecture & Data Flow

```text
/ground_truth/cones ─┐
                     ├──► fsai_planning/planner_node.py (20 Hz)
/ground_truth/state ─┘              │
                                    ▼ /planning/path (nav_msgs/Path, car-relative, z = target speed)
                          fsai_control/controller_node (C++, 20 Hz)
                                    │
                                    ▼ /cmd (ackermann_msgs/AckermannDriveStamped)
                              EUFS_Sim car
```

- **Car frame:** `x` forward, `y` left (`base_footprint`). Rear axle is at `x = -0.71 m` from CoG.
- **No data carried between runs** (FS-AI rule D6.3.2): the cone map lives in memory only.
- **Safety watchdog:** the C++ controller brakes automatically if no path arrives for `1.0 s`.
- **Delay compensation:** `DelayCompensator` predicts pose `0.2 s` ahead to account for actuator latency.

## Running Offline Tests (No ROS Required)

Requires Python 3 with `numpy`, `scipy`, and `matplotlib`. Run from `src/fsai_planning/`:

```bash
cd src/fsai_planning
python3 test_missions.py                              # All 4 events across tracks
python3 stress_test.py ../../tracks/small_track.csv   # 18 noisy-camera 3-lap runs
python3 follow.py ../../tracks/small_track.csv --racing
python3 sim2d.py ../../tracks/small_track.csv        # live 2D sim (add --no-window --video out.mp4 to record)
python3 racing_line.py ../../tracks/small_track.csv
python3 centerline.py ../../tracks/small_track.csv --lap1
```

## Building & Testing the C++ Controller (ROS 2 Humble)

```bash
colcon build --symlink-install --packages-select fsai_control
colcon test --packages-select fsai_control
colcon test-result --verbose
```

## Running in the EUFS 3D Simulator

Using the Docker setup (see `docker/Dockerfile` and `docs/simulator_notes.md`):

```bash
./scripts/demo.sh                        # trackdrive: 10 laps, then stop
./scripts/demo.sh trackdrive --laps 3    # shorter demo
./scripts/demo.sh acceleration           # 75 m straight
./scripts/demo.sh skidpad                # figure-of-eight
./scripts/demo.sh autocross comp_2021    # any track in tracks/
```

Add `--no-window` for headless text output.

## Next Steps

1. **Perception integration:** replace `/ground_truth/cones` with our detector node (see [src/fsai_perception/README.md](src/fsai_perception/README.md)).
2. **State estimation:** replace `/ground_truth/state` (required especially for skidpad, which currently uses odometry geometry).
3. **CAN / VCU interface:** implement ADS-DV SocketCAN bridge and E-brake handling in `src/fsai_vehicle_interface/`.
4. **Real car parameters:** replace EUFS values in `src/fsai_control/include/fsai_control/controller.hpp`, `src/fsai_planning/control.py`, and `src/fsai_planning/racing_line.py` with measured ADS-DV limits.
