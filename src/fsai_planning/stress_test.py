"""Drives 3 laps and stops, with a deliberately bad camera.

Usage:  python3 stress_test.py ../tracks/small_track.csv
"""
import sys

import numpy as np
from scipy.spatial import cKDTree

from centerline import load_track, visible
from control import DelayCompensator, SpeedPID, lookahead, pure_pursuit
from follow import Car
from geometry import rotation
from planner import REAR_AXLE, Planner

DT = 0.02
CAMERA_EVERY = 5        # time steps, so 10 pictures a second
CAR_HALF_WIDTH = 0.82   # m including the cone's own radius

#            name          missed  wrong colour  position error (m)  false cones per picture
SCENARIOS = [("perfect",        0.0,   0.00,   0.00,  0.0),
             ("misses 30%",     0.3,   0.00,   0.00,  0.0),
             ("wrong colour",   0.0,   0.10,   0.00,  0.0),
             ("shaky position", 0.0,   0.00,   0.15,  0.0),
             ("false cones",    0.0,   0.00,   0.00,  0.3),
             ("all of it",      0.2,   0.05,   0.10,  0.2)]


def camera(rng, cones, position, heading, missed, wrong, noise, false):
    """What a faulty camera reports from here: a list of (position in car frame, colour)."""
    found = []
    for colour, points in cones.items():
        for point in points[visible(points, position, heading)]:
            if rng.random() < missed:
                continue
            seen_as = colour
            if rng.random() < wrong:
                seen_as = "yellow" if colour == "blue" else "blue"
            local = (point - position) @ rotation(heading) + rng.normal(0, noise, 2)
            found.append((local, seen_as))

    for _ in range(rng.poisson(false)):     # cones that are not really there
        local = np.array([rng.uniform(2, 14), rng.uniform(-7, 7)])
        found.append((local, rng.choice(["blue", "yellow"])))
    return found


def drive_commands(path, speeds, car, pid, delay):
    """What the controller asks for: (steering angle, acceleration)."""
    if path is None:
        return 0.0, -3.0
    position, heading = delay.predict(REAR_AXLE, 0.0, car.speed)
    steer = pure_pursuit(position, heading, path, lookahead(car.speed))
    nearest = np.linalg.norm(path - REAR_AXLE, axis=1).argmin()
    target = speeds[nearest]
    accel = pid(target, car.speed, DT) if target >= 0.1 else -3.0
    return steer, accel


def advance(path, forward, turn):
    """Move a car-relative path to account for the car having moved."""
    return (path - REAR_AXLE - [forward, 0.0]) @ rotation(turn) + REAR_AXLE


def run(track, faults, seed=0, laps=3, mission="trackdrive", limit=400):
    """Drives until the car has finished and stopped. Returns (planner, closest, result)."""
    rng = np.random.default_rng(seed)
    cones, start, heading = load_track(track)
    tree = cKDTree(np.vstack(list(cones.values())))
    planner, pid, delay = Planner(mission, laps), SpeedPID(), DelayCompensator(DT)
    car = Car(start + rotation(heading) @ REAR_AXLE, heading, DT)
    path, speeds, closest = None, None, np.inf

    for step in range(int(limit / DT)):
        centre = car.position - rotation(car.heading) @ REAR_AXLE
        if step % CAMERA_EVERY == 0:
            seen = camera(rng, cones, centre, car.heading, *faults)
            planner.see(centre, car.heading, seen)
            path, speeds = planner.plan(centre, car.heading)

        steer, accel = drive_commands(path, speeds, car, pid, delay)
        before, moved = car.heading, car.speed * DT
        car.step(steer, accel)
        delay.sent(steer)
        if path is not None:
            # The path is fixed to where the car was when it was planned.
            path = advance(path, moved, car.heading - before)

        gap = tree.query(car.position)[0]
        closest = min(closest, gap)
        if gap > 8:
            return planner, closest, "left the track"
        if planner.finished_at is not None and car.speed < 0.05:
            return planner, closest, "ok"
    return planner, closest, "did not finish"


def main():
    track = sys.argv[1]
    print(f"{'camera fault':16}{'result':>16}{'laps':>6}{'closest cone':>14}")
    for name, *faults in SCENARIOS:
        for seed in range(3):
            planner, closest, result = run(track, faults, seed)
            note = "" if closest > CAR_HALF_WIDTH else "  (touched)"
            racing = "  racing line" if planner.race is not None else ""
            print(f"{name:16}{result:>16}{planner.laps:>6}{closest:>12.2f} m{note}{racing}",
                  flush=True)


if __name__ == "__main__":
    main()
