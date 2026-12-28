"""Lap 1: drive on visible cones and map them. Lap 2 onwards: follow a racing line.

Usage:  python3 racing_line.py ../tracks/small_track.csv
"""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial import cKDTree

from centerline import (add_orange, draw_cones, drive_lap1, find_midpoints,
                        is_loop, load_track, order_points, save_picture, smooth)
from geometry import close_loop, distance_along, points_at

MARGIN = 1.2       # m to keep between the car's centre and any cone (half car width + spare)
MIN_RADIUS = 3.0   # m; the car cannot turn tighter than 2.76 m
SWING_BELOW = 2.2  # m; on lap 1, widen turns tighter than this radius
MAX_SWING = 0.5    # m; furthest lap 1 may stray from the middle
SPACING = 1.5      # m between points we are allowed to move

# Rough limits, only used to compare lap times. Replace with real ADS-DV values.
TOP_SPEED = 15.0   # m/s
CORNER_G = 4.0     # m/s^2 sideways
ACCEL = 3.0        # m/s^2
BRAKE = 5.0        # m/s^2


def resample(line):
    """Evenly spaced points around a closed line."""
    closed = close_loop(line)
    along = distance_along(closed)
    count = int(along[-1] / SPACING)
    return points_at(closed, along, np.linspace(0, along[-1], count, endpoint=False))


def curvature(line):
    """1 / turning radius at each point of a closed line."""
    # Fit a circle through each point and its two neighbours.
    a = np.roll(line, 1, axis=0)
    b = line
    c = np.roll(line, -1, axis=0)
    ab, bc, ca = b - a, c - b, a - c
    area2 = np.abs(ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0])
    sides = (np.linalg.norm(ab, axis=1)
             * np.linalg.norm(bc, axis=1)
             * np.linalg.norm(ca, axis=1))
    return 2 * area2 / np.maximum(sides, 1e-9)


def straighten(points, normal, room, bend, checked, rounds, solver_steps):
    """Slides each point sideways (along `normal`, by at most `room`) so the line bends as
    little as possible. Turns tighter than the car can make are penalised harder each
    round until the line swings wide.

    bend     matrix that measures how much the line bends at each place
    checked  which points of the line each row of `bend` belongs to
    """
    A = np.vstack([bend * normal[:, 0], bend * normal[:, 1]])
    b = -np.r_[bend @ points[:, 0], bend @ points[:, 1]]
    weight = np.ones(len(bend))

    for _ in range(rounds):
        w = np.r_[weight, weight]            # once for x, once for y
        solution = lsq_linear(A * w[:, None], b * w,
                              bounds=(-room, room), max_iter=solver_steps)
        line = points + solution.x[:, None] * normal
        too_tight = np.maximum(curvature(line)[checked] * MIN_RADIUS - 1, 0)
        if not too_tight.any():
            break
        weight *= 1 + np.minimum(too_tight, 1)
    return line


def racing_line(centre, cones):
    """The fastest-looking line round a whole lap, staying between the cones."""
    tangent = np.roll(centre, -1, axis=0) - np.roll(centre, 1, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])

    # How far each point can move before getting within MARGIN of a cone.
    half_width = cKDTree(cones).query(centre)[0]
    room = np.maximum(half_width - MARGIN, 0.01)

    # "Bend" at point i is p[i-1] - 2p[i] + p[i+1]. The line is a loop, so it wraps round.
    eye = np.eye(len(centre))
    bend = np.roll(eye, -1, axis=1) - 2 * eye + np.roll(eye, 1, axis=1)

    return straighten(centre, normal, room, bend,
                      checked=slice(None), rounds=5, solver_steps=30)


def swing_wide(path, cones, margin=1.0, spacing=1.0):
    """For the short path ahead of the car: if a turn is tighter than the car can manage,
    bend the path outwards. Paths with no such turn are returned unchanged."""
    along = distance_along(path)
    if along[-1] < 4 * spacing:
        return path
    points = points_at(path, along, np.arange(0, along[-1], spacing))
    # Only step in for turns well beyond the car's limit; cutting it fine is not worth it.
    ends_removed = slice(1, -1)
    if not (curvature(points)[ends_removed] * SWING_BELOW > 1).any():
        return path

    tangent = np.gradient(points, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    # Capped, because between two cones the nearest one can be far outside the track.
    room = np.clip(cKDTree(cones).query(points)[0] - margin, 0.01, MAX_SWING)
    room[:2] = 0.01                       # the car is already here

    eye = np.eye(len(points))
    bend = eye[:-2] - 2 * eye[1:-1] + eye[2:]

    line = straighten(points, normal, room, bend,
                      checked=ends_removed, rounds=4, solver_steps=20)
    along = distance_along(line)
    return points_at(line, along, np.arange(0, along[-1], 0.2))


def step_lengths(line):
    """Distance from each point of a closed line to the next one."""
    return np.linalg.norm(np.roll(line, -1, axis=0) - line, axis=1)


def speed_profile(line):
    """Target speed at each point: slow enough for corners, limited accelerating and braking."""
    cornering = np.sqrt(CORNER_G / np.maximum(curvature(line), 1e-6))
    speed = np.minimum(TOP_SPEED, cornering)
    step = step_lengths(line)
    n = len(line)

    # Accelerating: go twice round, as it's a loop.
    for i in range(2 * n):
        here, ahead = i % n, (i + 1) % n
        reachable = np.sqrt(speed[here] ** 2 + 2 * ACCEL * step[here])
        speed[ahead] = min(speed[ahead], reachable)

    # Braking: the same thing worked backwards.
    for i in range(2 * n, 0, -1):
        here, behind = i % n, (i - 1) % n
        allowed = np.sqrt(speed[here] ** 2 + 2 * BRAKE * step[behind])
        speed[behind] = min(speed[behind], allowed)
    return speed


def lap_time(line):
    """Estimated seconds for one lap at those speeds."""
    speed = speed_profile(line)
    average = (speed + np.roll(speed, -1)) / 2
    return np.sum(step_lengths(line) / average)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("track")
    parser.add_argument("--no-window", action="store_true", help="just save the picture")
    args = parser.parse_args()
    if args.no_window:
        plt.switch_backend("Agg")
    plt.figure(figsize=(10, 8))

    cones, start, heading = load_track(args.track)
    _, result, seen = drive_lap1(cones, start, heading, animate=not args.no_window)
    print(f"lap 1: {result}")
    if result != "completed the loop":
        raise SystemExit("No full loop, so there is no second lap to plan.")

    # Lap 2: use only what was seen on lap 1.
    mapped = {colour: cones[colour][seen[colour]] for colour in cones}
    mapped_count = sum(map(len, mapped.values()))
    total_count = sum(map(len, cones.values()))
    print(f"mapped {mapped_count} of {total_count} cones")

    blue, yellow = add_orange(mapped["blue"], mapped["yellow"], mapped["orange"])
    ordered = order_points(find_midpoints(blue, yellow), start, heading)
    if not is_loop(ordered):
        raise SystemExit("The mapped centreline does not close into a loop.")
    centre = resample(smooth(ordered, closed=True))
    all_cones = np.vstack([blue, yellow])
    race = racing_line(centre, all_cones)

    centre_time, race_time = lap_time(centre), lap_time(race)
    closest = cKDTree(all_cones).query(race)[0].min()
    print(f"estimated lap: centreline {centre_time:.1f} s, racing line {race_time:.1f} s")
    print(f"closest the racing line gets to a cone: {closest:.2f} m")

    plt.cla()
    draw_cones(cones)
    plt.plot(*close_loop(centre).T, "gray", ls="--", label=f"centreline ({centre_time:.1f} s)")
    plt.plot(*close_loop(race).T, "r", label=f"racing line ({race_time:.1f} s)")
    save_picture(f"{Path(args.track).stem}_racing.png",
                 show=not args.no_window, legend="center")


if __name__ == "__main__":
    main()
