"""Centreline from blue (left) and yellow (right) cones.

Usage:
  python3 centerline.py ../tracks/small_track.csv           whole map known
  python3 centerline.py ../tracks/small_track.csv --lap1    only cones the camera sees
"""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import splev, splprep
from scipy.spatial import Delaunay, QhullError

from geometry import close_loop, distance_along, unit

MAX_EDGE = 10.0              # m; a longer blue-yellow link is cutting across the track
VIEW_RANGE = 15.0            # m; how far the camera spots cones
VIEW_ANGLE = np.radians(55)  # either side of straight ahead (about 110 degrees total)
STEP = 1.0                   # m the car moves before planning again


# ---------- cones ----------

def load_track(path):
    """Reads a track file. Returns (cones by colour, car start, car heading)."""
    cones = {"blue": [], "yellow": [], "orange": []}
    start, heading = np.zeros(2), 0.0
    with open(path) as f:
        for row in csv.DictReader(f):
            point = (float(row["x"]), float(row["y"]))
            tag = "orange" if row["tag"] == "big_orange" else row["tag"]
            if tag in cones:
                cones[tag].append(point)
            elif tag == "car_start":
                start = np.array(point)
                heading = float(row["direction"])

    cones = {colour: np.array(points).reshape(-1, 2) for colour, points in cones.items()}
    return cones, start, heading


def add_orange(blue, yellow, orange):
    """Orange cones have no side, so give each the colour of its nearest neighbour,
    starting with the ones closest to an already coloured cone."""
    sides = [list(blue), list(yellow)]
    left_over = list(orange)
    while left_over:
        # gaps[i][side] = distance from orange cone i to the closest cone on that side
        gaps = []
        for cone in left_over:
            gaps.append([min(np.linalg.norm(cone - other) for other in side)
                         for side in sides])
        cone_index, side = np.unravel_index(np.argmin(gaps), (len(left_over), 2))
        sides[side].append(left_over.pop(cone_index))
    return np.array(sides[0]), np.array(sides[1])


def add_orange_by_side(blue, yellow, orange, position, heading):
    """A quicker rule for cones near the car: orange on the left counts as blue,
    orange on the right as yellow."""
    forward = unit(heading)
    offsets = orange - position
    on_left = forward[0] * offsets[:, 1] - forward[1] * offsets[:, 0] > 0
    blue = np.vstack([blue, orange[on_left]])
    yellow = np.vstack([yellow, orange[~on_left]])
    return blue, yellow


# ---------- the three steps of building a centreline ----------

def find_midpoints(blue, yellow):
    """Step 1: join cones into triangles, keep the middle of each blue-yellow edge."""
    if len(blue) == 0 or len(yellow) == 0:
        return np.empty((0, 2))
    cones = np.vstack([blue, yellow])
    is_blue = np.arange(len(cones)) < len(blue)

    try:
        edges = set()
        for a, b, c in Delaunay(cones).simplices:
            edges.update(tuple(sorted(edge)) for edge in ((a, b), (b, c), (c, a)))
    except (QhullError, ValueError):  # too few cones to make a triangle
        edges = {(a, b)
                 for a in range(len(blue))
                 for b in range(len(blue), len(cones))}

    midpoints = []
    for a, b in sorted(edges):
        crosses_track = is_blue[a] != is_blue[b]
        if crosses_track and np.linalg.norm(cones[a] - cones[b]) < MAX_EDGE:
            midpoints.append((cones[a] + cones[b]) / 2)
    return np.array(midpoints).reshape(-1, 2)


def order_points(points, start, heading):
    """Step 2: walk from the car, always to the nearest point that is ahead."""
    remaining = list(points)
    position, direction = start, unit(heading)
    path = []
    while remaining:
        offsets = np.array(remaining) - position
        distances = np.linalg.norm(offsets, axis=1)
        ahead = ((offsets @ direction > 0)
                 & (distances > 0.1)
                 & (distances < MAX_EDGE))
        if not ahead.any():
            break
        nearest = np.where(ahead, distances, np.inf).argmin()
        next_point = remaining.pop(nearest)
        direction = (next_point - position) / distances[nearest]
        position = next_point
        path.append(next_point)
    return np.array(path).reshape(-1, 2)


def smooth(path, closed):
    """Step 3: fit a smooth curve through the ordered points."""
    if len(path) < 2:
        return path
    length = distance_along(path)[-1]
    if closed:
        path = close_loop(path)
    degree = min(3, len(path) - 1)
    spline, _ = splprep([path[:, 0], path[:, 1]], s=0.5, k=degree, per=int(closed))
    samples = max(50, int(length * 5))  # roughly one point every 20 cm
    return np.column_stack(splev(np.linspace(0, 1, samples), spline))


def is_loop(path):
    """A track is a loop if the path ends up back where it began."""
    return len(path) > 10 and np.linalg.norm(path[-1] - path[0]) < MAX_EDGE


# ---------- simple lap-1 demo (the real car logic is in planner.py) ----------

def visible(cones, position, heading):
    """Which cones the camera can see from here."""
    offsets = cones - position
    distances = np.linalg.norm(offsets, axis=1)
    cos_angle = (offsets @ unit(heading)) / np.maximum(distances, 1e-9)
    return (distances < VIEW_RANGE) & (cos_angle > np.cos(VIEW_ANGLE))


def plan_local(cones, seen, position, heading):
    """A short path using only nearby cones the car has seen."""
    near = {}
    for colour, points in cones.items():
        seen[colour] |= visible(points, position, heading)
        close = np.linalg.norm(points - position, axis=1) < VIEW_RANGE
        near[colour] = points[seen[colour] & close]

    blue, yellow = add_orange_by_side(near["blue"], near["yellow"], near["orange"],
                                      position, heading)
    ordered = order_points(find_midpoints(blue, yellow), position, heading)
    if len(ordered) == 0:
        return ordered
    return smooth(np.vstack([position, ordered]), closed=False)


def drive_lap1(cones, start, heading, animate):
    """Plan, move a little along the plan, repeat.
    Returns (points driven, how it ended, which cones were seen)."""
    seen = {colour: np.zeros(len(points), dtype=bool) for colour, points in cones.items()}
    position, driven, travelled = start, [start], 0.0

    while travelled < 3000:
        path = plan_local(cones, seen, position, heading)
        if len(path) < 2:
            return np.array(driven), "no more track ahead", seen

        along = np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))
        target = path[min(np.searchsorted(along, STEP) + 1, len(path) - 1)]
        move = target - position
        heading = np.arctan2(move[1], move[0])
        position = target
        travelled += np.linalg.norm(move)
        driven.append(position)

        if animate:
            draw_lap1_frame(cones, path, position, heading)

        if travelled > 30 and np.linalg.norm(position - start) < 2 * STEP:
            return np.array(driven), "completed the loop", seen
    return np.array(driven), "gave up after 3 km", seen


# ---------- pictures ----------

def draw_cones(cones, alpha=1.0):
    for colour, shade in (("blue", "blue"), ("yellow", "gold"), ("orange", "orange")):
        plt.scatter(*cones[colour].T, c=shade, alpha=alpha)


def draw_lap1_frame(cones, path, position, heading):
    everything = np.vstack(list(cones.values()))
    in_view = everything[visible(everything, position, heading)]
    plt.cla()
    draw_cones(cones, alpha=0.15)
    plt.scatter(*in_view.T, c="black", s=20, label="in view")
    plt.plot(*path.T, "r", label="planned now")
    plt.plot(*position, "ks", label="car")
    plt.axis("equal")
    plt.legend(loc="upper right")
    plt.pause(0.03)


def save_picture(name, show, legend="best"):
    """Finishes the current plot, saves it and, if wanted, shows the window."""
    plt.axis("equal")
    plt.legend(loc=legend)
    plt.savefig(name, dpi=110)
    print(f"saved {name}")
    if show:
        plt.show()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("track")
    parser.add_argument("--lap1", action="store_true", help="only use visible cones")
    parser.add_argument("--no-window", action="store_true", help="just save the picture")
    args = parser.parse_args()

    cones, start, heading = load_track(args.track)
    if args.no_window:
        plt.switch_backend("Agg")
    plt.figure(figsize=(10, 8))

    if args.lap1:
        line, result, _ = drive_lap1(cones, start, heading, animate=not args.no_window)
        print(f"lap 1: {result} after {distance_along(line)[-1]:.0f} m")
        label = "path driven"
    else:
        blue, yellow = add_orange(cones["blue"], cones["yellow"], cones["orange"])
        ordered = order_points(find_midpoints(blue, yellow), start, heading)
        closed = is_loop(ordered)
        line = smooth(ordered, closed)
        print(f"{'loop' if closed else 'open track'}: {len(ordered)} midpoints in path")
        label = "centreline"

    plt.cla()
    draw_cones(cones)
    plt.plot(*line.T, "r", label=label)
    plt.plot(*start, "ks", label="car start")
    suffix = "_lap1" if args.lap1 else ""
    save_picture(f"{Path(args.track).stem}{suffix}.png", show=not args.no_window)


if __name__ == "__main__":
    main()
