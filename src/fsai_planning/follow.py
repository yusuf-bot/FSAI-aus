"""A simulated car follows the planned line: Pure Pursuit steering + PID speed.

Usage:
  python3 follow.py ../tracks/small_track.csv             follow the centreline
  python3 follow.py ../tracks/small_track.csv --racing    follow the racing line
"""
import argparse
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

from centerline import (add_orange, draw_cones, find_midpoints, is_loop,
                        load_track, order_points, save_picture, smooth)
from control import (DELAY, WHEELBASE, DelayCompensator, SpeedPID, lookahead,
                     pure_pursuit, turn_wheels)
from geometry import close_loop, distance_along, points_at, unit
from racing_line import racing_line, resample, speed_profile

DT = 0.01     # s
FINE = 0.2    # m between points on the path the controller follows


def densify(line, speeds):
    """Fill in the gaps so the controller gets a smooth path."""
    closed = close_loop(line)
    along = distance_along(closed)
    wanted = np.arange(0, along[-1], FINE)
    points = points_at(closed, along, wanted)
    point_speeds = np.interp(wanted, along, np.r_[speeds, speeds[:1]])
    return points, point_speeds


class Car:
    """Kinematic bicycle model, with the same command delay and steering speed as EUFS."""

    def __init__(self, position, heading, dt):
        self.position = np.array(position, dtype=float)
        self.heading = heading
        self.speed = 0.0
        self.steer = 0.0
        self.dt = dt
        self.queue = deque([(0.0, 0.0)] * round(DELAY / dt))    # commands on their way

    def step(self, steer, accel):
        self.queue.append((steer, accel))
        wanted, accel = self.queue.popleft()
        self.steer = turn_wheels(self.steer, wanted, self.dt)
        self.position += self.speed * unit(self.heading) * self.dt
        self.heading += self.speed / WHEELBASE * np.tan(self.steer) * self.dt
        self.speed = max(0.0, self.speed + accel * self.dt)


def simulate(line, speeds, heading, animate=None):
    """One lap. Returns (points driven, distance off the line, seconds, finished?)."""
    line, speeds = densify(line, speeds)
    car = Car(line[0], heading, DT)
    pid, delay = SpeedPID(), DelayCompensator(DT)
    tree = cKDTree(line)
    n = len(line)
    driven, errors = [car.position.copy()], []
    index, progress, time = 0, 0, 0.0

    while progress < n and time < 600:
        # The part of the loop just around the car, so the path never "wraps" wrongly.
        ahead = line[(index + np.arange(-10, 60)) % n]
        position, heading = delay.predict(car.position, car.heading, car.speed)
        steer = pure_pursuit(position, heading, ahead, lookahead(car.speed))
        target_speed = speeds[(index + 5) % n]
        car.step(steer, pid(target_speed, car.speed, DT))
        delay.sent(steer)
        time += DT

        nearby = (index + np.arange(-10, 25)) % n
        gaps = np.linalg.norm(line[nearby] - car.position, axis=1)
        new_index = int(nearby[gaps.argmin()])
        # Points moved since last time, allowing for going past the end of the loop.
        moved = (new_index - index + n // 2) % n - n // 2
        index, progress = new_index, progress + moved

        driven.append(car.position.copy())
        errors.append(tree.query(car.position)[0])
        if errors[-1] > 5:     # left the track
            break
        if animate and len(driven) % 10 == 0:
            animate(car.position, car.speed)

    finished = progress >= n
    return np.array(driven), np.array(errors), time, finished


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("track")
    parser.add_argument("--racing", action="store_true", help="follow the racing line")
    parser.add_argument("--no-window", action="store_true", help="just save the picture")
    args = parser.parse_args()
    if args.no_window:
        plt.switch_backend("Agg")

    cones, start, heading = load_track(args.track)
    blue, yellow = add_orange(cones["blue"], cones["yellow"], cones["orange"])
    ordered = order_points(find_midpoints(blue, yellow), start, heading)
    if not is_loop(ordered):
        raise SystemExit("follow.py only handles closed loops so far.")
    line = resample(smooth(ordered, closed=True))
    all_cones = np.vstack([blue, yellow])
    if args.racing:
        line = racing_line(line, all_cones)
    speeds = speed_profile(line)
    first = line[1] - line[0]
    heading = np.arctan2(first[1], first[0])

    plt.figure(figsize=(10, 8))

    def animate(position, speed):
        plt.cla()
        draw_cones(cones)
        plt.plot(*line.T, "gray", ls="--")
        plt.plot(*position, "ks", ms=9)
        plt.title(f"{speed:.1f} m/s")
        plt.axis("equal")
        plt.pause(0.001)

    driven, errors, time, finished = simulate(
        line, speeds, heading, None if args.no_window else animate)
    closest = cKDTree(all_cones).query(driven)[0].min()
    print(f"{'finished the lap' if finished else 'did NOT finish'} in {time:.1f} s")
    print(f"off the planned line: {errors.mean():.2f} m average, {errors.max():.2f} m worst")
    print(f"closest to a cone: {closest:.2f} m")

    plt.cla()
    draw_cones(cones)
    plt.plot(*line.T, "gray", ls="--", label="planned")
    plt.plot(*driven.T, "r", label=f"driven ({time:.1f} s)")
    suffix = "_racing" if args.racing else ""
    save_picture(f"{Path(args.track).stem}_follow{suffix}.png", show=not args.no_window)


if __name__ == "__main__":
    main()
