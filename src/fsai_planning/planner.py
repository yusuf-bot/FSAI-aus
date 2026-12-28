"""The planner, with no ROS in it so it can be tested on its own.

Missions:
  trackdrive    10 laps: lap 1 down the middle of the cones, then a racing line
  autocross     1 lap down the middle of the cones
  acceleration  75 m straight
  skidpad       figure of eight: right circle twice, left circle twice
Every mission drives through the finish and then comes to a stop just past it.

It copes with a camera that makes mistakes:
  * a cone only counts after being seen several times   (ignores false detections)
  * each cone takes the colour it was given most often  (ignores wrong colours)
  * if one side of the track is missing, it is guessed from the other side
"""
from typing import NamedTuple, Optional

import numpy as np
from scipy.spatial import cKDTree

from centerline import (add_orange, add_orange_by_side, find_midpoints, is_loop,
                        order_points, smooth)
from follow import densify
from geometry import rotation
from racing_line import racing_line, resample, speed_profile, swing_wide


class Mission(NamedTuple):
    laps: Optional[int]    # None for events that are not counted in laps
    speed: float           # m/s on the centreline
    stop_after: float      # m past the finish to come to rest


MISSIONS = {
    "trackdrive":   Mission(laps=10,   speed=3.0,  stop_after=8.0),
    "autocross":    Mission(laps=1,    speed=3.0,  stop_after=8.0),
    "acceleration": Mission(laps=None, speed=10.0, stop_after=12.0),
    "skidpad":      Mission(laps=None, speed=5.0,  stop_after=10.0),
}

REAR_AXLE = np.array([-0.71, 0.0])  # relative to the car's centre of gravity
VIEW_RANGE = 15.0          # m of remembered cones used for planning
MERGE = 1.0                # m; detections closer than this are the same cone
CONFIRM = 3                # times a cone must be seen before it is trusted
TRACK_WIDTH = 3.5          # m; used until both sides have been seen
MAX_GAP = 9.5              # m; a cone with no opposite colour this close needs a partner
COLOURS = ("blue", "yellow", "orange")
STOP_DECEL = 3.0           # m/s^2 used to slow down after the finish
ACCELERATION_FINISH = 78.0  # m from where the car starts: 3 m to the start line, then 75 m
SKIDPAD_ENTRY = 14.4       # m from where the car starts to the crossing
SKIDPAD_RADIUS = 9.125     # m, middle of the circular track (from the rules' layout)


class ConeMap:
    """Cones seen during this run. Held in memory only (rule D6.3.2).

    Each cone is one row in three arrays: where it is, how often each colour was
    reported for it, and how many times it has been seen.
    """

    def __init__(self):
        self.position = np.empty((0, 2))
        self.votes = np.empty((0, len(COLOURS)))
        self.hits = np.empty(0)

    def add(self, point, colour):
        """One detection, in world coordinates. `colour` may be "unknown"."""
        vote = np.array([colour == c for c in COLOURS], dtype=float)
        i = self._find(point)
        if i is None:
            self.position = np.vstack([self.position, point])
            self.votes = np.vstack([self.votes, vote])
            self.hits = np.append(self.hits, 1)
            return
        self.hits[i] += 1
        # Running average, so position noise cancels out.
        self.position[i] += (point - self.position[i]) / min(self.hits[i], 10)
        self.votes[i] += vote

    def _find(self, point):
        """Index of the known cone this detection belongs to, or None if it is new."""
        if len(self.hits) == 0:
            return None
        gaps = np.linalg.norm(self.position - point, axis=1)
        nearest = int(gaps.argmin())
        return nearest if gaps[nearest] < MERGE else None

    def confirmed(self):
        """{colour: positions} for cones we trust."""
        trusted = (self.hits >= CONFIRM) & (self.votes.sum(axis=1) > 0)
        colour = self.votes.argmax(axis=1)
        return {name: self.position[trusted & (colour == i)]
                for i, name in enumerate(COLOURS)}


def track_width(blue, yellow):
    """Typical distance across the track, from the cones in view."""
    if len(blue) and len(yellow):
        gaps = cKDTree(yellow).query(blue)[0]
        across = gaps[gaps < MAX_GAP]
        if len(across):
            return float(np.median(across))
    return TRACK_WIDTH


def guess_partners(side, other, width, turn):
    """For each cone on `side` with nothing opposite it, guess where the opposite cone is.
    `turn` is +1 if the other side is to the right, -1 if it is to the left."""
    guesses = []
    if len(side) >= 2:       # two cones are needed to know which way the edge runs
        for cone in side:
            if len(other) and np.linalg.norm(other - cone, axis=1).min() < MAX_GAP:
                continue
            gaps = np.linalg.norm(side - cone, axis=1)
            neighbour = side[np.argsort(gaps)[1]]     # [0] is the cone itself
            along = neighbour - cone
            along /= max(np.linalg.norm(along), 1e-6)
            if along[0] < 0:               # point it the way the car is facing
                along = -along
            right = np.array([along[1], -along[0]])
            guesses.append(cone + turn * width * right)
    return np.array(guesses).reshape(-1, 2)


def fill_missing(blue, yellow):
    """Where only one side of the track is visible, guess the other side."""
    width = track_width(blue, yellow)
    guessed_yellow = guess_partners(blue, yellow, width, turn=1.0)   # yellow is right of blue
    guessed_blue = guess_partners(yellow, blue, width, turn=-1.0)
    return np.vstack([blue, guessed_blue]), np.vstack([yellow, guessed_yellow])


def skidpad_path():
    """The whole skidpad route, relative to the start (x forward, y left).
    Returns (points, index where the last circle ends)."""
    entry = np.arange(0, SKIDPAD_ENTRY, 0.2)
    angle = np.arange(0, 4 * np.pi, 0.2 / SKIDPAD_RADIUS)     # two full turns
    across = SKIDPAD_ENTRY + SKIDPAD_RADIUS * np.sin(angle)
    side = SKIDPAD_RADIUS * (1 - np.cos(angle))
    leave = SKIDPAD_ENTRY + np.arange(0, 25, 0.2)

    points = np.vstack([
        np.column_stack([entry, 0 * entry]),
        np.column_stack([across, -side]),      # right circle
        np.column_stack([across, side]),       # left circle
        np.column_stack([leave, 0 * leave]),
    ])
    end_of_circles = len(entry) + 2 * len(angle)
    return points, end_of_circles


def indices_around(route, index, behind, ahead, loop):
    """The route indices from `behind` before `index` to `ahead` after it."""
    around = index + np.arange(-behind, ahead)
    if loop:
        return around % len(route)
    return np.clip(around, 0, len(route) - 1)


def advance_index(route, index, position, loop):
    """Where on the route the car is now. Only searches near where it was, because a
    route can cross itself."""
    nearby = indices_around(route, index, 15, 40, loop)
    gaps = np.linalg.norm(route[nearby] - position, axis=1)
    return int(nearby[gaps.argmin()])


class Planner:
    def __init__(self, mission="trackdrive", laps=None, lap_speed=None, max_speed=None,
                 use_racing_line=True):
        defaults = MISSIONS[mission]
        self.mission = mission
        self.target_laps = laps or defaults.laps
        self.lap_speed = lap_speed or defaults.speed
        self.stop_after = defaults.stop_after
        self.max_speed = max_speed
        self.use_racing_line = use_racing_line and mission == "trackdrive"
        self.map = ConeMap()

        # Progress
        self.start = None            # where the car began
        self.start_heading = 0.0
        self.last = None             # position last time, to measure distance driven
        self.travelled = 0.0         # m
        self.laps = 0
        self.lap_mark = 0.0          # distance driven when the last lap ended
        self.finished_at = None      # distance driven at the finish
        self.messages = []           # things worth telling the user

        # Fixed routes being followed
        self.race = None             # racing line, once built
        self.race_speeds = None
        self.fixed = None            # skidpad route
        self.fixed_finish = 0
        self.index = 0               # where we are on race or fixed

    @property
    def past_finish(self):
        if self.finished_at is None:
            return None
        return self.travelled - self.finished_at

    # ---------- the two things the outside world calls ----------

    def see(self, position, heading, detections):
        """`detections` is a list of ((x forward, y left), colour) relative to the car."""
        rotate = rotation(heading)
        for local, colour in detections:
            self.map.add(position + rotate @ np.asarray(local), colour)

    def plan(self, position, heading):
        """Returns (path, speeds) relative to the car, or (None, None)."""
        if self.start is None:
            self._begin(position, heading)
        self._track_progress(position)

        if self.mission == "skidpad":
            path, speeds = self._follow_skidpad(position, heading)
        elif self.race is not None:
            path, speeds = self._follow_racing_line(position, heading)
        else:
            path, speeds = self._follow_visible_cones(position, heading)

        if path is not None and self.finished_at is not None:
            speeds = np.minimum(speeds, self._stopping_speed())
        return path, speeds

    # ---------- progress, laps and stopping ----------

    def _begin(self, position, heading):
        self.start = position.copy()
        self.start_heading = heading
        self.last = position.copy()
        if self.mission == "skidpad":
            points, self.fixed_finish = skidpad_path()
            self.fixed = self.start + points @ rotation(heading).T

    def _track_progress(self, position):
        self.travelled += np.linalg.norm(position - self.last)
        self.last = position.copy()

        if self.mission == "acceleration":
            if self.travelled >= ACCELERATION_FINISH:
                self._finish()
        elif self.mission != "skidpad":     # skidpad finishes by place on its route
            self._count_laps(position)

    def _count_laps(self, position):
        driven_this_lap = self.travelled - self.lap_mark
        back_at_start = np.linalg.norm(position - self.start) < 3
        if not (driven_this_lap > 40 and back_at_start):
            return

        self.laps += 1
        self.lap_mark = self.travelled
        self.messages.append(f"lap {self.laps} of {self.target_laps} complete")
        if self.laps >= self.target_laps:
            self._finish()
        elif self.use_racing_line and self.race is None:
            self._build_racing_line(position)

    def _finish(self):
        if self.finished_at is None:
            self.finished_at = self.travelled
            self.messages.append("crossed the finish, stopping")

    def _stopping_speed(self):
        """Slow down evenly so we come to rest `stop_after` metres past the finish."""
        left = self.stop_after - self.past_finish
        if left <= 0.3:
            return 0.0
        return float(np.sqrt(2 * STOP_DECEL * left))

    # ---------- the three ways of choosing a path ----------

    def _follow_visible_cones(self, position, heading):
        """Down the middle of the cones near the car."""
        rotate = rotation(heading)
        near = {}
        for colour, points in self.map.confirmed().items():
            relative = (points - position) @ rotate
            close = np.linalg.norm(relative, axis=1) < VIEW_RANGE
            not_far_behind = relative[:, 0] > -3
            near[colour] = relative[close & not_far_behind]

        blue, yellow = add_orange_by_side(near["blue"], near["yellow"], near["orange"],
                                          position=np.zeros(2), heading=0.0)
        blue, yellow = fill_missing(blue, yellow)

        ordered = order_points(find_midpoints(blue, yellow), np.zeros(2), 0.0)
        if len(ordered) == 0:
            return None, None
        path = smooth(np.vstack([REAR_AXLE, ordered]), closed=False)
        path = swing_wide(path, np.vstack([blue, yellow]))
        return path, np.full(len(path), self.lap_speed)

    def _follow_skidpad(self, position, heading):
        self.index = advance_index(self.fixed, self.index, position, loop=False)
        if self.index >= self.fixed_finish:
            self._finish()
        ahead = indices_around(self.fixed, self.index, 10, 60, loop=False)
        path = (self.fixed[ahead] - position) @ rotation(heading)
        return path, np.full(len(path), self.lap_speed)

    def _follow_racing_line(self, position, heading):
        self.index = advance_index(self.race, self.index, position, loop=True)
        ahead = indices_around(self.race, self.index, 10, 60, loop=True)
        path = (self.race[ahead] - position) @ rotation(heading)
        # Aim for the speed needed about a metre further on, so braking starts in time.
        return path, self.race_speeds[(ahead + 5) % len(self.race)]

    def _build_racing_line(self, position):
        cones = self.map.confirmed()
        if len(cones["blue"]) < 5 or len(cones["yellow"]) < 5:
            self.messages.append("not enough cones mapped, staying on the centreline")
            return

        blue, yellow = add_orange(cones["blue"], cones["yellow"], cones["orange"])
        ordered = order_points(find_midpoints(blue, yellow), self.start, self.start_heading)
        length = 0.0
        if len(ordered) > 1:
            length = np.linalg.norm(np.diff(ordered, axis=0), axis=1).sum()
        # The loop must close and be about as long as the lap we just drove.
        lap_length = self.travelled / self.laps
        if not is_loop(ordered) or length < 0.8 * lap_length:
            self.messages.append("map does not form a full loop yet, staying on the centreline")
            return

        centre = resample(smooth(ordered, closed=True))
        line = racing_line(centre, np.vstack([blue, yellow]))
        speeds = speed_profile(line)
        if self.max_speed is not None:
            speeds = np.minimum(speeds, self.max_speed)
        self.race, self.race_speeds = densify(line, speeds)
        self.index = int(np.linalg.norm(self.race - position, axis=1).argmin())
        self.messages.append("switching to the racing line")
