"""Small pieces of geometry used all over the planner.

Angles are in radians. Positions are (x, y) in metres.
"""
import numpy as np


def unit(heading):
    """An arrow of length 1 pointing the way `heading` points."""
    return np.array([np.cos(heading), np.sin(heading)])


def rotation(heading):
    """Matrix that turns car coordinates into world coordinates."""
    c, s = np.cos(heading), np.sin(heading)
    return np.array([[c, -s], [s, c]])


def distance_along(line):
    """How far along the line each of its points is. Starts at 0."""
    steps = np.linalg.norm(np.diff(line, axis=0), axis=1)
    return np.r_[0, np.cumsum(steps)]


def points_at(line, along, distances):
    """The points `distances` metres along a line. `along` is distance_along(line)."""
    x = np.interp(distances, along, line[:, 0])
    y = np.interp(distances, along, line[:, 1])
    return np.column_stack([x, y])


def close_loop(line):
    """The same line with its first point repeated at the end."""
    return np.vstack([line, line[:1]])
