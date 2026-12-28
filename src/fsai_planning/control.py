"""Controllers used by the Python simulations.

The car in the 3D simulator is driven by the C++ copy of this file
(ws/src/fsai_control/include/fsai_control/controller.hpp). Change both.
"""
from collections import deque

import numpy as np

from geometry import unit

# From the EUFS car (eufs_racecar/robots/eufs/configDry.yaml)
WHEELBASE = 1.58   # m
MAX_STEER = 0.52   # rad
MAX_ACCEL = 3.0    # m/s^2
MAX_BRAKE = 10.0   # m/s^2
# From eufs_plugins/urdf/eufs_plugins.gazebo.xacro
DELAY = 0.2        # s before the car acts on a command
STEER_RATE = 1.04  # rad/s the steering can turn


def lookahead(speed):
    """Look further ahead when going faster (grows with v^2 to stay stable at high speed)."""
    return float(np.clip(1.2 + 0.1 * speed * speed, 1.8, 7.0))


def pure_pursuit(position, heading, path, distance):
    """Steering angle that drives an arc through a point `distance` metres along the path.

    `position` is the rear axle. `path` is an (N, 2) array in driving order,
    starting at or behind the car.
    """
    gaps = np.linalg.norm(path - position, axis=1)
    nearest = int(gaps.argmin())
    far_enough = np.nonzero(gaps[nearest:] >= distance)[0]
    target = path[nearest + far_enough[0]] if len(far_enough) else path[-1]

    dx, dy = target - position
    angle = np.arctan2(dy, dx) - heading        # where the target is, seen from the car
    reach = max(np.hypot(dx, dy), 1e-3)
    steer = np.arctan(2 * WHEELBASE * np.sin(angle) / reach)
    return float(np.clip(steer, -MAX_STEER, MAX_STEER))


def turn_wheels(steer, wanted, dt):
    """Where the wheels are after `dt` seconds of turning towards `wanted`."""
    limit = STEER_RATE * dt
    return steer + float(np.clip(wanted - steer, -limit, limit))


class SpeedPID:
    """Turns a speed error into an acceleration (negative means brake)."""

    def __init__(self, kp=2.0, ki=0.3, kd=0.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral = 0.0
        self.last_error = None

    def __call__(self, target, speed, dt):
        error = target - speed
        slope = 0.0
        if self.last_error is not None:
            slope = (error - self.last_error) / dt
        self.last_error = error

        integral = self.integral + error * dt
        wanted = self.kp * error + self.ki * integral + self.kd * slope
        output = float(np.clip(wanted, -MAX_BRAKE, MAX_ACCEL))
        if output == wanted:        # anti-windup: only build up when not at a limit
            self.integral = integral
        return output


class DelayCompensator:
    """The car acts on commands late. This predicts where it will be when the next one
    takes effect, so we can steer from there. Without it the car weaves."""

    def __init__(self, dt):
        self.dt = dt
        self.pending = deque([0.0] * round(DELAY / dt))   # steering sent, not yet acted on
        self.steer = 0.0                                   # where the wheels are now

    def predict(self, position, heading, speed):
        position = np.array(position, dtype=float)
        steer = self.steer
        for wanted in self.pending:
            steer = turn_wheels(steer, wanted, self.dt)
            position += speed * self.dt * unit(heading)
            heading += speed / WHEELBASE * np.tan(steer) * self.dt
        return position, heading

    def sent(self, command):
        """Call once every dt with the steering command just sent."""
        self.pending.append(command)
        self.steer = turn_wheels(self.steer, self.pending.popleft(), self.dt)
