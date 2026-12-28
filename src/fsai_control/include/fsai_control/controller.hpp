// Pure Pursuit steering and PID speed control. No ROS in this file.
// Same maths as planning/control.py.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>

namespace fsai {

// From the EUFS car (eufs_racecar/robots/eufs/configDry.yaml)
constexpr double kWheelbase = 1.58;   // m
constexpr double kMaxSteer = 0.52;    // rad
constexpr double kMaxAccel = 3.0;     // m/s^2
constexpr double kMaxBrake = 10.0;    // m/s^2
// From eufs_plugins/urdf/eufs_plugins.gazebo.xacro
constexpr double kDelay = 0.2;        // s before the car acts on a command
constexpr double kSteerRate = 1.04;   // rad/s the steering can turn

struct Point {
  double x;
  double y;
};

// Look further ahead when going faster (grows with v^2 to stay stable at high speed).
inline double lookahead(double speed) {
  return std::clamp(1.2 + 0.1 * speed * speed, 1.8, 7.0);
}

inline double distanceBetween(const Point &a, const Point &b) {
  return std::hypot(b.x - a.x, b.y - a.y);
}

inline std::size_t nearestIndex(const std::vector<Point> &path, const Point &position) {
  std::size_t best = 0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (distanceBetween(position, path[i]) < distanceBetween(position, path[best])) {
      best = i;
    }
  }
  return best;
}

// Steering angle that drives an arc through a point `distance` metres along the path.
// `position` is the rear axle. `path` must not be empty and is in driving order.
inline double purePursuit(const Point &position, double heading, const std::vector<Point> &path,
                          double distance) {
  Point target = path.back();
  for (std::size_t i = nearestIndex(path, position); i < path.size(); ++i) {
    if (distanceBetween(position, path[i]) >= distance) {
      target = path[i];
      break;
    }
  }
  const double angle = std::atan2(target.y - position.y, target.x - position.x) - heading;
  const double reach = std::max(distanceBetween(position, target), 1e-3);
  const double steer = std::atan(2.0 * kWheelbase * std::sin(angle) / reach);
  return std::clamp(steer, -kMaxSteer, kMaxSteer);
}

struct Pose {
  Point position;
  double heading;
};

// The car acts on commands late. This predicts where it will be when the next one
// takes effect, so we can steer from there. Without it the car weaves.
class DelayCompensator {
 public:
  explicit DelayCompensator(double dt)
      : dt_(dt), pending_(static_cast<std::size_t>(std::lround(kDelay / dt)), 0.0) {}

  Pose predict(Pose pose, double speed) const {
    double steer = steer_;
    for (const double wanted : pending_) {
      steer = turn(steer, wanted);
      pose.position.x += speed * dt_ * std::cos(pose.heading);
      pose.position.y += speed * dt_ * std::sin(pose.heading);
      pose.heading += speed / kWheelbase * std::tan(steer) * dt_;
    }
    return pose;
  }

  // Call once every dt with the steering command just sent.
  void sent(double command) {
    pending_.push_back(command);
    steer_ = turn(steer_, pending_.front());
    pending_.pop_front();
  }

 private:
  double turn(double steer, double wanted) const {
    const double limit = kSteerRate * dt_;
    return steer + std::clamp(wanted - steer, -limit, limit);
  }

  double dt_;
  std::deque<double> pending_;  // steering sent, not yet acted on
  double steer_ = 0.0;          // where the wheels are now
};

// Turns a speed error into an acceleration (negative means brake).
class SpeedPid {
 public:
  explicit SpeedPid(double kp = 2.0, double ki = 0.3, double kd = 0.0)
      : kp_(kp), ki_(ki), kd_(kd) {}

  double update(double target, double speed, double dt) {
    const double error = target - speed;
    const double slope = has_last_ ? (error - last_error_) / dt : 0.0;
    last_error_ = error;
    has_last_ = true;
    const double integral = integral_ + error * dt;
    const double wanted = kp_ * error + ki_ * integral + kd_ * slope;
    const double output = std::clamp(wanted, -kMaxBrake, kMaxAccel);
    if (output == wanted) integral_ = integral;  // anti-windup
    return output;
  }

 private:
  double kp_, ki_, kd_;
  double integral_ = 0.0;
  double last_error_ = 0.0;
  bool has_last_ = false;
};

}  // namespace fsai
