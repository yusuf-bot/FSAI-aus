// Follows the path from the planner.
//   in:  /planning/path       car-relative points; z holds the target speed there
//        /ground_truth/state  current speed
//   out: /cmd                 steering angle and acceleration
#include <chrono>
#include <memory>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "eufs_msgs/msg/car_state.hpp"
#include "fsai_control/controller.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

constexpr double kRearAxleX = -0.71;  // m from the car's centre of gravity
constexpr double kDt = 0.05;          // s between commands
constexpr double kStopBrake = -3.0;   // m/s^2 used to stop and to stay stopped

using DriveCommand = ackermann_msgs::msg::AckermannDriveStamped;

class Controller : public rclcpp::Node {
 public:
  Controller() : Node("fsai_controller") {
    publisher_ = create_publisher<DriveCommand>("/cmd", 1);
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/planning/path", 1, [this](nav_msgs::msg::Path::SharedPtr msg) { storePath(*msg); });
    state_sub_ = create_subscription<eufs_msgs::msg::CarState>(
        "/ground_truth/state", rclcpp::SensorDataQoS(),
        [this](eufs_msgs::msg::CarState::SharedPtr msg) { speed_ = msg->twist.twist.linear.x; });
    // Use the node's clock (sim time in Gazebo, wall time on the real car) so DelayCompensator
    // and PID dt stay accurate even when the simulator runs slower than real time.
    timer_ = rclcpp::create_timer(this, get_clock(), 50ms, [this]() { control(); });
  }

 private:
  void storePath(const nav_msgs::msg::Path &msg) {
    path_.clear();
    speeds_.clear();
    for (const auto &pose : msg.poses) {
      path_.push_back({pose.pose.position.x, pose.pose.position.y});
      speeds_.push_back(pose.pose.position.z);  // z carries the target speed
    }
    path_time_ = get_clock()->now();
    has_path_ = true;
  }

  // Runs every kDt seconds (in the node's clock).
  void control() {
    DriveCommand command;
    const bool stale = !has_path_ || (get_clock()->now() - path_time_).seconds() > 1.0;
    if (path_.empty() || stale) {
      command.drive.acceleration = kStopBrake;  // no recent path: brake
    } else {
      follow(command);
    }
    publisher_->publish(command);
    delay_.sent(command.drive.steering_angle);
  }

  // Fills in the steering and acceleration needed to follow the current path.
  void follow(DriveCommand &command) {
    // The path is measured from the car, so the car is always at the rear axle, facing 0.
    const fsai::Point rear{kRearAxleX, 0.0};
    const fsai::Pose soon = delay_.predict({rear, 0.0}, speed_);
    command.drive.steering_angle =
        fsai::purePursuit(soon.position, soon.heading, path_, fsai::lookahead(speed_));

    const double target = speeds_[fsai::nearestIndex(path_, rear)];
    command.drive.acceleration =
        target < 0.1 ? kStopBrake : pid_.update(target, speed_, kDt);
  }

  rclcpp::Publisher<DriveCommand>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<eufs_msgs::msg::CarState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<fsai::Point> path_;
  std::vector<double> speeds_;
  rclcpp::Time path_time_{0, 0, RCL_ROS_TIME};
  bool has_path_ = false;
  double speed_ = 0.0;
  fsai::SpeedPid pid_;
  fsai::DelayCompensator delay_{kDt};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Controller>());
  rclcpp::shutdown();
  return 0;
}
