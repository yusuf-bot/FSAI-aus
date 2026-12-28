"""ROS 2 node around planner.py.
  in:  /ground_truth/cones, /ground_truth/state
  out: /planning/path   (car-relative points; z holds the target speed there)
The C++ node in ws/src/fsai_control follows the path.

Parameters:
  mission    trackdrive (default), autocross, acceleration or skidpad
  laps       0 means the mission's normal number
  max_speed  0.0 means uncapped (use racing_line speed_profile physics limits)
  racing     true
"""
from collections import deque

import numpy as np
import rclpy
from eufs_msgs.msg import CanState, CarState, ConeArrayWithCovariance
from eufs_msgs.srv import SetCanState
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool

from planner import Planner


def seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class PlannerNode(Node):
    def __init__(self):
        super().__init__("fsai_planner")

        # Settings, which can be overridden on the command line
        mission = self.declare_parameter("mission", "trackdrive").value
        laps = self.declare_parameter("laps", 0).value or None
        max_speed = self.declare_parameter("max_speed", 0.0).value or None
        racing = self.declare_parameter("racing", True).value
        self.planner = Planner(mission=mission, laps=laps, max_speed=max_speed,
                               use_racing_line=racing)

        # What we know about the car
        self.position = None
        self.heading = 0.0
        self.speed = 0.0
        self.history = deque(maxlen=400)    # (time, x, y, heading), about 2 s
        self.closest = np.inf               # nearest any cone has been
        self.mission_sent = False
        self.done = False

        # Messages out
        self.publisher = self.create_publisher(Path, "/planning/path", 1)
        self.completed = self.create_publisher(Bool, "/ros_can/mission_completed", 1)
        self.mission = self.create_client(SetCanState, "/ros_can/set_mission")

        # Messages in
        self.create_subscription(ConeArrayWithCovariance, "/ground_truth/cones",
                                 self.on_cones, qos_profile_sensor_data)
        self.create_subscription(CarState, "/ground_truth/state",
                                 self.on_state, qos_profile_sensor_data)
        self.create_subscription(CanState, "/ros_can/state", self.on_can, 1)

        self.create_timer(0.05, self.plan)
        self.create_timer(5.0, self.report)

    def on_can(self, msg):
        """The simulated car ignores commands until a mission is selected."""
        if (msg.as_state == CanState.AS_OFF and not self.mission_sent
                and self.mission.service_is_ready()):
            request = SetCanState.Request()
            request.ami_state = CanState.AMI_MANUAL
            self.mission.call_async(request)
            self.mission_sent = True

    def on_cones(self, msg):
        """Cone positions arrive relative to the car: x forward, y left."""
        if not self.history:
            return
        by_colour = [("blue", msg.blue_cones),
                     ("yellow", msg.yellow_cones),
                     ("orange", msg.orange_cones),
                     ("orange", msg.big_orange_cones),
                     ("unknown", msg.unknown_color_cones)]
        detections = []
        for colour, cones in by_colour:
            for cone in cones:
                local = (cone.point.x, cone.point.y)
                self.closest = min(self.closest, np.hypot(*local))
                detections.append((local, colour))
        position, heading = self.pose_at(seconds(msg))
        self.planner.see(position, heading, detections)

    def pose_at(self, time):
        """Where the car was when the camera saw the cones. Using where it is *now*
        puts cones in the wrong place whenever the car is turning."""
        times, x, y, heading = np.array(self.history).T
        position = np.array([np.interp(time, times, x), np.interp(time, times, y)])
        # unwrap: so that averaging 359 and 1 degrees gives 0, not 180
        return position, float(np.interp(time, times, np.unwrap(heading)))

    def on_state(self, msg):
        self.speed = msg.twist.twist.linear.x
        self.position = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y])
        q = msg.pose.pose.orientation
        self.heading = 2 * np.arctan2(q.z, q.w)
        self.history.append((seconds(msg), *self.position, self.heading))

    def plan(self):
        if self.position is None:
            return
        path, speeds = self.planner.plan(self.position, self.heading)
        for message in self.planner.messages:
            self.get_logger().info(message)
        self.planner.messages.clear()
        if path is None:
            return      # the controller brakes when paths stop arriving
        self.publish_path(path, speeds)
        self.check_stopped()

    def publish_path(self, path, speeds):
        out = Path()
        out.header.frame_id = "base_footprint"
        out.header.stamp = self.get_clock().now().to_msg()
        for (x, y), speed in zip(path, speeds):
            pose = PoseStamped()
            pose.header = out.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = float(speed)    # z carries the target speed
            out.poses.append(pose)
        self.publisher.publish(out)

    def check_stopped(self):
        """Report the end of the mission, once."""
        past = self.planner.past_finish
        if self.done or past is None or abs(self.speed) >= 0.1:
            return
        self.done = True
        self.get_logger().info(f"STOPPED {past:.1f} m past the finish. Mission complete.")
        self.completed.publish(Bool(data=True))

    def report(self):
        if self.done:
            return
        mode = "racing line" if self.planner.race is not None else "centreline"
        self.get_logger().info(
            f"{mode}: {self.speed:.1f} m/s, driven {self.planner.travelled:.0f} m, "
            f"closest cone so far {self.closest:.2f} m")


def main():
    rclpy.init()
    try:
        rclpy.spin(PlannerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
