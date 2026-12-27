#!/usr/bin/env python3
"""Select and pursue a simulated turtle using closed-loop pose feedback."""

import math
from functools import partial

import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
from turtle_catch_interfaces.msg import TurtleArray
from turtle_catch_interfaces.srv import CatchTurtle


class TurtleControllerNode(Node):

    def __init__(self):
        super().__init__("turtle_controller")

        # Target-selection strategy
        self.declare_parameter("catch_closest_turtle_first", True)
        self.catch_closest_turtle_first_ = self.get_parameter(
            "catch_closest_turtle_first"
        ).value

        self.pose_ = None
        self.alive_turtles_ = []
        self.target_turtle_ = None

        # Constant forward speed and proportional angular gain
        self.linear_speed_ = 1.5
        self.k_angular_ = 4.0

        self.catch_in_progress_ = False
        self.caught_turtles_ = set()

        self.pose_subscriber_ = self.create_subscription(
            Pose, "/turtle1/pose", self.callback_pose, 10
        )
        self.alive_turtles_subscriber_ = self.create_subscription(
            TurtleArray, "alive_turtles", self.callback_alive_turtles, 10
        )
        self.cmd_vel_publisher_ = self.create_publisher(
            Twist, "/turtle1/cmd_vel", 10
        )
        self.catch_client_ = self.create_client(
            CatchTurtle, "/catch_turtle"
        )
        self.timer_ = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Turtle controller has started.")
        self.get_logger().info(
            f"Catch closest turtle first: {self.catch_closest_turtle_first_}"
        )

    def callback_pose(self, msg: Pose):
        self.pose_ = msg

    def callback_alive_turtles(self, msg: TurtleArray):
        # Exclude stale messages containing already caught turtles.
        self.alive_turtles_ = [
            turtle for turtle in msg.turtles
            if turtle.name not in self.caught_turtles_
        ]

    def select_target_turtle(self):
        if self.pose_ is None or not self.alive_turtles_:
            self.target_turtle_ = None
            return

        if self.catch_closest_turtle_first_:
            # Find the closest target without sorting the entire array.
            new_target = min(
                self.alive_turtles_,
                key=lambda turtle: math.hypot(
                    turtle.x - self.pose_.x,
                    turtle.y - self.pose_.y
                )
            )
        else:
            # FIFO: first alive turtle in the received array.
            new_target = self.alive_turtles_[0]

        if (self.target_turtle_ is None or
                self.target_turtle_.name != new_target.name):
            self.get_logger().info(f"New target: {new_target.name}")

        self.target_turtle_ = new_target

    def control_loop(self):
        cmd = Twist()

        if self.pose_ is None:
            return

        # Do not move or send duplicate requests during a catch.
        if self.catch_in_progress_:
            self.cmd_vel_publisher_.publish(cmd)
            return

        self.select_target_turtle()

        if self.target_turtle_ is None:
            self.cmd_vel_publisher_.publish(cmd)
            return

        dx = self.target_turtle_.x - self.pose_.x
        dy = self.target_turtle_.y - self.pose_.y
        distance = math.hypot(dx, dy)

        if distance < 0.1:
            # Both velocities are zero; request removal of the reached target.
            self.call_catch_turtle(self.target_turtle_.name)
        else:
            target_angle = math.atan2(dy, dx)
            angle_error = target_angle - self.pose_.theta
            # Normalize error to [-pi, pi].
            angle_error = math.atan2(
                math.sin(angle_error), math.cos(angle_error)
            )

            cmd.angular.z = self.k_angular_ * angle_error

            # Constant forward speed when sufficiently aligned.
            if abs(angle_error) < 0.4:
                cmd.linear.x = self.linear_speed_
            else:
                cmd.linear.x = 0.0

        self.cmd_vel_publisher_.publish(cmd)

    def call_catch_turtle(self, turtle_name):
        if self.catch_in_progress_:
            return

        if not self.catch_client_.service_is_ready():
            self.get_logger().info(
                "Waiting for catch service...", throttle_duration_sec=2.0
            )
            return

        request = CatchTurtle.Request()
        request.name = turtle_name
        self.catch_in_progress_ = True

        try:
            future = self.catch_client_.call_async(request)
            future.add_done_callback(
                partial(self.callback_catch_response, turtle_name=turtle_name)
            )
        except Exception as exc:
            self.catch_in_progress_ = False
            self.get_logger().error(f"Failed to send catch request: {exc}")

    def callback_catch_response(self, future, turtle_name):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f"Successfully caught: {turtle_name}")
                self.caught_turtles_.add(turtle_name)
                self.alive_turtles_ = [
                    turtle for turtle in self.alive_turtles_
                    if turtle.name != turtle_name
                ]
                if (self.target_turtle_ is not None and
                        self.target_turtle_.name == turtle_name):
                    self.target_turtle_ = None
            else:
                self.get_logger().error(f"Failed to catch: {turtle_name}")
        except Exception as exc:
            self.get_logger().error(f"Catch service failed: {exc}")
        finally:
            self.catch_in_progress_ = False


def main(args=None):
    rclpy.init(args=args)
    node = TurtleControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
